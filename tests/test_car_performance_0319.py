"""Static car-mode performance paths must preserve route costs."""
import unittest
from test_car_profile import raw, east, BASE, restriction, CAR_CAP_KMH
from tile_test.routing import from_osm, preserve_way_prefix
from tile_test.driving import driving_profile, walking_profile, solve_profiles

class IncrementalMixed(unittest.TestCase):
    def test_mixed_profiles_reuse_and_match_cold(self):
        points=[east(BASE,i*100) for i in range(5)]
        first=raw(points[:3],[((1,2),{}),((2,3),{})])
        full=raw(points,[((1,2),{}),((2,3),{}),((3,4),{}),((4,5),{})])
        wg=from_osm(first,incremental=True); cp=driving_profile(first,incremental=True)
        wp=walking_profile(wg)
        _=cp.adjacency,cp.by_edge,cp.meeting_segments,cp.graph.spatial_index
        _=wp.adjacency,wp.by_edge,wp.meeting_segments
        ways=[e for e in full['elements'] if e['type']=='way']
        reordered={**full,'elements':[e for e in full['elements'] if e['type']!='way']+ways[::-1]}
        ordered=preserve_way_prefix(reordered,wg._osm_build_state[1])
        new_w=from_osm(ordered,wg,True); new_c=driving_profile(ordered,cp,True)
        new_wp=walking_profile(new_w,wp)
        self.assertTrue(hasattr(new_w,'_osm_parent_token'))
        self.assertTrue(new_c._incremental)
        cold={'car':driving_profile(ordered),'walking':walking_profile(from_osm(ordered))}
        for a,b in [(new_c,cold['car']),(new_wp,cold['walking'])]:
            self.assertEqual(a.graph.edges,b.graph.edges)
            self.assertEqual(a.arcs,b.arcs)
            self.assertEqual(a.adjacency,b.adjacency)
            self.assertEqual(a.by_edge,b.by_edge)
            self.assertEqual(a.meeting_segments,b.meeting_segments)
        args=([points[0],points[-1]],['car','walking'],[CAR_CAP_KMH/3.6,1.4],100)
        actual,_=solve_profiles({'car':new_c,'walking':new_wp},*args)
        expected,_=solve_profiles(cold,*args)
        self.assertAlmostEqual(actual['travel_seconds'],expected['travel_seconds'],places=8)

    def test_restriction_and_changed_node_invalidate_unsafe_delta(self):
        pts=[east(BASE,i*100) for i in range(4)]
        first=raw(pts[:3],[((1,2),{}),((2,3),{})])
        prior=driving_profile(first,incremental=True)
        # A newly discovered conditional restriction excludes an old way.
        rel=restriction(100,101,2)
        rel['tags']['restriction:conditional']='no_left_turn @ (Mo-Fr)'
        full=raw(pts,[((1,2),{}),((2,3),{}),((3,4),{})],[rel])
        new=driving_profile(full,prior,True)
        self.assertFalse(getattr(new,'_incremental',False))
        self.assertEqual(new.arcs,driving_profile(full).arcs)
        full=raw(pts,[((1,2),{}),((2,3),{}),((3,4),{})])
        full['elements'][0]['lat']+=.00001
        new=driving_profile(full,prior,True)
        self.assertFalse(getattr(new,'_incremental',False))
        self.assertEqual(new.arcs,driving_profile(full).arcs)

    def test_new_turn_rule_is_rebuilt_even_when_arcs_reused(self):
        pts=[east(BASE,i*100) for i in range(4)]
        ways=[((1,2),{}),((2,3),{})]
        first=raw(pts[:3],ways)
        prior=driving_profile(first,incremental=True)
        full=raw(pts,ways+[((3,4),{})],[restriction(100,101,2)])
        new=driving_profile(full,prior,True)
        self.assertTrue(new._incremental)
        self.assertEqual(new.rules,driving_profile(full).rules)
        self.assertFalse(new.allowed(new.state(2,100,1),new.adjacency[2][-1]))


class ReachableDomain(unittest.TestCase):
    def test_partial_directed_walk_domain_improves_first_attachment_bound(self):
        from tile_test.graph_bounds import OpenNodeIndex, strengthen_mixed_mobile, walking_domain, _box_distance
        from tile_test.routing import unit_vector, interpolate, distance
        p=BASE; q=east(p,300)
        data=raw([p,q],[((1,2),{'oneway:foot':'yes'})])
        wp=walking_profile(from_osm(data))
        horizon=100.; speed=1.
        arrivals=[{}, {1:(0.,(1,0,0))}]
        starts={0:[],1:[(0,0.,0.)]}
        outer,boxes=walking_domain(wp,arrivals[1],starts[1],speed,horizon,speed)
        for f in (0.,.1,.2,100./distance(p,q)):
            v=unit_vector(interpolate(p,q,f))
            self.assertAlmostEqual(min(_box_distance(v,b) for b in boxes),0.,places=4)
        a=east(p,-300.)
        index=OpenNodeIndex(((1000,a),))
        # The walker's sealed eastbound domain has no points west of p.
        vals,count=strengthen_mixed_mobile(index,{'walking':wp},['car','walking'],[10.,1.],
            [{1000:(75.,(1000,0,0))},arrivals[1]],starts,100.,(80.,110.),100.)
        self.assertEqual(count,1)
        self.assertGreaterEqual(vals[0],99.99)
        self.assertEqual(vals[1],110.)

    def test_random_continuous_arc_domains_cover_all_reachable_samples(self):
        import random
        from tile_test.graph_bounds import walking_domain, _box_distance
        from tile_test.routing import interpolate,unit_vector,distance
        rng=random.Random(319020)
        for trial in range(200):
            p=BASE;q=(p[0]+rng.uniform(-.002,.002),p[1]+rng.uniform(-.002,.002))
            wp=walking_profile(from_osm(raw([p,q],[((1,2),{})])))
            e=wp.graph.edges[0]
            f=rng.random();budget=rng.uniform(0.,e.length)
            outer,boxes=walking_domain(wp,{},[(0,f,0.)],1.,budget,1.)
            for j in range(11):
                x=max(0.,f-budget/e.length)+(min(1.,f+budget/e.length)-max(0.,f-budget/e.length))*j/10
                v=unit_vector(interpolate(wp.graph.nodes[e.u],wp.graph.nodes[e.v],x))
                self.assertLessEqual(min(_box_distance(v,b) for b in boxes),1e-5,trial)


class AdditionalMixedChecks(unittest.TestCase):
    def test_augmented_network_never_beats_certified_lower_bound(self):
        import random
        from types import SimpleNamespace
        from tile_test.graph_bounds import OpenNodeIndex
        rng=random.Random(319021)
        improvements=0
        for trial in range(250):
            pts=[(BASE[0]+.0007*(i//5)+rng.uniform(-.0001,.0001),
                  BASE[1]+.001*(i%5)+rng.uniform(-.0001,.0001)) for i in range(20)]
            ways=[((i+1,j+1),{'maxspeed':str(rng.choice([10,20,30,80]))})
                  for i in range(20) for j in range(i+1,20)
                  if j-i==5 or (j-i==1 and i//5==j//5)]
            starts=[pts[0],pts[-1]];modes=['car','walking'];speeds=[CAR_CAP_KMH/3.6,1.4]
            pp={'car':driving_profile(raw(pts,ways)),'walking':walking_profile(from_osm(raw(pts,ways)))}
            opens=rng.sample(range(1,19),6)
            index=OpenNodeIndex(tuple((i+1,pts[i]) for i in opens))
            coverage=SimpleNamespace(contains=lambda p:True)
            candidates=[SimpleNamespace(key=(1,1),clearance_m=(10000.,10000.))]
            result,bounds=solve_profiles(pp,starts,modes,speeds,5,index=index,coverage=coverage,candidates=candidates)
            self.assertIsNotNone(result)
            extra=[((i+1,j+1),{'maxspeed':'120','oneway':rng.choice(['yes','no'])})
                   for i,j in (rng.sample(opens,2) for _ in range(5))]
            full=raw(pts,ways+extra)
            optimal,_=solve_profiles({'car':driving_profile(full),'walking':walking_profile(from_osm(full))},starts,modes,speeds,5)
            self.assertIsNotNone(optimal)
            lower=min(result['travel_seconds'],bounds['lower_seconds'])
            self.assertLessEqual(lower,optimal['travel_seconds']+1e-7,trial)
            improvements+=int(optimal['travel_seconds']<result['travel_seconds']-1e-7)
        self.assertGreater(improvements,0)

    def test_mixed_sensitivity_on_small_static_network(self):
        from types import SimpleNamespace
        from tile_test.uncertainty import estimate_mixed
        from tile_test.routing import interpolate
        pts=[BASE,east(BASE,300)]
        data=raw(pts,[((1,2),{})])
        pp={'car':driving_profile(data),'walking':walking_profile(from_osm(data))}
        points=[interpolate(*pts,.2),interpolate(*pts,.8)]
        modes=['car','walking'];speeds=[CAR_CAP_KMH/3.6,1.4]
        r,_=solve_profiles(pp,points,modes,speeds,100)
        selected={**r,'optimal_latitude':r['latitude'],'optimal_longitude':r['longitude'],'optimal_travel_seconds':r['travel_seconds']}
        coverage=SimpleNamespace(contains=lambda p:True,clearance=lambda p:1000.)
        result=estimate_mixed(pp,coverage,points,[3.,3.],selected,modes,speeds,100)
        self.assertEqual(result['uncertainty_status'],'estimated')
        self.assertEqual(result['uncertainty_scenarios'],32)
        self.assertGreater(result['time_uncertainty_seconds'],0)

    def test_open_index_extension_matches_cold(self):
        from tile_test.graph_bounds import OpenNodeIndex
        from tile_test.search import TileCoverage,point_tile
        from tile_test.tile_grid import tile_bbox
        from types import SimpleNamespace
        k=point_tile(BASE);s,w,n,e=tile_bbox(k)
        old=SimpleNamespace(nodes={1:BASE,2:((s+n)/2,e+.001)})
        full=SimpleNamespace(nodes={**old.nodes,3:((s+n)/2,e+.002)})
        one=TileCoverage(frozenset({k}));two=TileCoverage(one.keys|{(k[0],k[1]+1)})
        previous=OpenNodeIndex.build(old,one)
        self.assertEqual(set(OpenNodeIndex.extend(full,two,previous,(old,)).nodes),set(OpenNodeIndex.build(full,two).nodes))

    def test_batch_pbf_extraction_equals_single_cell_and_limits(self):
        import tempfile
        from pathlib import Path
        from test_pbf_sources import fixture,BOX,KEY
        from tile_test.pbf import PBFProvider
        from tile_test.tile_grid import tile_bbox
        with tempfile.TemporaryDirectory() as td:
            source=Path(td)/'bayern-latest.osm.pbf';fixture(source)
            provider=PBFProvider(source,Path(td)/'index.sqlite')
            self.assertTrue(provider.prepare())
            neighbor=tile_bbox((KEY[0],KEY[1]+1))
            batch=provider.tile_many([BOX,neighbor,(0.,0.,.01,.01)],1_000_000)
            for box in (BOX,neighbor):
                self.assertEqual(batch[box]['raw'],provider.tile(box,1_000_000)['raw'])
            self.assertEqual(len(batch),2)
            self.assertEqual(provider.tile_many([BOX],10),{})
            self.assertTrue(provider.index.exists())


class ModeReuse(unittest.IsolatedAsyncioTestCase):
    async def test_exact_static_memo_is_scoped_to_graph_and_inputs(self):
        import tempfile,time
        from types import SimpleNamespace
        import test_tiles as fixtures
        from tile_test.search import point_tile
        pts=[BASE,east(BASE,200)]
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.settings.update(person_count=2)
            c.car_modes=[True,False];c.stationary_modes=[False,False];c.traffic_modes=[False,False]
            k=point_tile(BASE);data=raw(pts,[((1,2),{})])
            record=fixtures.record(k,data['elements'],when=time.time())
            await c.activate({k:record})
            groups=SimpleNamespace(members=((0,),(1,)))
            key=c.static_mode_key(pts,[4.,4.],groups)
            c.remember_static_mode_result(key,{'within_tolerance':True,'search_pending':False,'travel_seconds':25.})
            self.assertIs(c._mode_result_memo[key][0],c.graph)
            self.assertNotEqual(key,c.static_mode_key(pts,[5.,4.],groups))
            c.car_modes=[False,False]
            self.assertNotEqual(key,c.static_mode_key(pts,[4.,4.],groups))
            await c.activate({k:{**record,'timestamp':time.time()+1}})
            self.assertEqual(c._mode_result_memo,{})

    async def test_static_car_progress_preserves_solved_eta(self):
        import tempfile
        import test_tenth_audit as movement
        with tempfile.TemporaryDirectory() as td:
            c,_=movement.MovementRegressionTests().make(td)
            from test_proximity import BASE as START,east as walk_east
            import test_tiles as fixtures,time
            from tile_test.search import point_tile
            # The movement fixture deliberately uses a footway; install
            # residential geometry on the exact same synthetic segment.
            k=point_tile(START)
            data=raw([START,walk_east(2000)],[((1,2),{'maxspeed':'36'})])
            c.tile_disk.write(k,fixtures.record(k,data['elements'],when=time.time()))
            c.car_modes=[True,False,False];c.stationary_modes=[False]*3;c.traffic_modes=[False]*3
            points=c.positions();acc=list(c.gps_accuracy)
            _,groups=c.make_groups(points,acc,c.model_speeds())
            c._routing_context=(groups,tuple(v/3.6 for v in c.model_speeds()))
            c._refresh_input=(tuple(points),tuple(acc));c.last_points=points
            c._mode_snapshot=c.requested_modes();c._traffic_snapshot=c.requested_traffic()
            c._mode_generation=c._mode_generation_snapshot=0
            result,_,_=await c.search_tiles(list(groups.points))
            # Explicit residential fixture solves with static car costs.
            self.assertIsNotNone(result)
            seen=[];c.async_update_listeners=lambda:seen.append(c.data)
            c.data={'status':'initializing'}
            self.assertTrue(c.publish_local_progress({**result,'within_tolerance':False},list(groups.points),c.active_records,1024,64))
            for actual,expected in zip(seen[-1]['individual_seconds'],result['individual_seconds']):
                self.assertAlmostEqual(actual,expected,places=2)
            self.assertTrue(seen[-1]['route_available']);self.assertFalse(seen[-1]['within_tolerance'])
