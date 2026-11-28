"""Car-only activation and fixed-target A* versus reference Dijkstra."""
import random
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import test_tiles as fixtures
from test_car_profile import BASE,east,raw,CAR_CAP_KMH
from tile_test.driving import driving_profile,solve_profiles
from tile_test.graph_bounds import OpenNodeIndex

class FixedTargetAstar(unittest.TestCase):
    def test_random_directed_fixed_targets(self):
        rng=random.Random(324001)
        completed=pair_checks=0
        for trial in range(300):
            pts=[(BASE[0]+.0008*(i//5),BASE[1]+.001*(i%5)) for i in range(25)]
            ways=[((i+1,j+1),{'oneway':rng.choice(['yes','no','no']),'maxspeed':str(rng.choice([15,30,60,100,160]))})
                  for i in range(25) for j in range(i+1,25)
                  if j-i==5 or (j-i==1 and i//5==j//5)]
            profile=driving_profile(raw(pts,ways))
            profiles={'car':profile}
            start,target=rng.sample(pts,2)
            args=(profiles,[start,target],['car','stationary'],[CAR_CAP_KMH/3.6,0.],100)
            idx=OpenNodeIndex(tuple((i+1,pts[i]) for i in rng.sample(range(25),8)))
            coverage=SimpleNamespace(contains=lambda p:True)
            candidate=[SimpleNamespace(key=(1,1),clearance_m=(10000.,10000.))]
            # Valid overlay times may be fractionally below the cap because
            # CostOverlay permits a 1e-12 relative numerical tolerance.
            def cap_costs(profile):
                return {(a.edge,a.forward):a.base_time_s*(1.-5e-13) for a in profile.arcs
                        if abs(a.base_time_s-a.length/(CAR_CAP_KMH/3.6))<1e-9}
            opts=dict(index=idx,coverage=coverage,candidates=candidate,car_times=cap_costs(profile))
            try:
                old,b0=solve_profiles(*args,**opts,fixed_astar=False)
                new,b1=solve_profiles(*args,**opts)
                _,first_only=solve_profiles(*args,**opts,fixed_two_sided=False)
                self.assertGreaterEqual(b1['lower_seconds'],first_only['lower_seconds'])
            except ValueError:
                continue
            completed+=1
            pair_checks+=b1.get('fixed_pair_checks',0)
            self.assertEqual(old is None,new is None,trial)
            if old is not None:
                self.assertAlmostEqual(old['travel_seconds'],new['travel_seconds'],places=7,msg=str(trial))
                self.assertEqual((new['latitude'],new['longitude']),target)
                self.assertEqual(new['individual_seconds'][1],0.)
                # Both bounds must be safe under additional directed roads.
                extra=[((i+1,j+1),{'maxspeed':'120','oneway':'yes'})
                       for i,j in (rng.sample(range(25),2) for _ in range(3))]
                # Only open attachments can gain unknown edges.
                open_ids=[k-1 for k,_ in idx.nodes]
                extra=[((i+1,j+1),{'maxspeed':'120','oneway':'yes'})
                       for i,j in (rng.sample(open_ids,2) for _ in range(3))]
                full={'car':driving_profile(raw(pts,ways+extra))}
                extended,_=solve_profiles(full,*args[1:],car_times=cap_costs(full['car']))
                if extended is not None:
                    self.assertLessEqual(min(new['travel_seconds'],b1['lower_seconds']),extended['travel_seconds']+1e-7,trial)
        self.assertGreater(completed,250)
        self.assertGreater(pair_checks,0)

class LazyProfiles(unittest.IsolatedAsyncioTestCase):
    async def test_car_zone_no_walking_graph_and_switch_back(self):
        import time
        from tile_test.search import point_tile
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.settings.update(person_count=2)
            c.trackers=['person.example','zone.example']
            c.car_modes=[True,False];c.stationary_modes=[False,True];c.traffic_modes=[False,False]
            c._pbf_ready=True
            pts=[BASE,east(BASE,300)]
            data=raw(pts,[((1,2),{})])
            key=point_tile(BASE)
            rec={**fixtures.record(key,data['elements'],when=time.time()),'source':'pbf','pbf_version':'fixture'}
            with patch.dict(type(c).activate.__globals__,{'from_osm':lambda *a,**kw:self.fail('unexpected walking graph')}):
                await c.activate({key:rec})
            self.assertEqual(c._graph_kind,'car')
            self.assertEqual(set(c._profiles_cache[1]),{'car'})
            self.assertIs(c.graph,c._profiles_cache[1]['car'].graph)
            c.car_modes=[False,False]
            await c.activate({key:rec})
            self.assertEqual(c._graph_kind,'walking')
            self.assertIsNone(c._profiles_cache)


class AttachmentPairs(unittest.TestCase):
    def test_box_bound_never_exceeds_exact_pair_and_can_strengthen(self):
        from tile_test.graph_bounds import fixed_attachment_pair_bound
        from tile_test.routing import distance
        rng=random.Random(324002)
        strict=0
        for _ in range(300):
            left=[(east(BASE,rng.uniform(-10000,10000)),rng.uniform(0,500)) for j in range(20)]
            right=[(east(BASE,rng.uniform(-10000,10000)),rng.uniform(0,500)) for j in range(20)]
            exact=min(a+b+distance(p,q)/30. for p,a in left for q,b in right)
            bound=fixed_attachment_pair_bound(left,right,30.,2000.)
            self.assertLessEqual(bound,exact+1e-7)
            strict+=int(bound>min(a for _,a in left)+min(b for _,b in right)+1)
        self.assertGreater(strict,0)


class BalancedGeometry(unittest.TestCase):
    def test_append_index_many_rounds_matches_cold(self):
        from tile_test.routing import Graph,Edge,radius_snaps,distance
        nodes={1:BASE,2:east(BASE,10)}
        graph=Graph(nodes,[Edge(1,2,distance(nodes[1],nodes[2]))])
        _=graph.spatial_index
        for j in range(3,35):
            nodes={**graph.nodes,j:east(BASE,j*10)}
            edges=graph.edges+[Edge(j-1,j,distance(nodes[j-1],nodes[j]))]
            fresh=Graph(nodes,edges)
            self.assertTrue(fresh.reuse_geometry(graph))
            self.assertEqual(radius_snaps(fresh,east(BASE,j*10-2),25),radius_snaps(Graph(nodes,edges),east(BASE,j*10-2),25))
            graph=fresh
        self.assertLessEqual(len(graph._index_parts),6)


class ModeSnapshots(unittest.IsolatedAsyncioTestCase):
    async def test_independent_pbf_snapshots_restore_exact_graph_and_proof(self):
        import time
        from tile_test.search import point_tile
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.settings.update(person_count=2)
            c.trackers=['person.example','zone.example']
            c.car_modes=[False,False];c.stationary_modes=[False,True];c.traffic_modes=[False,False]
            c._pbf_ready=True;c._pbf_version='fixture';c._pbf_source_available=True
            pts=[BASE,east(BASE,300)]
            data=raw(pts,[((1,2),{})]);key=point_tile(BASE)
            rec={**fixtures.record(key,data['elements'],when=time.time()),'source':'pbf','pbf_version':'fixture'}
            await c.activate({key:rec})
            walking=c.graph
            c.boundary_details={};c.tile_progress={}
            group=SimpleNamespace(members=((0,),(1,)))
            wk=c.static_mode_key(pts,[5.,0.],group)
            result={'within_tolerance':True,'boundary_checked':True,'search_pending':False,'travel_seconds':216.}
            c.remember_static_mode_result(wk,result)
            c.car_modes=[True,False]
            key2=(key[0],key[1]+1)
            rec2={**fixtures.record(key2,data['elements'],when=time.time()),'source':'pbf','pbf_version':'fixture'}
            await c.activate({key:rec,key2:rec2})
            car=c.graph
            ck=c.static_mode_key(pts,[5.,0.],group)
            c.remember_static_mode_result(ck,{**result,'travel_seconds':36.})
            c.car_modes=[False,False]
            self.assertEqual(c.restore_mode_snapshot(wk)[1]['travel_seconds'],216.)
            self.assertIs(c.graph,walking)
            c.car_modes=[True,False]
            self.assertEqual(c.restore_mode_snapshot(ck)[1]['travel_seconds'],36.)
            self.assertIs(c.graph,car)
            c._pbf_version='changed'
            self.assertIsNone(c.restore_mode_snapshot(wk))


class IncrementalObstacleAndEdges(unittest.TestCase):
    def test_incremental_dedup_directions_and_new_obstacles_equal_cold(self):
        from tile_test.routing import from_osm,radius_snaps
        from tile_test.driving import driving_profile
        pts=[BASE,east(BASE,100),east(BASE,200),east(BASE,300)]
        initial=raw(pts[:3],[((1,2),{'oneway:foot':'yes'}),((2,3),{'barrier':'fence'})])
        first=from_osm(initial,incremental=True);car=driving_profile(initial,incremental=True)
        _=first.spatial_index,first.connector_guard.graph.spatial_index,car.graph.connector_guard.graph.spatial_index
        full=raw(pts,[((1,2),{'oneway:foot':'yes'}),((2,3),{'barrier':'fence'}),
                      ((2,1),{'oneway:foot':'yes'}),((3,4),{'highway':'motorway'})])
        expanded=from_osm(full,first,True);cold=from_osm(full)
        self.assertEqual(expanded.edges,cold.edges)
        self.assertTrue(expanded.edges[0].forward and expanded.edges[0].backward)
        for a,b in ((expanded.connector_guard,cold.connector_guard),
                    (driving_profile(full,car,True).graph.connector_guard,driving_profile(full).graph.connector_guard)):
            self.assertEqual(a.graph.edges,b.graph.edges);self.assertEqual(a.kinds,b.kinds)
            self.assertEqual(radius_snaps(a.graph,east(BASE,150),500),radius_snaps(b.graph,east(BASE,150),500))

    def test_incomplete_old_obstacle_must_rebuild(self):
        from tile_test.routing import from_osm
        from tile_test.connector import ConnectorGuard
        pts=[BASE,east(BASE,100),east(BASE,200)]
        data=raw(pts[:2],[((1,2),{}),((2,3),{'barrier':'fence'})])
        old=from_osm(data,incremental=True)
        self.assertFalse(old.connector_guard.complete)
        full=raw(pts,[((1,2),{}),((2,3),{'barrier':'fence'})])
        expanded=from_osm(full,old,True)
        cold=ConnectorGuard(full,'walking')
        self.assertEqual(expanded.connector_guard.graph.edges,cold.graph.edges)
        self.assertTrue(expanded.connector_guard.complete)


class FixedProvisional(unittest.IsolatedAsyncioTestCase):
    async def test_provisional_zone_keeps_exact_target_and_no_schedule(self):
        import time
        from test_zone_sources import ZoneRuntime
        from test_proximity import BASE as ORIGIN,east as e
        from tile_test.search import point_tile
        with tempfile.TemporaryDirectory() as td:
            pts=[e(100),e(300),e(400)]
            c=ZoneRuntime().make(td,pts)
            k=point_tile(ORIGIN)
            road=raw([ORIGIN,e(1000)],[((1,2),{'maxspeed':'36'})])
            c.tile_disk.write(k,fixtures.record(k,road['elements'],when=time.time()))
            c.car_modes=[False,True,True]
            original=c.positions();acc=list(c.gps_accuracy)
            _,groups=c.make_groups(original,acc,c.model_speeds())
            c._routing_context=(groups,tuple(v/3.6 for v in c.model_speeds()))
            c._refresh_input=(tuple(original),tuple(acc));c.last_points=original
            c._mode_snapshot=c.requested_modes();c._traffic_snapshot=c.requested_traffic()
            c._mode_generation=c._mode_generation_snapshot=0
            result,_,_=await c.search_tiles(list(groups.points))
            self.assertIsNotNone(result)
            seen=[];c.async_update_listeners=lambda:seen.append(c.data)
            c.data={'status':'initializing'}
            self.assertTrue(c.publish_local_progress({**result,'within_tolerance':False},list(groups.points),c.active_records,1024,64))
            data=seen[-1]
            self.assertTrue(data['fixed_target']);self.assertEqual(data['stationary_persons'],[1])
            self.assertEqual((data['latitude'],data['longitude']),pts[0])
            self.assertEqual(data['individual_seconds'][0],0.)
            self.assertEqual(data['departure_statuses'][0],'stationary')
            self.assertFalse(data['within_tolerance']);self.assertFalse(data['boundary_checked'])
            self.assertNotIn('meeting_timestamp',data)

    async def test_traffic_progress_keeps_route_and_no_certification(self):
        import time
        from test_zone_sources import ZoneRuntime,state
        from test_proximity import BASE as ORIGIN,east as e
        from test_traffic import FakeClient,Feature,xyz
        from tile_test.search import point_tile
        with tempfile.TemporaryDirectory() as td:
            pts=[e(100),e(300),e(400)]
            c=ZoneRuntime().make(td,pts)
            k=point_tile(ORIGIN)
            road=raw([ORIGIN,e(1000)],[((1,2),{'maxspeed':'36'})])
            c.tile_disk.write(k,fixtures.record(k,road['elements'],when=time.time()))
            c.car_modes=[False,True,True];c.traffic_modes=[False,True,True]
            c.trackers[0]='person.anchor';c.settings['tracker_1']='person.anchor'
            c.stationary_modes[0]=True
            c.hass.states[c.trackers[0]]=state(pts[0])
            c.hass.states[c.trackers[0]].attributes['gps_accuracy']=12.4
            c.settings['traffic_strategy']='vector'
            c.traffic_client=FakeClient({('vector',xyz(ORIGIN)):(Feature((ORIGIN,e(1000)),'residential',.5,18.,False,True),)})
            original=c.positions();acc=list(c.gps_accuracy)
            _,groups=c.make_groups(original,acc,c.model_speeds())
            c._routing_context=(groups,tuple(v/3.6 for v in c.model_speeds()))
            c._refresh_input=(tuple(original),tuple(acc));c.last_points=original
            c._mode_snapshot=c.requested_modes();c._traffic_snapshot=c.requested_traffic()
            c._mode_generation=c._mode_generation_snapshot=0
            result,_,_=await c.search_tiles(list(groups.points))
            self.assertIsNotNone(result)
            self.assertEqual(result['car_model'],'osm_traffic_estimate')
            seen=[];c.async_update_listeners=lambda:seen.append(c.data)
            c.data={'status':'initializing'}
            self.assertTrue(c.publish_local_progress({**result,'within_tolerance':False},list(groups.points),c.active_records,1024,64))
            data=seen[-1]
            self.assertTrue(data['route_available']);self.assertTrue(data['search_pending'])
            self.assertTrue(data['fixed_target'])
            self.assertEqual((data['latitude'],data['longitude']),pts[0])
            self.assertEqual(data['individual_seconds'][0],0.)
            self.assertFalse(data['within_tolerance']);self.assertFalse(data['traffic_verified'])
            self.assertFalse(data['traffic_joint_model_within_tolerance'])
            self.assertEqual(data['meeting_accuracy_m'],13)
            self.assertEqual(data['uncertainty_status'],'car_profile_not_supported')
            self.assertEqual(data['uncertainty_method'],'not_evaluated')
            self.assertNotIn('meeting_timestamp',data)
            self.assertFalse(c.publish_local_progress(result,list(groups.points),c.active_records,1024,64))

    async def test_exact_activation_does_not_reuse_changed_raw_at_same_timestamp(self):
        import time
        from tile_test.search import point_tile
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            pts=[BASE,east(BASE,100)]
            a=raw(pts,[((1,2),{})]);k=point_tile(BASE)
            rec=fixtures.record(k,a['elements'],when=time.time())
            await c.activate({k:rec})
            first=c.graph
            changed=raw([BASE,east(BASE,200)],[((1,2),{})])
            await c.activate({k:{**rec,'raw':{**rec['raw'],'elements':changed['elements']}}})
            self.assertIsNot(c.graph,first)
            self.assertGreater(c.graph.edges[0].length,first.edges[0].length)


class TrafficAstar(unittest.TestCase):
    def test_random_fixed_traffic_costs_against_dijkstra(self):
        from math import inf
        rng=random.Random(325001)
        for trial in range(160):
            pts=[(BASE[0]+.0008*(i//4),BASE[1]+.001*(i%4)) for i in range(16)]
            ways=[((i+1,j+1),{'oneway':rng.choice(['yes','no','no']),'maxspeed':str(rng.choice([15,30,60,100]))})
                  for i in range(16) for j in range(i+1,16) if j-i==4 or (j-i==1 and i//4==j//4)]
            p=driving_profile(raw(pts,ways));start,target=rng.sample(pts,2)
            args=({'car':p},[start,target],['car','stationary'],[CAR_CAP_KMH/3.6,0.],100)
            costs={};pieces={}
            for arc in p.arcs:
                key=(arc.edge,arc.forward)
                if rng.random()<.2:
                    rate=arc.base_time_s*rng.choice([2.,3.,inf])
                    pieces[key]=((0.,.5,arc.base_time_s),(.5,1.,rate))
                    costs[key]=.5*arc.base_time_s+.5*rate
            for alternative in (False,True):
                opts=dict(car_times=costs,car_pieces=pieces,alternative=alternative)
                try:
                    old,_=solve_profiles(*args,**opts,fixed_astar=False)
                except ValueError:
                    with self.assertRaises(ValueError): solve_profiles(*args,**opts)
                    continue
                new,_=solve_profiles(*args,**opts)
                self.assertEqual(old is None,new is None,trial)
                if old is not None:
                    self.assertAlmostEqual(old['travel_seconds'],new['travel_seconds'],places=7,msg=str(trial))
                    self.assertEqual((new['latitude'],new['longitude']),target)

    def test_relaxed_static_outside_bound_survives_added_open_attachments(self):
        from tile_test.driving import choices
        rng=random.Random(325002)
        verified=0;changed_snap_domain=0
        for trial in range(150):
            pts=[(BASE[0]+.001*(i//4),BASE[1]+.001*(i%4)) for i in range(16)]
            ways=[((i+1,j+1),{'maxspeed':'30'})
                  for i in range(16) for j in range(i+1,16) if j-i==4 or (j-i==1 and i//4==j//4)]
            p=driving_profile(raw(pts,ways));start,target=rng.sample(pts,2)
            args=({'car':p},[start,target],['car','stationary'],[CAR_CAP_KMH/3.6,0.],10)
            open_ids=rng.sample(range(16),4)
            idx=OpenNodeIndex(tuple((i+1,pts[i]) for i in open_ids))
            coverage=SimpleNamespace(contains=lambda p:True)
            candidates=[SimpleNamespace(key=(1,1),clearance_m=(10000.,10000.))]
            result,bound=solve_profiles(*args,alternative=True,optimistic_boundary=True,index=idx,coverage=coverage,candidates=candidates,fixed_proof_horizon=1000.)
            if not result: continue
            extra=[((a+1,b+1),{'maxspeed':'120'}) for a,b in (rng.sample(open_ids,2) for _ in range(3))]
            full=driving_profile(raw(pts,ways+extra))
            # Full radius coverage excludes a new road within either snap
            # domain. Arbitrary synthetic chords can violate that assumption.
            if any(choices(p,point,10,True,target=target_flag)!=choices(full,point,10,True,target=target_flag)
                   for point,target_flag in ((start,False),(target,True))):
                changed_snap_domain+=1
                continue
            extended,_=solve_profiles({'car':full},*args[1:],alternative=True)
            if extended:
                self.assertLessEqual(min(result['travel_seconds'],bound['lower_seconds']),extended['travel_seconds']+1e-7,trial)
                verified+=1
        self.assertGreater(verified,25)
        self.assertGreater(changed_snap_domain,0)
