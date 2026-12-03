"""Regression tests for the interleaved OSM/traffic scheduler and witnesses."""
import math
import random
import tempfile
import time
import unittest
from unittest.mock import patch

import test_tiles as fixtures
from osm_fixtures import subset_raw
from test_mode_switches import init_modes
from test_traffic import FakeClient, CAP, Feature, Tile, Run, route, Matcher, solve_profiles, profiles, raw, east, BASE, xyz, pixel_to_latlon
from test_traffic_refresh import ClockClient
from tile_test.traffic.matching import Observation
from tile_test.traffic.optimization import bounds_and_incumbent
from tile_test.search import point_tile
from tile_test.tiles import tile_bbox


def detours(*,oneway=False):
    tile=xyz(BASE);z,x,y=tile
    # Unique approach edges keep the start and target snaps independent of
    # the choice of the central alternative. North/south detours need other tiles.
    a,b,c,d,e,f,g,h=[pixel_to_latlon(*tile,*p) for p in ((2800,3500),(3000,3500),(3600,3500),(3800,3500),(3000,4300),(3600,4300),(3000,-500),(3600,-500))]
    data=raw([a,b,c,d,e,f,g,h],[((1,2),{'maxspeed':'36'}),((2,3),{'maxspeed':'36'}),((3,4),{'maxspeed':'36'}),((2,5,6,3),{'maxspeed':'36',**({'oneway':'yes'} if oneway else {})}),((2,7,8,3),{'maxspeed':'36'})])
    pp=profiles(data);args=dict(profiles=pp,points=[a,d],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
    return args,tile,(z,x,y+1),(z,x,y-1),Feature((b,c),'residential',.1,3.6,False,True)


class JointLazyTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)

    async def test_warm_partial_vector_proof_deferred_and_finally_required(self):
        args,a,b,c,slow=detours()
        initial,bb=solve_profiles(**args)
        async def scenario(fail):
            matcher=Matcher(args['profiles']['car'])
            client=FakeClient({('vector',b):()})
            client.cache['vector',a]=Tile((slow,),time.monotonic()+120)
            calls=[]
            async def execute(fn,*values):
                if fn is bounds_and_incumbent: calls.append(len(client.calls))
                return fn(*values)
            if fail:
                async def blocked(kind,tile,settings,**kw):
                    client.calls.append((kind,tile));return None,'budget_exhausted'
                client.fetch=blocked
            result,_,meta,_=await route(client,{'traffic_strategy':'vector'},Run.start(),matcher,execute,args,initial,bb,{0},prefer_missing_nominal=True)
            self.assertTrue(client.calls)
            # Proof must happen AFTER a download attempt, even if it fails.
            self.assertTrue(calls)
            self.assertGreater(calls[0],0)
            return result,meta
        result,meta=await scenario(False)
        self.assertIsNotNone(result)
        self.assertTrue(meta['traffic_model_complete'])
        result,meta=await scenario(True)
        self.assertIsNotNone(result)
        self.assertFalse(meta['traffic_model_complete'])

    async def test_speculative_rejection_rechecks_optimistic_gate(self):
        args,a,b,c,slow=detours()
        initial,bb=solve_profiles(**args)
        client=FakeClient({('vector',b):()})
        client.cache['vector',a]=Tile((slow,),time.monotonic()+120)
        calls=[]
        async def gate(candidate,bounds,obs,rasters):
            calls.append(dict(bounds))
            return not bounds.get('traffic_gate_speculative')
        result,_,meta,_=await route(client,{'traffic_strategy':'vector'},Run.start(),Matcher(args['profiles']['car']),
                                    self.execute,args,initial,bb,{0},before_fetch=gate)
        self.assertTrue(calls[0]['traffic_gate_speculative'])
        self.assertTrue(any(v.get('traffic_optimistic_model') for v in calls[1:]))
        self.assertTrue(client.calls)
        self.assertNotEqual(meta['traffic_reason'],'osm_first')

    async def test_speculative_rejection_with_actual_closure_reaches_real_gate(self):
        args,a,b,c,slow=detours()
        initial,bb=solve_profiles(**args)
        # Close the direct central road in both directions. The missing
        # detour tile still needs observations, regardless of that closure.
        graph=args['profiles']['car'].graph
        edge=graph.edges[1]
        x,y=graph.nodes[edge.u],graph.nodes[edge.v]
        features=(Feature((x,y),'residential',0.,0.,True,True),
                  Feature((y,x),'residential',0.,0.,True,True))
        client=FakeClient({})
        client.cache['vector',a]=Tile(features,time.monotonic()+120)
        calls=[]
        async def gate(candidate,bounds,obs,rasters):
            calls.append((bool(bounds.get('traffic_gate_speculative')),
                          any(o.estimate==math.inf for o in obs.values())))
            return not bounds.get('traffic_gate_speculative')
        result,_,meta,_=await route(client,{'traffic_strategy':'vector'},Run.start(),Matcher(args['profiles']['car']),
                                    self.execute,args,initial,bb,{0},before_fetch=gate)
        self.assertTrue(calls[0][0])
        self.assertTrue(calls[0][1])
        self.assertIn((False,True),calls)
        self.assertTrue(client.calls)
        self.assertIsNotNone(result)
        self.assertNotEqual(meta['traffic_reason'],'osm_first')

    async def test_static_shortcut_avoids_all_alternative_tiles(self):
        args,a,b,c,_=detours();p=Matcher(args['profiles']['car']);r,bb=solve_profiles(**args)
        client=FakeClient({})
        with self.assertLogs('tile_test.traffic.lazy.detail',level='DEBUG') as logs:
            result,_,meta,_=await route(client,{},Run.start(),p,self.execute,args,r,bb,{0})
        self.assertEqual(client.calls,[('vector',a)])
        self.assertAlmostEqual(result['travel_seconds'],r['travel_seconds'])
        self.assertAlmostEqual(meta['traffic_incumbent_seconds'],r['travel_seconds'])
        self.assertEqual(meta['traffic_local_gap_seconds'],0.)
        self.assertFalse(meta['traffic_snap_relaxed'])
        self.assertIn('static shortcut',' '.join(logs.output))

    async def test_map_yield_after_congestion_preserves_incumbent_and_pinned_tiles(self):
        args,a,b,c,slow=detours();p=Matcher(args['profiles']['car']);r,bb=solve_profiles(**args)
        client=FakeClient({('vector',a):(slow,)})
        decisions=[]
        async def gate(candidate,bounds,obs,rasters):
            decisions.append((candidate['travel_seconds'],bool(bounds.get('traffic_gate_speculative'))))
            return len(decisions)==1
        run=Run.start()
        result,_,meta,_=await route(client,{},run,p,self.execute,args,r,bb,{0},before_fetch=gate)
        self.assertEqual(client.calls,[('vector',a)])
        self.assertGreaterEqual(len(decisions),2)
        self.assertGreater(decisions[1][0],decisions[0][0])
        self.assertFalse(decisions[-1][1])
        self.assertEqual(meta['traffic_reason'],'osm_first')
        self.assertTrue(meta['traffic_pending'])
        self.assertTrue(meta['traffic_estimate_selected'])
        self.assertTrue(meta['traffic_data_incomplete'])
        self.assertLess(result['travel_seconds'],meta['traffic_incumbent_seconds'])
        self.assertGreater(meta['traffic_local_gap_seconds'],10)
        pinned=run.snapshot['vector',a]
        result2,_,meta2,_=await route(client,{},run,p,self.execute,args,r,bb,{0})
        self.assertEqual(client.calls,[('vector',a),('raster',b),('vector',b)])
        self.assertLessEqual(result2['travel_seconds'],result['travel_seconds']+1e-7)
        self.assertLess(meta2['traffic_incumbent_seconds'],meta['traffic_incumbent_seconds'])
        self.assertLessEqual(meta2['traffic_local_gap_seconds'],1e-8)
        self.assertIs(run.snapshot['vector',a],pinned)
        self.assertNotIn(('vector',c),client.calls)

    async def test_cached_alternative_already_optimal_no_new_request(self):
        args,a,b,c,slow=detours();p=Matcher(args['profiles']['car']);r,bb=solve_profiles(**args)
        client=FakeClient({})
        client.cache['vector',a]=Tile((slow,),time.monotonic()+120)
        client.cache['vector',b]=Tile((),time.monotonic()+120)
        result,_,meta,_=await route(client,{},Run.start(),p,self.execute,args,r,bb,{0})
        self.assertEqual(client.calls,[])
        self.assertGreater(result['travel_seconds'],r['travel_seconds'])
        self.assertEqual(meta['traffic_local_gap_seconds'],0.)
        self.assertIsNotNone(meta['traffic_incumbent_seconds'])
        self.assertFalse(meta['traffic_verified'])

    async def test_osm_wait_does_not_consume_traffic_work_budget(self):
        args,a,_,_,_=detours();p=Matcher(args['profiles']['car']);r,bb=solve_profiles(**args)
        client=ClockClient();clock=[100.]
        async def gate(*_): return False
        with patch('tile_test.traffic.lazy.time.monotonic',side_effect=lambda:clock[0]):
            run=Run.for_refresh(client,{})
            _,_,meta,_=await route(client,{},run,p,self.execute,args,r,bb,{0},before_fetch=gate)
            self.assertEqual(meta['traffic_reason'],'osm_first')
            clock[0]+=120
            rr,_,meta,_=await route(client,{},run,p,self.execute,args,r,bb,{0})
        self.assertEqual(client.calls,[('vector',a)])
        self.assertIsNotNone(meta['traffic_incumbent_seconds'])
        self.assertAlmostEqual(rr['travel_seconds'],r['travel_seconds'])

    async def test_failed_fetch_not_repeated_after_osm_yield(self):
        args,a,_,_,_=detours();p=Matcher(args['profiles']['car']);r,bb=solve_profiles(**args)
        client=FakeClient({});calls=[]
        async def fail(kind,tile,*args,**kw): calls.append((kind,tile));return None,'http_503'
        client.fetch=fail;run=Run.start()
        for _ in range(2):
            await route(client,{'traffic_strategy':'vector'},run,p,self.execute,args,r,bb,{0})
        self.assertEqual(calls,[('vector',a)])
        self.assertEqual(run.requests,1)


class JointMapTests(unittest.IsolatedAsyncioTestCase):
    def setup_map(self,td,slow_static=False,extra_detour=False):
        tile=xyz(BASE);z,x,y=tile;other=(z,x+1,y)
        a,b,s,t,c,d=[pixel_to_latlon(*tile,*p) for p in ((3850,2000),(3850,2200),(3950,2000),(3950,2200),(4200,2000),(4200,2200))]
        pts=[a,b,s,t,c,d];ways=[((1,3),{'maxspeed':'36'}),((4,2),{'maxspeed':'36'}),((3,4),{'maxspeed':'5' if slow_static else '36'}),((3,5),{'maxspeed':'36'}),((4,6),{'maxspeed':'36'}),((5,6),{'maxspeed':'36'})]
        if extra_detour:
            # Full OSM way overhangs to a different traffic tile. It is a
            # plausible candidate after extreme congestion, but the new
            # east map tile can reveal a much shorter route.
            pts.extend(pixel_to_latlon(*tile,*p) for p in ((3500,4300),(3800,4300)))
            ways.append(((3,7,8,4),{'maxspeed':'120'}))
        data=raw(pts,ways)
        c0,_=fixtures.CoordinatorTests().make(td,data,limit=100)
        init_modes(c0,2);c0.set_mode(0,'car',True);c0.set_mode(1,'stationary',True);c0.set_traffic(0,True)
        c0.settings['optimization_tolerance']=.1;c0.settings['max_snap']=5
        k=point_tile(a);c0.tile_disk.write(k,fixtures.record(k,subset_raw(data,tile_bbox(k))['elements'],when=time.time()))
        client=FakeClient({} if slow_static else {('vector',tile):(Feature((s,t),'residential',.01,.5,False,True) if extra_detour else Feature((s,t),'residential',.1,3.6,False,True),)})
        c0.traffic_client=client;c0._traffic_run=Run.start();timeline=[]
        download=c0.download_tile;fetch=client.fetch
        async def map_download(bbox):
            timeline.append(('osm',bbox));return await download(bbox)
        async def traffic_download(kind,tile,*args,**kw):
            timeline.append((kind,tile));return await fetch(kind,tile,*args,**kw)
        c0.download_tile=map_download;client.fetch=traffic_download
        return c0,[a,b],tile,other,timeline

    async def test_coordinator_prefetches_certified_witness_on_next_refresh(self):
        with tempfile.TemporaryDirectory() as td:
            c,points,a,b,timeline=self.setup_map(td,slow_static=True)
            result,checked,_=await c.search_tiles(points)
            self.assertTrue(checked)
            self.assertTrue(result['traffic_joint_model_within_tolerance'])
            self.assertIsNotNone(c._traffic_witness)
            # Public HA traffic results deliberately clear the plain
            # geographic within_tolerance flag while retaining the joint
            # conditional certificate. Warm evidence must still be reused.
            c.last_result={**result,'within_tolerance':False}
            client=c.traffic_client
            now=time.monotonic()
            old=client.cache['vector',b]
            client.cache['vector',b]=Tile(old.data,now+20.,now-100.)
            client.cache.pop(('vector',a))
            timeline.clear()
            c._traffic_run=Run.start()
            result2,checked,_=await c.search_tiles(points)
            self.assertTrue(checked)
            self.assertTrue(result2['traffic_joint_model_within_tolerance'])
            self.assertEqual(timeline,[('vector',a),('vector',b)])
            self.assertTrue(c._traffic_run.traffic_started)
            self.assertEqual(c._traffic_run.iterations,1)
            self.assertAlmostEqual(result2['travel_seconds'],result['travel_seconds'])

    async def test_static_solver_memo_only_reuses_identical_graph_inputs(self):
        with tempfile.TemporaryDirectory() as td:
            c,points,a,b,timeline=self.setup_map(td,slow_static=True)
            result,_,_=await c.search_tiles(points)
            self.assertIsNotNone(result)
            c.last_result=result
            c._traffic_run=Run.start()
            # Other test modules may reload the coordinator under the HA
            # stubs. Patch the exact function globals of this instance.
            globals_=type(c).run_mixed_solver.__wrapped__.__globals__
            from unittest.mock import Mock
            solver=Mock(wraps=globals_['solve_profiles'])
            with patch.dict(globals_,{'solve_profiles':solver}):
                warm,_=await c.run_mixed_solver(points)
                self.assertEqual(solver.call_count,0)
                self.assertAlmostEqual(warm['travel_seconds'],result['travel_seconds'])
                # A changed GPS point requires a new static solve.
                moved=[east(points[0],1),points[1]]
                await c.run_mixed_solver(moved)
                self.assertGreater(solver.call_count,0)

    async def test_map_first_before_first_traffic_request(self):
        with tempfile.TemporaryDirectory() as td:
            c,points,a,b,timeline=self.setup_map(td,slow_static=True)
            result,checked,reason=await c.search_tiles(points)
            self.assertIsNotNone(result)
            self.assertEqual(timeline[0],('osm',tile_bbox((b[2],b[1]))))
            self.assertTrue(all(k=='vector' for k,_ in timeline[1:]))
            self.assertEqual({t for k,t in timeline if k=='vector'},{a,b})
            self.assertTrue(result['traffic_joint_model_within_tolerance'])
            self.assertTrue(checked)

    async def test_congestion_reopens_map_before_second_traffic_batch(self):
        for recovery in (0.,500.):
            with self.subTest(recovery=recovery),tempfile.TemporaryDirectory() as td:
                c,points,a,b,timeline=self.setup_map(td,slow_static=False)
                c.settings['car_gps_recovery_m']=recovery
                result,checked,reason=await c.search_tiles(points)
                self.assertIsNotNone(result)
                missing=('osm',tile_bbox((b[2],b[1])))
                # A valid nearby vehicle root is not displaced by a
                # wider recovery radius. Congestion still triggers map
                # expansion before the second traffic batch.
                prefix=[('vector',a),missing]
                self.assertEqual(timeline,prefix+[('raster',b),('vector',b)])
                self.assertTrue(result['traffic_joint_model_within_tolerance'])
                self.assertTrue(checked)

    async def test_joint_order_avoids_obsolete_detour_download(self):
        timelines=[];results=[]
        for coordinated in (False,True):
            with tempfile.TemporaryDirectory() as td:
                c,points,a,b,timeline=self.setup_map(td,extra_detour=True)
                fn=c.search_tiles if coordinated else c._search_tiles_impl
                result,_,_=await fn(points)
                self.assertIsNotNone(result);timelines.append(timeline);results.append(result)
        # Uncoordinated traffic searches the longer detour first. Joint
        # scheduling discovers the cheaper eastern OSM connection instead.
        self.assertLess(sum(k=='vector' for k,_ in timelines[1]),sum(k=='vector' for k,_ in timelines[0]),timelines)
        self.assertAlmostEqual(results[0]['travel_seconds'],results[1]['travel_seconds'])

    async def test_map_cooldown_allows_provisional_traffic(self):
        with tempfile.TemporaryDirectory() as td:
            c,points,a,b,timeline=self.setup_map(td,slow_static=True)
            c.next_fetch=time.time()+300
            async def blocked(bbox): raise ValueError('Overpass cooldown active')
            c.download_tile=blocked
            result,checked,reason=await c.search_tiles(points)
            self.assertIsNotNone(result);self.assertFalse(checked)
            self.assertEqual(timeline,[('vector',a)])
            self.assertFalse(result.get('traffic_joint_model_within_tolerance',False))
            self.assertTrue(c.tile_progress['search_pending'])


class IntervalTests(unittest.TestCase):
    def test_raster_relative_interval_is_not_absolute_certificate(self):
        a,b=BASE,east(BASE,200);pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]));p=Matcher(pp['car'])
        tile=xyz(a);obs,_,_,_=p.observations({}, {tile:Tile(bytes((42,229,123,255))*512*512,time.monotonic()+120)})
        o=obs[0,True];base=pp['car'].by_edge[0][0].base_time_s
        self.assertAlmostEqual(o.relative_interval[0],base)
        self.assertAlmostEqual(o.relative_interval[1],base/.75)
        self.assertEqual(o.lo,base);self.assertEqual(o.hi,math.inf)

    def test_randomized_lower_and_incumbent_enclose_full_monotone_cost_model(self):
        rng=random.Random(20261127)
        # Two routes with unique common start/target edges. Unknown directed
        # arcs may slow or close; a verified incumbent cannot use them.
        a,b,c,d=BASE,east(BASE,100),east(BASE,300),east(BASE,400)
        e=(b[0]+.001,b[1]);f=(c[0]+.001,c[1])
        pp=profiles(raw([a,b,c,d,e,f],[((1,2,3,4),{'maxspeed':'36'}),((2,5,6,3),{'maxspeed':'36'})]))
        profile=pp['car'];args=dict(profiles=pp,points=[a,d],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
        witnessed=0
        for _ in range(60):
            obs={};actual={}
            for arc in profile.arcs:
                key=(arc.edge,arc.forward);cost=arc.base_time_s*rng.uniform(1,4)
                if arc.edge<=2 or rng.random()<.5:
                    obs[key]=Observation(cost,cost,cost,'vector');actual[key]=cost
                else: actual[key]=math.inf if rng.random()<.3 else cost
            costs={k:o.estimate for k,o in obs.items()};nominal,nb=solve_profiles(**args,car_times=costs,traffic_sources={0})
            upper,low,_,relaxed=bounds_and_incumbent(args,profile,obs,costs,{}, {0},nominal,nb)
            full,_=solve_profiles(**args,car_times=actual,traffic_sources={0})
            self.assertIsNotNone(low);self.assertIsNotNone(full)
            self.assertLessEqual(low['travel_seconds'],full['travel_seconds']+1e-6)
            if upper:
                witnessed+=1;self.assertLessEqual(full['travel_seconds'],upper['travel_seconds']+1e-6)
                self.assertFalse(relaxed)
        self.assertEqual(witnessed,60)

    def test_unknown_nearest_snap_relaxes_then_verified_open_locks(self):
        a,b,t=BASE,east(BASE,200),east(BASE,300)
        c,d=(a[0]+.00008,a[1]),(b[0]+.00008,b[1])
        pp=profiles(raw([a,b,c,d,t],[((1,2),{'maxspeed':'5'}),((3,4,2),{'maxspeed':'60'}),((2,5),{'maxspeed':'36'})]))
        profile=pp['car'];args=dict(profiles=pp,points=[a,t],modes=['car','stationary'],speeds=[CAP,0],max_snap=20)
        nominal,nb=solve_profiles(**args)
        nearest=nominal['traffic_snap_edges'][0][0]
        allobs={(arc.edge,arc.forward):Observation(arc.base_time_s,arc.base_time_s,arc.base_time_s,'unmonitored') for arc in profile.arcs}
        partial={k:o for k,o in allobs.items() if k[0]!=nearest}
        upper,low,_,relaxed=bounds_and_incumbent(args,profile,partial,{}, {},{0},nominal,nb)
        self.assertIsNone(upper);self.assertTrue(relaxed)
        full,_=solve_profiles(**args,car_times={k:math.inf for k in allobs if k[0]==nearest},traffic_sources={0})
        self.assertIsNotNone(full);self.assertLess(full['travel_seconds'],nominal['travel_seconds'])
        self.assertLessEqual(low['travel_seconds'],full['travel_seconds']+1e-6)
        upper,low,_,relaxed=bounds_and_incumbent(args,profile,allobs,{}, {},{0},nominal,nb)
        self.assertFalse(relaxed);self.assertAlmostEqual(low['travel_seconds'],nominal['travel_seconds'])
        self.assertAlmostEqual(upper['travel_seconds'],nominal['travel_seconds'])

    def test_raster_penalty_cannot_hide_unknown_faster_alternative(self):
        args,a,b,c,slow=detours(oneway=True);profile=args['profiles']['car'];m=Matcher(profile)
        vectors={a:Tile((slow,),time.monotonic()+120)}
        rasters={b:Tile(bytes((173,0,0,255))*512*512,time.monotonic()+120)}
        obs,pieces,_,_=m.observations(vectors,rasters);costs,pieces=m.cost_overlay(obs,pieces)
        nominal,nb=solve_profiles(**args,car_times=costs,car_pieces=pieces,traffic_sources={0})
        upper,low,_,relaxed=bounds_and_incumbent(args,profile,obs,costs,pieces,{0},nominal,nb)
        self.assertIsNotNone(upper);self.assertFalse(relaxed)
        self.assertGreater(upper['travel_seconds']-low['travel_seconds'],10.)
        self.assertLess(low['travel_seconds'],nominal['travel_seconds'])

    def test_mobile_two_to_four_with_mixed_modes_reference(self):
        rng=random.Random(12032)
        points=[east(BASE,m) for m in (0,100,200,300)]
        p,q=(points[1][0]+.001,points[1][1]),(points[2][0]+.001,points[2][1])
        pp=profiles(raw([*points,p,q],[((1,2,3,4),{'maxspeed':'36'}),((2,5,6,3),{'maxspeed':'36'})]))
        profile=pp['car']
        for n in (2,3,4):
            for trial in range(20):
                modes=['car']+['walking' if i%2 else 'car' for i in range(1,n)]
                sources={i for i,m in enumerate(modes) if m=='car' and (i==0 or trial%2==0)}
                args=dict(profiles=pp,points=points[:n-1]+[points[-1]],modes=modes,speeds=[CAP if m=='car' else 5/3.6 for m in modes],max_snap=5)
                obs={};full={}
                for arc in profile.arcs:
                    k=(arc.edge,arc.forward);cost=arc.base_time_s*rng.uniform(1,5)
                    if arc.edge<=2 or rng.random()<.4:
                        obs[k]=Observation(cost,cost,cost,'vector');full[k]=cost
                    else: full[k]=math.inf if rng.random()<.2 else cost
                costs={k:o.estimate for k,o in obs.items()}
                nominal,nb=solve_profiles(**args,car_times=costs,traffic_sources=sources)
                upper,low,_,relaxed=bounds_and_incumbent(args,profile,obs,costs,{},sources,nominal,nb)
                exact,_=solve_profiles(**args,car_times=full,traffic_sources=sources)
                self.assertIsNotNone(upper,(n,trial));self.assertIsNotNone(exact)
                self.assertFalse(relaxed)
                self.assertLessEqual(low['travel_seconds'],exact['travel_seconds']+1e-6)
                self.assertLessEqual(exact['travel_seconds'],upper['travel_seconds']+1e-6)


class OptimizedClosureLowerTests(unittest.TestCase):
    def test_confirmed_partial_closure_retained_in_fixed_radius_lower(self):
        args,tile,_,_,_=detours()
        args.update(optimize_car_snaps=True,car_start_walk=(False,False))
        p=args['profiles']['car']
        initial,bb=solve_profiles(**args)
        self.assertIsNotNone(initial)
        j=initial['route_paths'][0][1][0]
        obs={k:Observation(a.base_time_s,a.base_time_s,a.base_time_s,'unmonitored') for k,a in p.arc_by_key.items()}
        costs={};pieces={}
        for a in p.by_edge[j]:
            k=(j,a.forward);base=a.base_time_s
            obs[k]=Observation(base,math.inf,math.inf,'vector',closed=((.2,.8),))
            costs[k]=math.inf;pieces[k]=((0.,.2,base),(.2,.8,math.inf),(.8,1.,base))
        nominal,bounds=solve_profiles(**args,car_times=costs,car_pieces=pieces,traffic_sources={0})
        self.assertIsNotNone(nominal)
        high,low,_,relaxed=bounds_and_incumbent(args,p,obs,costs,pieces,{0},nominal,bounds)
        self.assertIsNotNone(high);self.assertIsNotNone(low)
        self.assertFalse(relaxed)
        self.assertAlmostEqual(high['travel_seconds'],low['travel_seconds'],places=6)
        self.assertGreater(low['travel_seconds'],initial['travel_seconds'])
