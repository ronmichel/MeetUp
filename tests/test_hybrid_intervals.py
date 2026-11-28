"""Vector-first critical static paths, green interval alternatives."""
import time
import unittest
from test_traffic import (BASE, CAP, FakeClient, Matcher, Run, Tile,
                          pixel_to_latlon, profiles, raw, route, solve_profiles, xyz)
from test_green_raster import GREEN, straight
from test_joint_traffic import detours
from tile_test.traffic.lazy import needed

HYBRID={'traffic_strategy':'hybrid','optimization_tolerance':10}
RED=bytes((251,45,9,255))*512*512

class HybridTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)

    async def test_four_modes_on_short_critical_route(self):
        args,t=straight();r,b=solve_profiles(**args);m=Matcher(args['profiles']['car'])
        for strategy,expected in [('hybrid','vector'),('vector','vector'),('raster_first','raster'),('raster','raster')]:
            with self.subTest(strategy=strategy):
                c=FakeClient({('raster',t):GREEN});run=Run.start()
                _,_,meta,_=await route(c,{**HYBRID,'traffic_strategy':strategy},run,m,self.execute,args,r,b,{0})
                self.assertEqual(c.calls,[(expected,t)])
                if strategy=='hybrid': self.assertEqual(run.hybrid_primary_tiles,{t})
                if strategy=='raster_first': self.assertEqual(meta['traffic_status'],'green_interval_model')

    async def test_noncritical_traffic_car_green_no_vector(self):
        args,t=straight(1000);a,b=args['points'];from test_traffic import east
        args.update(points=[a,east(a,400),b],modes=['car','car','stationary'],speeds=[CAP,CAP,0])
        r,bb=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({('raster',t):GREEN});run=Run.start()
        result,_,meta,_=await route(c,HYBRID,run,m,self.execute,args,r,bb,{1})
        self.assertEqual(run.hybrid_primary_tiles,set());self.assertEqual(c.calls,[('raster',t)])
        self.assertEqual(meta['traffic_status'],'green_interval_model');self.assertEqual(meta['traffic_local_gap_seconds'],0.)
        self.assertAlmostEqual(result['travel_seconds'],r['travel_seconds'])
        self.assertGreater(meta['traffic_green_upper_individual_seconds'][1]-meta['traffic_green_nominal_individual_seconds'][1],10.)
        vector=FakeClient({});exact,_,_,_=await route(vector,{**HYBRID,'traffic_strategy':'vector'},Run.start(),m,self.execute,args,r,bb,{1})
        self.assertEqual(vector.calls,[('vector',t)])
        self.assertAlmostEqual(exact['travel_seconds'],result['travel_seconds'])

    async def test_cached_primary_raster_reused_before_vector_refinement(self):
        # Common target has its own edge in B. A short other-car branch
        # crosses the seam, with a previously cached raster halo in B.
        t=xyz(BASE);z,x,y=t;u=(z,x+1,y)
        a=pixel_to_latlon(*t,3500,2000);seam=pixel_to_latlon(*t,4096,2000)
        j,p,q=[pixel_to_latlon(*u,v,2000) for v in (500,700,3600)]
        pp=profiles(raw([a,seam,j,p,q],[((1,2,3,4,5),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[q,a,p],modes=['car','car','stationary'],speeds=[CAP,CAP,0],max_snap=5)
        r,bb=solve_profiles(**args);m=Matcher(pp['car']);c=FakeClient({('raster',t):GREEN});run=Run.start()
        self.assertGreater(r['individual_seconds'][0],r['individual_seconds'][1]/.75+10)
        c.cache['raster',u]=Tile(GREEN,time.monotonic()+120)
        result,_,meta,_=await route(c,HYBRID,run,m,self.execute,args,r,bb,{0,1})
        self.assertEqual(run.hybrid_primary_tiles,{u});self.assertEqual(c.calls,[('raster',t),('vector',u)])
        self.assertEqual(meta['traffic_status'],'green_interval_model');self.assertAlmostEqual(result['travel_seconds'],r['travel_seconds'])
        self.assertEqual(meta['traffic_local_gap_seconds'],0.)
        # Cold cache: critical route gets vector before the other route gets
        # raster. Mixed-format seam may still require a vector refinement.
        c=FakeClient({('raster',t):GREEN});run=Run.start()
        _,_,meta,_=await route(c,HYBRID,run,m,self.execute,args,r,bb,{0,1})
        self.assertEqual(c.calls[:2],[('vector',u),('raster',t)])
        self.assertNotIn(('raster',u),c.calls)

    async def test_cached_vector_redirects_to_raster_not_obsolete_primary(self):
        args,t,u,v,slow=detours();r,b=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({('raster',u):RED})
        c.cache['vector',t]=Tile((slow,),time.monotonic()+120);run=Run.start()
        _,_,meta,_=await route(c,HYBRID,run,m,self.execute,args,r,b,{0})
        self.assertEqual(run.hybrid_primary_tiles,{t});self.assertEqual(c.calls,[('raster',u),('vector',u)])
        self.assertEqual(meta['traffic_status'],'vector_model')
        self.assertNotIn(('raster',v),c.calls)

    async def test_map_gate_defers_primary_definition_and_preserves_it_after_yield(self):
        args,t,u,v,slow=detours();r,b=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({('vector',t):(slow,),('raster',u):RED});run=Run.start()
        async def deny(*_): return False
        _,_,meta,_=await route(c,HYBRID,run,m,self.execute,args,r,b,{0},before_fetch=deny)
        self.assertIsNone(run.hybrid_primary_tiles);self.assertEqual(c.calls,[]);self.assertEqual(meta['traffic_reason'],'osm_first')
        checks=[]
        async def once(*_): checks.append(1);return len(checks)==1
        await route(c,HYBRID,run,m,self.execute,args,r,b,{0},before_fetch=once)
        self.assertEqual(c.calls,[('vector',t)]);self.assertEqual(run.hybrid_primary_tiles,{t})
        # Simulate a new static solution after expansion. It is deliberately
        # a different primary route, but must not redefine the refresh plan.
        changed,_=solve_profiles(**args,car_times={(a.edge,a.forward):a.base_time_s*10 for a in m.profile.arcs if a.edge==1},traffic_sources={0})
        self.assertIn(u,needed(m.profile,m,changed,{0})[0])
        await route(c,HYBRID,run,m,self.execute,args,changed,b,{0})
        self.assertEqual(run.hybrid_primary_tiles,{t});self.assertEqual(c.calls,[('vector',t),('raster',u),('vector',u)])

    async def test_green_budget_fallback_is_interval_not_legacy_estimate(self):
        args,t=straight();r,b=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({('raster',t):GREEN},True)
        _,_,meta,_=await route(c,HYBRID,Run.start(),m,self.execute,args,r,b,{0})
        self.assertEqual(c.calls,[('raster',t)]);self.assertEqual(meta['traffic_status'],'green_interval_model')
        self.assertFalse(meta['traffic_verified'])

    async def test_cache_only_does_not_commit_primary_or_fetch(self):
        args,t=straight();r,b=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({});run=Run.start()
        await route(c,HYBRID,run,m,self.execute,args,r,b,{0},cache_only=True)
        self.assertIsNone(run.hybrid_primary_tiles);self.assertEqual(c.calls,[])
        await route(c,HYBRID,run,m,self.execute,args,r,b,{0});self.assertEqual(c.calls,[('vector',t)])

    async def test_hybrid_green_snapshot_publishes_nominal_in_coordinator(self):
        import tempfile
        from test_mode_switches import init_modes
        import test_variable_people as people_tests
        args,t=straight();a,b=args['points'];data=raw([a,b],[((1,2),{'maxspeed':'36'})])
        with tempfile.TemporaryDirectory() as td:
            c=init_modes(people_tests.CoordinatorTests().make(td,[a,b],[5,5],data),2)
            c.run_number=0;c.entry_tag='test';c._mode_started=True;c._queue_mode_refresh=lambda:None;c.data={}
            c.settings.update(HYBRID,max_snap=5)
            c.set_mode(0,'car',True);c.set_mode(1,'stationary',True)
            c.data=await c._async_update_data();static=c.data['travel_seconds']
            c.traffic_client=FakeClient({('raster',t):GREEN},True);c.set_traffic(0,True)
            c.data=await c._async_update_data()
            self.assertEqual(c.traffic_client.calls,[('raster',t)])
            self.assertTrue(c.data['route_available']);self.assertAlmostEqual(c.data['travel_seconds'],static,places=3)
            self.assertEqual(c.data['car_model'],'osm_traffic_estimate')
            self.assertGreater(c.data['traffic_green_upper_seconds'],c.data['travel_seconds'])
            self.assertTrue(c.data['traffic_joint_model_within_tolerance']);self.assertFalse(c.data['traffic_verified'])
