"""Green-only raster intervals, joint scheduler and nominal publication."""
import math
import random
import time
import tempfile
import unittest

from test_traffic import (BASE, CAP, FakeClient, Feature, Matcher, Run, Tile,
                          east, pixel_to_latlon, profiles, raw, route, solve_profiles, xyz)
from tile_test.traffic.matching import Observation, raster_green_at, pixel, green_rows
from tile_test.traffic.optimization import bounds_and_incumbent
from test_mode_switches import init_modes
import test_variable_people as people_tests

GREEN=bytes((42,229,123,255))*512*512
SETTINGS={'traffic_strategy':'raster_first','optimization_tolerance':10}


def straight(metres=200):
    tile=xyz(BASE)
    a=pixel_to_latlon(*tile,2048,2048);b=east(a,metres)
    pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
    return dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=5),tile

class GreenMatchingTests(unittest.TestCase):
    def test_green_only_interval_and_non_green_never_changes_cost(self):
        args,tile=straight();p=args['profiles']['car'];m=Matcher(p)
        for rgb,state in [((42,229,123,255),'raster_green'),((255,193,5,255),'raster_needs_vector'),((251,45,9,255),'raster_needs_vector'),((173,0,0,255),'raster_needs_vector'),((239,244,246,255),'raster_needs_vector'),((0,0,0,0),'raster_needs_vector')]:
            with self.subTest(rgb=rgb):
                obs,pieces,_,_=m.observations({}, {tile:Tile(bytes(rgb)*512*512,time.monotonic()+120)},green_only=True)
                for arc in p.arcs:
                    o=obs[arc.edge,arc.forward];base=arc.base_time_s
                    self.assertEqual(o.state,state);self.assertEqual(o.lo,base);self.assertEqual(o.estimate,base)
                    self.assertEqual(o.hi,base/.75 if state=='raster_green' else math.inf)
                self.assertEqual(m.cost_overlay(obs,pieces),({},{}))

    def test_mixed_side_and_unrecognized_colour_rejected(self):
        args,tile=straight();p=args['points'][0];x,y=map(math.floor,pixel(p,tile))
        for rgba in ((251,45,9,255),(148,31,10,255),(255,5,5,128),(123,123,123,255)):
            image=bytearray(GREEN);i=((y+3)*512+x)*4;image[i:i+4]=bytes(rgba)
            self.assertFalse(raster_green_at({tile:Tile(bytes(image),100)},tile,p))
        self.assertTrue(raster_green_at({tile:Tile(GREEN,100)},tile,p))

    def test_seam_requires_adjoining_raster(self):
        tile=xyz(BASE);z,x,y=tile;p=pixel_to_latlon(*tile,4095,2048)
        tiles={tile:Tile(GREEN,100)}
        self.assertFalse(raster_green_at(tiles,tile,p))
        tiles[z,x+1,y]=Tile(GREEN,100)
        self.assertTrue(raster_green_at(tiles,tile,p))

    def test_compact_masks_match_direct_pixel_check(self):
        tile=xyz(BASE);z,x,y=tile;p=pixel_to_latlon(*tile,4095,2048)
        rng=random.Random(3344);colours=[(42,229,123,255),(39,165,94,255),(0,0,0,0),(251,45,9,255),(42,229,123,128)]
        for _ in range(3):
            tiles={}
            for t in (tile,(z,x+1,y)):
                image=bytearray(GREEN)
                for i in range(100):
                    px=rng.randrange(512);py=rng.randrange(240,273);j=(py*512+px)*4
                    image[j:j+4]=bytes(rng.choice(colours))
                tiles[t]=Tile(bytes(image),100)
            masks={t:green_rows(v.data) for t,v in tiles.items()}
            for px in (4000,4070,4095,4100,4150):
                for py in (2000,2048,2100):
                    point=pixel_to_latlon(*tile,px,py);t=xyz(point)
                    self.assertEqual(raster_green_at(tiles,t,point),raster_green_at(tiles,t,point,masks))

    def test_mode_cache_not_reused_across_legacy_and_green(self):
        args,tile=straight();m=Matcher(args['profiles']['car']);r={tile:Tile(GREEN,time.monotonic()+120)}
        self.assertEqual(m.observations({},r)[0][0,True].state,'raster_unknown')
        self.assertEqual(m.observations({},r,green_only=True)[0][0,True].state,'raster_green')
        self.assertEqual(m.observations({},r)[0][0,True].state,'raster_unknown')

    def test_sparse_masks_match_original_classification(self):
        from tile_test.traffic.matching import green_colour
        rng=random.Random(335)
        for size in (256,512):
            image=bytearray(size*size*4)
            for _ in range(2000):
                x=rng.randrange(size);y=rng.randrange(size);k=4*(y*size+x)
                image[k:k+4]=bytes(rng.choice([(42,229,123,255),(255,5,5,255),(1,2,3,7),(39,165,94,128)]))
            expected_bad=[0]*size;expected_core=[0]*size
            for k in range(0,len(image),4):
                y,x=divmod(k//4,size);cls=green_colour(*image[k:k+4])
                if cls<0: expected_bad[y]|=1<<x
                elif cls==2: expected_core[y]|=1<<x
            self.assertEqual(green_rows(bytes(image)),(tuple(expected_bad),tuple(expected_core),size))

    def test_additive_vectors_with_fixed_raster_match_cold_overlay(self):
        args,tile=straight();profile=args['profiles']['car'];matcher=Matcher(profile)
        raster={tile:Tile(GREEN,100.)};memo={}
        first=matcher.observations({},raster,memo,green_only=True)
        vectors={tile:Tile((),100.)}
        after=matcher.observations(vectors,raster,memo,green_only=True)
        self.assertIsNotNone(memo['incremental_edges'])
        self.assertEqual(after,Matcher(profile).observations(vectors,raster,green_only=True))
        self.assertNotEqual(first,after)
        # A replaced raster must rebuild rather than preserve stale halo proof.
        changed={tile:Tile(bytes(len(GREEN)),100.)}
        after=matcher.observations(vectors,changed,memo,green_only=True)
        self.assertIsNone(memo['incremental_edges'])
        self.assertEqual(after,Matcher(profile).observations(vectors,changed,green_only=True))

class GreenLazyTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)

    async def test_short_green_route_skips_vector_and_exposes_nominal(self):
        args,tile=straight();initial,bb=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({('raster',tile):GREEN})
        result,_,meta,_=await route(c,SETTINGS,Run.start(),m,self.execute,args,initial,bb,{0})
        self.assertEqual(c.calls,[('raster',tile)])
        self.assertEqual(meta['traffic_status'],'green_interval_model');self.assertFalse(meta['traffic_verified'])
        self.assertAlmostEqual(result['travel_seconds'],initial['travel_seconds']/.75,places=5)
        self.assertAlmostEqual(meta['traffic_green_nominal_individual_seconds'][0],initial['travel_seconds'],places=5)
        self.assertAlmostEqual(meta['traffic_local_gap_seconds'],initial['travel_seconds']/3,places=5)

    async def test_long_green_route_refines_vector(self):
        args,tile=straight(600);initial,bb=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({('raster',tile):GREEN})
        result,_,meta,_=await route(c,SETTINGS,Run.start(),m,self.execute,args,initial,bb,{0})
        self.assertEqual(c.calls,[('raster',tile),('vector',tile)])
        self.assertEqual(meta['traffic_status'],'vector_model');self.assertAlmostEqual(result['travel_seconds'],initial['travel_seconds'])
        self.assertNotIn('traffic_green_upper_seconds',meta)

    async def test_red_requires_vector_and_does_not_slow_nominal(self):
        args,tile=straight();initial,bb=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({('raster',tile):bytes((251,45,9,255))*512*512},True)
        result,_,meta,_=await route(c,SETTINGS,Run.start(),m,self.execute,args,initial,bb,{0})
        self.assertAlmostEqual(result['travel_seconds'],initial['travel_seconds']);self.assertFalse(meta['traffic_model_complete']);self.assertIsNone(meta['traffic_incumbent_seconds'])
        self.assertIn('raster_needs_vector',meta['traffic_path_states'])
        self.assertEqual(meta['traffic_reason'],'budget_exhausted')

    async def test_cached_vector_preferred_to_raster(self):
        args,tile=straight();initial,bb=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({})
        c.cache['vector',tile]=Tile((),time.monotonic()+120)
        _,_,meta,_=await route(c,SETTINGS,Run.start(),m,self.execute,args,initial,bb,{0})
        self.assertEqual(c.calls,[]);self.assertEqual(meta['traffic_status'],'vector_model')

    async def test_cache_only_and_snapshot_expiry(self):
        args,tile=straight();initial,bb=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({('raster',tile):GREEN})
        c.cache['raster',tile]=Tile(GREEN,time.monotonic()+120);run=Run.for_refresh(c,SETTINGS)
        c.clock=lambda:time.monotonic()+200
        result,_,meta,_=await route(c,SETTINGS,run,m,self.execute,args,initial,bb,{0},cache_only=True)
        self.assertEqual(c.calls,[]);self.assertFalse(meta['traffic_snapshot_expired']);self.assertTrue(meta['traffic_refresh_due']);self.assertNotEqual(meta['traffic_reason'],'snapshot_expired')
        self.assertGreater(result['travel_seconds'],initial['travel_seconds'])
        _,_,meta,_=await route(c,SETTINGS,Run.for_refresh(c,SETTINGS),m,self.execute,args,initial,bb,{0},cache_only=True)
        self.assertEqual(c.calls,[]);self.assertEqual(meta['traffic_raster_tiles_used'],0)

    async def test_gate_before_vector_refinement(self):
        args,tile=straight(600);initial,bb=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=FakeClient({('raster',tile):GREEN});checks=[]
        async def gate(*_): checks.append(1);return len(checks)==1
        run=Run.start()
        _,_,meta,_=await route(c,SETTINGS,run,m,self.execute,args,initial,bb,{0},before_fetch=gate)
        self.assertEqual(c.calls,[('raster',tile)]);self.assertEqual(meta['traffic_reason'],'osm_first')
        await route(c,SETTINGS,run,m,self.execute,args,initial,bb,{0})
        self.assertEqual(c.calls,[('raster',tile),('vector',tile)])

    async def test_noncritical_green_person_needs_no_vector(self):
        # The first car uses the static model. The second car's green
        # interval is wider than the 10 s tolerance, but still noncritical.
        args,tile=straight(1000);p=args['profiles']['car'];m=Matcher(p)
        a,b=args['points'];c=east(a,400)
        args.update(points=[a,c,b],modes=['car','car','stationary'],speeds=[CAP,CAP,0])
        initial,bb=solve_profiles(**args);client=FakeClient({('raster',tile):GREEN})
        _,_,meta,_=await route(client,SETTINGS,Run.start(),m,self.execute,args,initial,bb,{1})
        self.assertEqual(client.calls,[('raster',tile)]);self.assertAlmostEqual(meta['traffic_local_gap_seconds'],0,places=5)
        self.assertGreater(meta['traffic_green_upper_individual_seconds'][1]-meta['traffic_green_nominal_individual_seconds'][1],10)

class IntervalReferenceTests(unittest.TestCase):
    def test_independent_green_intervals_can_change_route_even_if_uniform_extremes_do_not(self):
        args,_=straight();a,b=args['points'];c=east(a,400);d=east(a,600);e=east(a,800)
        # a-b is approach, b-c-d is short branch, b-f-d is longer branch,
        # d-e is exit. Distinct roads may switch despite uniformly green tiles.
        f=(c[0]+.0005,c[1]);pp=profiles(raw([a,b,c,d,e,f],[((1,2,3,4,5),{'maxspeed':'36'}),((2,6,4),{'maxspeed':'36'})]))
        args.update(profiles=pp,points=[a,e]);profile=pp['car']
        obs={(arc.edge,arc.forward):Observation(arc.base_time_s,arc.base_time_s,arc.base_time_s/.75,'raster_green') for arc in profile.arcs}
        low,lb=solve_profiles(**args);upper,lower,_,relaxed=bounds_and_incumbent(args,profile,obs,{}, {},{0},low,lb)
        self.assertIsNotNone(upper);self.assertFalse(relaxed)
        self.assertEqual([j for j,_,a,b in lower['route_paths'][0] if a!=b],[j for j,_,a,b in upper['route_paths'][0] if a!=b])
        primary={j for j,_,a,b in low['route_paths'][0] if a!=b}
        # Only direct-branch arcs slow; approach/exit cost is common.
        actual={k:o.hi if k[0] in primary else o.lo for k,o in obs.items()}
        switched,_=solve_profiles(**args,car_times=actual,traffic_sources={0})
        self.assertNotEqual([j for j,_,a,b in switched['route_paths'][0] if a!=b],[j for j,_,a,b in lower['route_paths'][0] if a!=b])
        self.assertGreater(upper['travel_seconds']-lower['travel_seconds'],10)
        self.assertLessEqual(lower['travel_seconds'],switched['travel_seconds']+1e-6)
        self.assertLessEqual(switched['travel_seconds'],upper['travel_seconds']+1e-6)

    def test_random_independent_interval_values_enclosed(self):
        rng=random.Random(334);a,b=straight()[0]['points'];c=east(a,70);d=east(a,140)
        pp=profiles(raw([a,c,d,b],[((1,2,3,4),{'maxspeed':'36'})]));profile=pp['car']
        for n in (2,3,4):
            pts=[a,c,d,b][:n-1]+[b];modes=['car']+['walking' if i%2 else 'car' for i in range(1,n)];sources={i for i,m in enumerate(modes) if m=='car'}
            args=dict(profiles=pp,points=pts,modes=modes,speeds=[CAP if m=='car' else 5/3.6 for m in modes],max_snap=5)
            for _ in range(20):
                obs={};actual={}
                for arc in profile.arcs:
                    k=(arc.edge,arc.forward);base=arc.base_time_s
                    if rng.random()<.5:
                        obs[k]=Observation(base,base,base/.75,'raster_green');actual[k]=rng.uniform(base,base/.75)
                    else:
                        t=base*rng.uniform(1,3);obs[k]=Observation(t,t,t,'vector');actual[k]=t
                costs={k:o.estimate for k,o in obs.items()};nominal,nb=solve_profiles(**args,car_times=costs,traffic_sources=sources)
                upper,low,_,relaxed=bounds_and_incumbent(args,profile,obs,costs,{},sources,nominal,nb)
                exact,_=solve_profiles(**args,car_times=actual,traffic_sources=sources)
                self.assertIsNotNone(upper);self.assertIsNotNone(low);self.assertFalse(relaxed)
                self.assertLessEqual(low['travel_seconds'],exact['travel_seconds']+1e-6)
                self.assertLessEqual(exact['travel_seconds'],upper['travel_seconds']+1e-6)

class GreenPublicationTests(unittest.IsolatedAsyncioTestCase):
    async def test_coordinator_publishes_nominal_and_keeps_pessimistic_bound(self):
        args,tile=straight();a,b=args['points'];data=raw([a,b],[((1,2),{'maxspeed':'36'})])
        with tempfile.TemporaryDirectory() as td:
            c=init_modes(people_tests.CoordinatorTests().make(td,[a,b],[5,5],data),2)
            c.run_number=0;c.entry_tag='test';c._mode_started=True;c._queue_mode_refresh=lambda:None;c.data={}
            c.settings.update(SETTINGS,max_snap=5)
            c.set_mode(0,'car',True);c.set_mode(1,'stationary',True)
            c.data=await c._async_update_data();static=c.data['travel_seconds']
            c.traffic_client=FakeClient({('raster',tile):GREEN});c.set_traffic(0,True)
            c.data=await c._async_update_data()
            self.assertEqual(c.traffic_client.calls,[('raster',tile)])
            self.assertTrue(c.data['route_available']);self.assertAlmostEqual(c.data['travel_seconds'],static,places=3)
            self.assertGreater(c.data['traffic_green_upper_seconds'],c.data['travel_seconds'])
            self.assertTrue(c.data['traffic_joint_model_within_tolerance']);self.assertFalse(c.data['traffic_verified'])
