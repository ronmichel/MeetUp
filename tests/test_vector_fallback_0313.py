"""v0.3.13: distinguish absent traffic, missing tiles and uncertain matching."""
import math
import time
import unittest
from test_traffic import BASE, CAP, FakeClient, Feature, Matcher, Run, Tile, east, profiles, raw, route, solve_profiles, xyz, pixel_to_latlon
from test_green_raster import straight, GREEN
from tile_test.routing import interpolate
from tile_test.traffic.optimization import known_arc, witness


class VectorFallback(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)

    async def test_direct_partial_route_is_used_and_proven_not_detour(self):
        t=xyz(BASE)
        a,b,c,d,e,f=[pixel_to_latlon(*t,*p) for p in ((1000,2000),(1200,2000),(1800,2000),(2000,2000),(1200,2400),(1800,2400))]
        pp=profiles(raw([a,b,c,d,e,f],[((1,2,3,4),{'maxspeed':'36'}),((2,5,6,3),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[a,d],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
        initial,bb=solve_profiles(**args);m=Matcher(pp['car'])
        fs=(Feature((b,interpolate(b,c,.3)),'residential',.5,18.,False,True),)
        for strategy in ('vector','hybrid','raster_first'):
            with self.subTest(strategy=strategy):
                client=FakeClient({('vector',t):fs})
                r,_,meta,_=await route(client,{'traffic_strategy':strategy,'optimization_tolerance':0},Run.start(),m,self.execute,args,initial,bb,{0})
                self.assertTrue(meta['traffic_path_model_complete']);self.assertTrue(meta['traffic_model_complete'])
                self.assertIsNone(meta['traffic_reason']);self.assertAlmostEqual(meta['traffic_local_gap_seconds'],0.,places=6)
                self.assertIn('vector_fallback',meta['traffic_path_states']);self.assertEqual(meta['traffic_optimistic_uncertain_arcs'],0)
                self.assertTrue(all(j in (0,1,2) for j,_,_,_ in r['route_paths'][0]))
                self.assertEqual(client.calls,[('raster',t),('vector',t)] if strategy=='raster_first' else [('vector',t)])
                self.assertGreater(meta['traffic_path_osm_gap_fallback_m'],0.)

    async def test_missing_seam_tile_is_not_unmonitored_until_downloaded(self):
        t=xyz(BASE);z,x,y=t;other=(z,x+1,y)
        a,b=[pixel_to_latlon(*t,*p) for p in ((3900,2000),(4300,2000))]
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]));m=Matcher(pp['car'])
        fs=(Feature((a,interpolate(a,b,.2)),'residential',.5,18.,False,True),)
        self.assertEqual(m.edge_tiles(0),{t,other})
        obs,_,_,_=m.observations({t:Tile(fs,100.)},{})
        self.assertEqual(obs[0,True].state,'partial_vector');self.assertFalse(known_arc(obs[0,True]));self.assertFalse(obs[0,True].fallback)
        obs,_,_,_=m.observations({t:Tile(fs,100.),other:Tile((),100.)},{})
        self.assertEqual(obs[0,True].state,'vector_fallback');self.assertTrue(known_arc(obs[0,True]))
        self.assertAlmostEqual(obs[0,True].estimate,1.2*m.base_times[0,True],places=4)
        args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
        initial,bb=solve_profiles(**args);client=FakeClient({('vector',t):fs})
        client.cache['vector',t]=Tile(fs,time.monotonic()+120)
        _,_,meta,_=await route(client,{'traffic_strategy':'vector','optimization_tolerance':0},Run.start(),m,self.execute,args,initial,bb,{0},cache_only=True)
        self.assertFalse(meta['traffic_path_model_complete']);self.assertFalse(meta['traffic_model_complete']);self.assertEqual(client.calls,[])
        _,_,meta,_=await route(client,{'traffic_strategy':'vector','optimization_tolerance':0},Run.start(),m,self.execute,args,initial,bb,{0})
        self.assertEqual(client.calls,[('vector',other)]);self.assertTrue(meta['traffic_model_complete'])

    def test_raster_still_models_missing_vector_tile_not_vector_absence(self):
        t=xyz(BASE);z,x,y=t;other=(z,x+1,y)
        a,b=[pixel_to_latlon(*t,*p) for p in ((3900,2000),(4300,2000))]
        m=Matcher(profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))['car'])
        fs=(Feature((a,interpolate(a,b,.2)),'residential',.5,18.,False,True),)
        obs,pieces,_,_=m.observations({t:Tile(fs,100.)},{k:Tile(GREEN,100.) for k in (t,other)},green_only=True)
        o=obs[0,True];self.assertEqual(o.state,'raster_green');self.assertTrue(o.raster_fill);self.assertTrue(known_arc(o))
        self.assertGreater(o.hi,o.lo);self.assertAlmostEqual(o.estimate,1.2*m.base_times[0,True],places=4)
        self.assertAlmostEqual(pieces[0,True][0][2],2*m.base_times[0,True],places=6)

    async def test_confirmed_partial_closure_remains_closed_with_fallback(self):
        args,t=straight(1000);a,b=args['points'];m=Matcher(args['profiles']['car'])
        fs=(Feature((interpolate(a,b,.4),interpolate(a,b,.6)),'residential',0.,0.,True,True),)
        tiles={k:Tile(fs,100.) for k in m.edge_tiles(0)}
        obs,pieces,_,_=m.observations(tiles,{})
        o=obs[0,True];self.assertEqual(o.state,'vector_fallback');self.assertTrue(known_arc(o));self.assertEqual(o.hi,math.inf)
        self.assertAlmostEqual(sum(h-l for l,h in o.fallback),.8,places=5)
        costs,pieces=m.cost_overlay(obs,pieces)
        r,_=solve_profiles(**args,car_times=costs,car_pieces=pieces,traffic_sources={0});self.assertIsNone(r)
        short={**args,'points':[interpolate(a,b,.1),interpolate(a,b,.3)]}
        initial,bb=solve_profiles(**short);client=FakeClient({('vector',k):fs for k in tiles})
        r,_,meta,_=await route(client,{'traffic_strategy':'vector','optimization_tolerance':0},Run.start(),m,self.execute,short,initial,bb,{0})
        self.assertIsNotNone(r);self.assertAlmostEqual(r['travel_seconds'],20.,places=4)
        self.assertTrue(meta['traffic_path_model_complete']);self.assertTrue(meta['traffic_model_complete'])
        self.assertFalse(meta['traffic_verified'])

    async def test_empty_vector_is_valid_osm_fallback(self):
        args,t=straight();m=Matcher(args['profiles']['car']);r,bb=solve_profiles(**args);client=FakeClient({})
        result,_,meta,_=await route(client,{'traffic_strategy':'hybrid'},Run.start(),m,self.execute,args,r,bb,{0})
        self.assertEqual(client.calls,[('vector',t)]);self.assertTrue(meta['traffic_model_complete']);self.assertEqual(meta['traffic_path_states'],{'unmonitored':2})
        self.assertAlmostEqual(result['travel_seconds'],r['travel_seconds']);self.assertFalse(meta['traffic_verified'])
