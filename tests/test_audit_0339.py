"""Focused final-patch regressions; no network or credentials."""
import math
import time
import unittest
from unittest.mock import patch

from test_traffic import FakeClient, CAP, Tile, Run, route, Matcher, solve_profiles, profiles, raw, east, BASE, xyz
from tile_test.traffic.matching import Observation
from tile_test.traffic.optimization import bounds_and_incumbent


class StaticShortcutTests(unittest.TestCase):
    def test_verified_upper_within_static_tolerance_skips_lower_solver(self):
        a,b=BASE,east(BASE,1000)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        profile=pp['car']
        args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],
                  max_snap=5,optimize_car_snaps=True)
        initial,initial_bounds=solve_profiles(**args)
        # A finite ambiguous interval requires an independent upper witness,
        # while the nominal travel time is still the exact static minimum.
        obs={(arc.edge,arc.forward):Observation(arc.base_time_s,arc.base_time_s,
              arc.base_time_s+2.,'ambiguous') for arc in profile.arcs}
        for tolerance,expected_lower_calls in ((10.,0),(0.,1)):
            with self.subTest(tolerance=tolerance),patch(
                    'tile_test.traffic.optimization.solve_profiles',wraps=solve_profiles) as solve:
                upper,low,bb,relaxed=bounds_and_incumbent(
                    args,profile,obs,{}, {},{0},initial,initial_bounds,
                    (initial,initial_bounds,tolerance))
                self.assertIsNotNone(upper)
                self.assertIsNotNone(low)
                self.assertFalse(relaxed)
                self.assertAlmostEqual(upper['travel_seconds']-initial['travel_seconds'],2.,places=5)
                self.assertEqual(sum(bool(c.kwargs.get('optimistic_boundary')) for c in solve.call_args_list),
                                 expected_lower_calls)
                if tolerance:
                    self.assertIs(low,initial)
                    self.assertIs(bb,initial_bounds)


class NominalFallbackTests(unittest.IsolatedAsyncioTestCase):
    async def test_optimized_closure_does_not_enable_walking_multisnaps(self):
        a,b=BASE,east(BASE,1000)
        pp=profiles(raw([a,east(a,300),east(a,700),b],[((1,2,3,4),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[a,east(a,500),b],modes=['car','walking','stationary'],
                  speeds=[CAP,1.,0.],max_snap=5,optimize_car_snaps=True)
        initial,bb=solve_profiles(**args)
        matcher=Matcher(pp['car'])
        client=FakeClient({})
        client.cache['vector',xyz(a)]=Tile((),time.monotonic()+120.)
        obs={(arc.edge,arc.forward):(
             Observation(arc.base_time_s,math.inf,math.inf,'vector',closed=((0.,1.),))
             if arc.edge==1 else Observation(arc.base_time_s,arc.base_time_s,arc.base_time_s,'unmonitored'))
             for arc in pp['car'].arcs}
        async def execute(fn,*values): return fn(*values)
        with patch.object(matcher,'observations',return_value=(obs,{}, {},0)),patch(
                'tile_test.traffic.lazy.solve_profiles',wraps=solve_profiles) as solve:
            result,_,meta,_=await route(client,{'traffic_strategy':'vector'},Run.start(),matcher,
                execute,args,initial,bb,{0},full_snap_coverage=True,cache_only=True)
        self.assertIsNone(result)
        self.assertEqual(meta['traffic_reason'],'traffic_no_route')
        self.assertEqual(solve.call_count,1)
        self.assertFalse(solve.call_args.kwargs.get('alternative',False))


class RasterAmbiguityTests(unittest.TestCase):
    def test_oversized_parallel_road_is_considered(self):
        a,b=BASE,east(BASE,100.)
        c,d=(a[0]+.0001,a[1]),(b[0]+.0001,b[1])
        profile=profiles(raw([a,b,c,d],[((1,2),{}),((3,4),{})]))['car']
        matcher=Matcher(profile)
        p=east(a,50.)
        self.assertFalse(matcher.raster_clear(0,p))
        # Simulate the oversized-edge index representation without requiring
        # an unrealistic multi-degree OSM segment in the test fixture.
        for cell,edges in matcher.edge_grid.items():
            matcher.edge_grid[cell]=[j for j in edges if j!=1]
        matcher.long_edges.add(1)
        self.assertFalse(matcher.raster_clear(0,p))
