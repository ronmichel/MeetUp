"""Regression tests for map-independent proximity and two-source routing."""
import itertools
import math
import tempfile
import time
import unittest
from unittest.mock import AsyncMock

import test_tiles as fixtures
from tile_test.proximity import group_positions, local_result
from tile_test.routing import distance, solve, from_osm
from tile_test.uncertainty import offset_point, scenarios

# Independent synthetic points for proximity and network tests.
BASE = (48., 11.)


def east(m):
    return offset_point(BASE, m, 90)


class GroupTests(unittest.TestCase):
    def test_synthetic_close_triangle(self):
        points = [BASE, offset_point(BASE, 6.5, 350), offset_point(BASE, 8.0, 30)]
        a = [9, 28, 14]
        g = group_positions(points, a)
        self.assertEqual(g.mode, 'co_located')
        r = local_result(points, a, g, (5.,)*3)
        self.assertGreater(r['minutes'], 0)
        self.assertEqual(r['osm_data_status'], 'not_required')
        self.assertEqual(r['meeting_accuracy_m'], math.ceil(max(a) + max(distance(p,g.points[0]) for p in points)))
        self.assertEqual(r['uncertainty_scenarios'], 0)
        self.assertIsNone(r['lower_bound_minutes'])
        self.assertEqual(r['bound_scope'], 'local_geometric_estimate')
        self.assertLess(r['time_uncertainty_seconds'], 30)

    def test_pair_accuracy_and_mapping(self):
        points = [east(200), BASE, east(8)]
        g = group_positions(points, [100, 10, 25])
        self.assertEqual(g.members, ((1, 2), (0,)))
        self.assertAlmostEqual(g.accuracy[0], 29, places=5)
        self.assertEqual(g.accuracy[1], 100)
        self.assertAlmostEqual(distance(BASE, g.points[0]), 4, places=5)
        self.assertEqual(g.expand([1, 2]), [2, 1, 1])

    def test_chain_not_triple(self):
        self.assertEqual(group_positions([BASE, east(7), east(14)], [10]*3).mode, 'grouped_network')

    def test_accuracy_strict_and_unknown(self):
        points = [BASE, east(2), east(5)]
        self.assertEqual(group_positions(points, [35, 10, 10]).members, ((1, 2), (0,)))
        self.assertEqual(group_positions(points, [None, 35, 10]).mode, 'network')
        self.assertEqual(group_positions(points, [0, 35, 10]).mode, 'network')
        self.assertEqual(group_positions(points, [34.99]*3).mode, 'co_located')

    def test_pair_permutation(self):
        p = [BASE, east(5), east(12)]
        a = [7, 10, 12]
        original = group_positions(p, a)
        for order in itertools.permutations(range(3)):
            g = group_positions([p[i] for i in order], [a[i] for i in order])
            self.assertEqual({order[i] for i in g.members[0]}, set(original.members[0]))
            self.assertAlmostEqual(distance(g.points[0],original.points[0]), 0, places=5)

    def test_two_sources_exact_and_uncertainty_count(self):
        p = [BASE, east(200)]
        raw = fixtures.CoordinatorTests.road(p, [(1, 2)])
        r = solve(from_osm(raw), p, speeds=(1.,)*len(p))
        self.assertAlmostEqual(r['distance_m'], 100, places=5)
        self.assertEqual(len(r['individual_m']), 2)
        self.assertEqual(len(list(scenarios(p, [10, 10]))), 32)
        self.assertEqual(len(list(scenarios([*p,east(50)], [10]*3))), 56)


class CoordinatorProximityTests(unittest.IsolatedAsyncioTestCase):
    def coordinator(self, td, points, a, raw=None):
        fixture = fixtures.CoordinatorTests()
        c, _ = fixture.make(td, raw)
        c.settings.update(interval=20,movement=5)
        c.trackers=['a','b','c']; c.last_points=None; c.last_accuracy=None; c.last_compute=0.
        c.gps_accuracy=a; c.positions=lambda: points
        c.load_cache=AsyncMock()
        c.uncertainty_key=c.uncertainty_result=None
        return c

    async def test_co_located_before_any_map_io(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.coordinator(td,[BASE,east(5),east(9)],[10,30,12])
            c.load_cache=AsyncMock(side_effect=AssertionError('map not needed'))
            c.search_tiles=AsyncMock(side_effect=AssertionError('routing not needed'))
            c.uncertainty=AsyncMock(side_effect=AssertionError('scenarios not needed'))
            r=await c._calculate()
            self.assertEqual(r['status'],'co_located');self.assertEqual(len(r['individual_minutes']),3)
            self.assertEqual(r['input_gps_accuracy_m'],[10,30,12]);self.assertEqual(c.calls,[])
            c.load_cache.assert_not_awaited();c.search_tiles.assert_not_awaited();c.uncertainty.assert_not_awaited()

    async def test_two_source_network_and_sensor_mapping(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[BASE,east(8),east(200)]
            # Extend the straight road in both directions for GPS scenarios.
            road=[offset_point(BASE,150,270),east(350)]
            raw=fixtures.CoordinatorTests.road(road,[(1,2)])
            c=self.coordinator(td,pts,[10,20,10],raw)
            r=await c._calculate()
            self.assertEqual(r['calculation_mode'],'grouped_network')
            self.assertEqual(r['status'],'optimal_model')
            self.assertEqual(r['routing_groups'],[[1,2],[3]])
            self.assertAlmostEqual(r['distance_m'],98,places=5)
            self.assertEqual(len(r['individual_minutes']),3)
            self.assertEqual(r['individual_minutes'][0],r['individual_minutes'][1])
            self.assertEqual(len(r['snap_m']),3)
            self.assertEqual(r['input_gps_accuracy_m'],[10,20,10])
            self.assertAlmostEqual(r['effective_gps_accuracy_m'][0],24,places=5)
            self.assertEqual(r['uncertainty_scenarios_planned'],32)
            self.assertEqual(r['uncertainty_scenarios'],32)
            self.assertTrue(r['bound_scope'].endswith('_grouped'))
            old=c.graph
            second=await c._calculate()
            self.assertEqual(second['routing_groups'],r['routing_groups']);self.assertIs(c.graph,old)

    async def test_small_movement_crosses_group_boundary(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[BASE,east(4),east(9)]
            raw=fixtures.CoordinatorTests.road([offset_point(BASE,150,270),east(350)],[(1,2)])
            c=self.coordinator(td,pts,[10]*3,raw)
            self.assertEqual((await c._calculate())['status'],'co_located')
            pts[2]=east(15.1)
            r=await c._calculate()
            self.assertEqual(r['calculation_mode'],'grouped_network')
            self.assertEqual(len(c.calls),1)
            pts[2]=east(9)
            self.assertEqual((await c._calculate())['status'],'co_located')
            self.assertEqual(len(c.calls),1)

    async def test_stale_map_is_not_provisional_but_conflict_is(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[BASE,east(80),east(200)]
            raw=fixtures.CoordinatorTests.road(pts,[(1,2),(2,3)])
            c=self.coordinator(td,pts,[5]*3,raw)
            orig=c.download_tile
            async def old(b):
                r=await orig(b)
                r['raw']['osm3s']['timestamp_osm_base']='2020-01-01T00:00:00Z'
                return r
            c.download_tile=old
            r=await c._calculate()
            self.assertEqual(r['status'],'optimal_model');self.assertEqual(r['osm_data_status'],'stale')
            self.assertTrue(r['boundary_checked'])
            self.assertEqual((await c._calculate())['status'],'optimal_model')
            c.cache['tile_conflicts']=1
            self.assertEqual((await c._calculate())['status'],'provisional')
