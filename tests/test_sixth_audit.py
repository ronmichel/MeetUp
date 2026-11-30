"""Sixth audit: source diagnostics, ranking, storage and display regressions."""
from osm_fixtures import coverage_for_bbox
import math
import os
import tempfile
import time
import unittest
from datetime import datetime, timezone
from itertools import permutations
from unittest.mock import patch

import test_tiles as fixtures
from test_proximity import BASE, east
import test_proximity as proximity_fixtures
from test_second_audit import CountingStore, load_ui
from test_travel_time import graph
from tile_test import routing, uncertainty
from tile_test.bounds import select_time_result
from tile_test.search import Candidate, TileCoverage, point_tile, prioritized, relevant_candidates
from tile_test.tiles import tile_bbox


class PhysicalSourcesTests(unittest.IsolatedAsyncioTestCase):
    async def test_grouped_unreachable_indices_all_permutations(self):
        original = [BASE, east(400), east(405)]
        raw = fixtures.CoordinatorTests.road(
            [BASE, east(50), east(400), east(500)], [(1, 2), (3, 4)])
        for order in permutations(range(3)):
            with self.subTest(order=order), tempfile.TemporaryDirectory() as td:
                pts = [original[i] for i in order]
                c = proximity_fixtures.CoordinatorProximityTests().coordinator(td, pts, [10]*3, raw)
                c.settings.update(max_area=4)
                c.stationary_modes=[i == 0 for i in order]
                result = await c._calculate()
                self.assertEqual(result['calculation_mode'], 'grouped_network')
                self.assertEqual(result['status'], 'no_common_path')
                expected = [j+1 for j, i in enumerate(order) if i != 0]
                self.assertEqual(result['fixed_unreachable_sources'], expected)
                self.assertEqual(result['stationary_persons'], [order.index(0)+1])
                # Local mode must not inherit the last network's diagnostics.
                pts[:] = [BASE, BASE, BASE]
                local = await c._calculate()
                self.assertEqual(local['status'], 'co_located')
                self.assertFalse(local.get('fixed_unreachable_sources'))

    async def test_corrupt_active_tile_index(self):
        key = point_tile(BASE)
        for value in ([], [123], 123, 'invalid', True,
                      {'endpoint':'endpoint','tile_keys':[[True,1]]},
                      {'endpoint':'endpoint','tile_keys':[[1]]},
                      {'endpoint':'endpoint','tile_keys':[[9999999,0]]}):
            with self.subTest(value=value), tempfile.TemporaryDirectory() as td:
                c, _ = fixtures.CoordinatorTests().make(td)
                c.loaded = False
                c.store.data = value
                await c.load_cache()
                self.assertIsNone(c.graph)
                self.assertEqual(await c.read_tiles([key]), {})
                self.assertEqual(await c.read_tiles([key]), {})


class RankingTests(unittest.TestCase):
    def test_bottleneck_priority_and_relevance_preserved(self):
        speeds = (0., 1., 1.)
        result = {'optimal_travel_seconds': 100., 'individual_seconds': (0., 100., 91.), 'snap_m': (0.,)*3}
        a = Candidate((1,1), 60., (100.,)*3, (math.inf, 60., 500.))
        b = Candidate((1,2), 45., (100.,)*3, (math.inf, 500., 45.))
        both = Candidate((1,3), 20., (100.,)*3, (math.inf, 80., 20.))
        irrelevant = Candidate((1,4), 500., (100.,)*3, (math.inf, 500., 500.))
        ordered = relevant_candidates([b, both, a, irrelevant], result, speeds, 10.)
        self.assertEqual([c.key for c in ordered], [a.key, both.key, b.key])
        # The ranked copies expose the bound of the source that set priority.
        self.assertEqual([c.lower_cost for c in ordered], [60., 80., 45.])
        self.assertEqual(both.lower_cost, 20.)  # raw certificate input unchanged
        result.update(optimal_travel_seconds=91., individual_seconds=(0., 60., 91.))
        self.assertEqual(relevant_candidates([a,b], result, speeds, 10.)[0].key, b.key)

    def test_partial_snap_priority_defers_connected_source_only(self):
        connected = Candidate((1,1), 10., (100., 1., 100.), (math.inf, 10., 9000.))
        bridge = Candidate((1,2), 1500., (100.,)*3, (math.inf, 3000., 1500.))
        anchor_snap = Candidate((1,3), 20., (1.,100.,100.), (math.inf,20.,10000.))
        missing_snap = Candidate((1,4), 50., (100.,100.,1.), (math.inf,50.,11000.))
        progress = {'anchor':0, 'unreachable':(2,), 'snap_m':(0.,)*3}
        ordered = prioritized([connected, bridge, anchor_snap, missing_snap], None, 100, fixed_progress=progress)
        self.assertEqual([c.key for c in ordered], [anchor_snap.key, missing_snap.key, bridge.key, connected.key])
        # Once all sources have routes, ALL snap repairs again take precedence.
        result = {'optimal_travel_seconds':100., 'individual_seconds':(0., 100., 91.), 'snap_m':(0.,)*3}
        self.assertIn(connected.key, [c.key for c in relevant_candidates([connected, bridge], result, (0.,1.,1.), 10.)])

    def test_trim_retains_corridor_instead_of_outside_tiles(self):
        mod = fixtures.get_coordinator()
        r,c = point_tile(BASE)
        keys = {(r,c+i) for i in range(-1,5)}
        seeds = {(r,c), (r,c+3)}
        def center(k):
            s,w,n,e=tile_bbox(k)
            return ((s+n)/2,(w+e)/2)
        corridor = {(r,c+i) for i in range(4)}
        limit = TileCoverage(frozenset(corridor)).area + 16.00001
        kept = mod.trim_active_tiles(keys,seeds,[center(k) for k in seeds],limit)
        self.assertEqual(kept,corridor)
        self.assertLessEqual(TileCoverage(frozenset(kept)).area,limit-16.)


class DefensiveAndPublicationTests(unittest.TestCase):
    def test_retry_after_date_is_timezone_independent(self):
        mod = fixtures.get_coordinator()
        now = datetime(2026,11,25,12,tzinfo=timezone.utc).timestamp()
        original = os.environ.get('TZ')
        try:
            for tz in ('UTC', 'Europe/Berlin', 'America/Los_Angeles'):
                os.environ['TZ'] = tz
                time.tzset()
                for suffix in ('GMT', '-0000', '+0000'):
                    self.assertEqual(mod.retry_after_seconds('Wed, 25 Nov 2026 12:05:00 '+suffix, now),300.)
        finally:
            if original is None:
                os.environ.pop('TZ',None)
            else:
                os.environ['TZ']=original
            time.tzset()
        for invalid in ('bad','NaN','inf','-1','Wed, 25 Nov 2026 11:00:00 GMT'):
            self.assertEqual(mod.retry_after_seconds(invalid,now),0.)
        self.assertEqual(mod.retry_after_seconds('99999999',now),86400.)

    def test_fixed_scenario_validation(self):
        g = graph({0:BASE,1:east(100)},[(0,1)])
        self.assertEqual(list(routing.fixed_scenario_costs(g,[],None)),[])
        case = [BASE,east(50)]
        for speeds in ((1.,2.), (0.,0.), (0.,-1.), (0.,), (0.,math.nan), (0.,True)):
            with self.subTest(speeds=speeds), self.assertRaises(ValueError):
                list(routing.fixed_scenario_costs(g,[case],speeds))
        with self.assertRaises(ValueError):
            list(routing.fixed_scenario_costs(g,[case,[BASE]],(0.,1.)))
        self.assertEqual(len(list(routing.fixed_scenario_costs(g,iter([case]),(0.,1.)))),1)

    def test_fixed_uncertainty_does_not_calculate_unused_displacements(self):
        points = [east(100),east(400),east(800)]
        speeds = (1.,0.,2.)
        g = graph({0:BASE,1:east(1000)},[(0,1)])
        result = select_time_result(routing.solve(g,points,speeds=speeds),points,{'checked':True},0,speeds)
        with patch.object(uncertainty,'distance',side_effect=AssertionError('unused displacement')):
            estimate=uncertainty.estimate(g,coverage_for_bbox((47.8,10.8,48.1,11.6)),points,[5,10,20],result,speeds,100)
        self.assertEqual(estimate['uncertainty_status'],'estimated')
        self.assertEqual(estimate['meeting_accuracy_m'],10)
        self.assertEqual(estimate['uncertainty_scenarios'],56)

    def test_minute_bounds_are_outward_rounded_from_raw_seconds(self):
        mod = fixtures.get_coordinator()
        data={'lower_bound_seconds':60.0059, 'upper_bound_seconds':60.0061,
              'lower_bound_minutes':1.0001, 'upper_bound_minutes':1.0001}
        result=mod.publication_data(data)
        self.assertEqual(result['lower_bound_minutes'],1.)
        self.assertEqual(result['upper_bound_minutes'],1.0002)
        self.assertLessEqual(result['lower_bound_minutes'],data['lower_bound_seconds']/60)
        self.assertGreaterEqual(result['upper_bound_minutes'],data['upper_bound_seconds']/60)
        self.assertEqual(mod.publication_data({'lower_bound_seconds':60.00000000000001})['lower_bound_minutes'],1.)
        self.assertEqual(mod.publication_data({'upper_bound_seconds':60.00000000000001})['upper_bound_minutes'],1.)
        self.assertIsNone(mod.publication_data({'upper_bound_seconds':math.inf})['upper_bound_minutes'])
        self.assertEqual(data['lower_bound_minutes'],1.0001)

    def test_defensive_config_and_recorder(self):
        flow,sensor,_=load_ui()
        valid={'person_count':3,'tracker_1':'person.a','tracker_2':'person.b','tracker_3':'person.c','endpoint':'https://example.org/api'}
        for invalid in ('device_tracker.','person.','person.a.b','person. ', 'person.a-b'):
            self.assertEqual(flow.validate({**valid,'tracker_1':invalid}),{'base':'invalid_tracker'})
        for bad in (None,123,['bad'],'bad',{'max_area':123}):
            self.assertEqual(flow.validate(flow.flatten({**valid,'expert':bad})),{'base':'invalid_person_count'})
        self.assertEqual(flow.flatten({'max_area':123,'name':' ignored '}),
                         {'name':'ignored','max_area':123,'pbf_path':'','pbf_index_dir':'','overpass_fallbacks':'auto','traffic_api_key':''})
        self.assertIn('*',sensor.MeetingEntity._unrecorded_attributes)
