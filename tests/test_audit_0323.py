"""Regressions for the v0.3.22 audit. No live locations or credentials."""
import unittest
import tempfile
from types import SimpleNamespace
from unittest.mock import patch,AsyncMock

import test_tiles as fixtures
from test_car_profile import BASE,east,raw,CAR_CAP_KMH
from tile_test.uncertainty import mixed_preflight,estimate_mixed
from tile_test.driving import driving_profile
from test_second_audit import load_ui

class MixedSensitivity(unittest.TestCase):
    def test_zero_accuracy_anchor_reuses_identical_scenarios(self):
        pts=[BASE,east(BASE,300)]
        pp={'car':driving_profile(raw(pts,[((1,2),{})]))}
        modes=['car','stationary'];speeds=[CAR_CAP_KMH/3.6,0.]
        selected={'latitude':pts[1][0],'longitude':pts[1][1],'travel_seconds':30.,
                  'optimal_latitude':pts[1][0],'optimal_longitude':pts[1][1],'optimal_travel_seconds':30.}
        coverage=SimpleNamespace(contains=lambda p:True,clearance=lambda p:1000.)
        with patch('tile_test.driving.solve_profiles',return_value=({'travel_seconds':30.},None)) as solve:
            result=estimate_mixed(pp,coverage,pts,[5.,0.],selected,modes,speeds,100)
        self.assertEqual(result['uncertainty_status'],'estimated')
        self.assertEqual(result['uncertainty_scenarios'],32)
        self.assertEqual(solve.call_count,9)
        self.assertEqual(result['meeting_accuracy_m'],0)
        # Only one ring point violates clearance: it occurs three times.
        from tile_test.uncertainty import offset_point
        invalid=offset_point(pts[0],5.,0)
        coverage=SimpleNamespace(contains=lambda p:p!=invalid,clearance=lambda p:1000.)
        result=estimate_mixed(pp,coverage,pts,[5.,0.],selected,modes,speeds,100)
        self.assertEqual(result['uncertainty_status'],'incomplete_scenarios')
        self.assertEqual(result['uncertainty_failed_scenarios'],3)

    def test_preflight_statuses(self):
        pts=[BASE,east(BASE,300)];modes=['car','stationary'];speeds=[CAR_CAP_KMH/3.6,0.]
        small={'car':SimpleNamespace(graph=SimpleNamespace(edges=[None]))}
        large={'car':SimpleNamespace(graph=SimpleNamespace(edges=range(10000)))}
        for profiles,accuracy,selected,status in [
            (small,[None,0.],{},'missing_gps_accuracy'),
            (small,[100000.,0.],{},'gps_accuracy_too_large'),
            (large,[5.,0.],{},'graph_too_large'),
            (small,[5.,0.],{'snap_strategy':'alternative_local'},'alternative_snap'),
            (small,[5.,0.],{},'unknown')]:
            self.assertEqual(mixed_preflight(profiles,pts,accuracy,selected,modes,speeds)['uncertainty_status'],status)

class RetryGuards(unittest.IsolatedAsyncioTestCase):
    async def test_superseded_mode_never_starts_gps_retry(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c._mode_generation_snapshot=0;c._mode_generation=1
            async def calculate():
                c._refresh_input=((BASE,east(BASE,300)),(5.,5.))
                return {'status':'initializing'}
            c._calculate=AsyncMock(side_effect=calculate)
            c.positions=lambda: self.fail('GPS recheck of obsolete mode')
            self.assertEqual(await c._calculate_checked(),{'status':'initializing'})
            c._calculate.assert_awaited_once()

    async def test_held_point_not_memoized(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.graph=object()
            c._mode_result_memo={}
            c.remember_static_mode_result(('test',),{'within_tolerance':True,'held_previous_point':True})
            self.assertFalse(c._mode_result_memo)

class FallbackSettings(unittest.TestCase):
    def test_missing_preserves_default_or_existing_and_off_is_explicit(self):
        flow,_,_=load_ui()
        self.assertEqual(flow.flatten({'expert':{}})['overpass_fallbacks'],'auto')
        self.assertEqual(flow.flatten({'expert':{}},previous={'overpass_fallbacks':''})['overpass_fallbacks'],'')
        self.assertEqual(flow.flatten({'expert':{}},previous={'overpass_fallbacks':'https://example.invalid/api'})['overpass_fallbacks'],'https://example.invalid/api')
        self.assertEqual(flow.flatten({'expert':{'overpass_fallbacks':'off'}},previous={'overpass_fallbacks':'auto'})['overpass_fallbacks'],'')
        self.assertEqual(flow.flatten({'expert':{'overpass_fallbacks':''}})['overpass_fallbacks'],'')
        self.assertEqual(flow.validate_sources({'tracker_1':'zone.a','tracker_2':'zone.b'},2),{})
