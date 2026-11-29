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
        self.assertEqual(flow.validate_sources({'tracker_1':'zone.a','tracker_2':'zone.b'},2),{'base':'all_zone_sources'})

    def test_expert_omissions_and_explicit_clears(self):
        flow,_,_=load_ui()
        prior={'pbf_path':'maps/test.pbf','pbf_index_dir':'maps/index','traffic_api_key':'example-key','overpass_fallbacks':'https://example.invalid/api'}
        for payload in ({'interval':30},{'interval':30,'expert':{}},{'expert':{'daily_requests':12}}):
            values=flow.flatten(payload,previous=prior)
            self.assertEqual({key:values[key] for key in prior},prior)
        for clear in ('','!clear'):
            for key in ('pbf_path','pbf_index_dir','traffic_api_key'):
                values=flow.flatten({'expert':{key:clear}},previous=prior)
                self.assertEqual({k:values[k] for k in prior},{**prior,key:''})
        for value,expected in ((' OFF ',''),('Off',''),('AUTO','auto'),('', '')):
            values=flow.flatten({'expert':{'overpass_fallbacks':value}},previous=prior)
            self.assertEqual(values['overpass_fallbacks'],expected)


class CoordinatorIntegration(unittest.IsolatedAsyncioTestCase):
    async def test_blocked_index_wait_reuses_then_rechecks_after_build(self):
        from test_tenth_audit import MovementRegressionTests
        with tempfile.TemporaryDirectory() as td:
            c,_=MovementRegressionTests().make(td)
            await c._refresh_locked()
            c.last_result.update(status='provisional',within_tolerance=False,
                                 reason='Waiting for local PBF index; continuing next refresh',
                                 search_pending=True,search_exhausted=False)
            c.pbf_index_pending=lambda:True
            c.http_blocked=lambda now:True
            c.check_pbf_version=AsyncMock(return_value=False)
            original=c.search_tiles
            c.search_tiles=AsyncMock(wraps=original)
            for _ in range(5):
                result=await c._refresh_locked()
                self.assertIn('Waiting for local PBF index',result['reason'])
            c.search_tiles.assert_not_awaited()
            # Failed/finished build without a readiness transition must also
            # leave the old waiting state rather than preserving it forever.
            c.pbf_index_pending=lambda:False
            await c._refresh_locked()
            c.search_tiles.assert_awaited_once()

    async def test_old_exhaustion_rechecked_when_index_pending(self):
        from test_tenth_audit import MovementRegressionTests
        with tempfile.TemporaryDirectory() as td:
            c,_=MovementRegressionTests().make(td)
            await c._refresh_locked()
            c.last_result.update(status='search_area_exhausted',within_tolerance=False,
                                 reason='Search area limit reached',search_pending=False,search_exhausted=True)
            c.pbf_index_pending=lambda:True
            c.http_blocked=lambda now:True
            c.check_pbf_version=AsyncMock(return_value=False)
            c.search_tiles=AsyncMock(wraps=c.search_tiles)
            await c._refresh_locked()
            c.search_tiles.assert_awaited_once()

    async def test_mixed_retry_uses_real_preflight_not_deferred_for_large_map(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.settings.update(person_count=2)
            c.trackers=['person.example','zone.example']
            c.car_modes=[True,False];c.stationary_modes=[False,True];c.traffic_modes=[False,False]
            pts=[BASE,east(BASE,300)]
            c.graph=object()
            c._profiles_cache=(c.graph,{'car':SimpleNamespace(graph=SimpleNamespace(edges=range(10000)))},None)
            c.uncertainty_key=c.uncertainty_result=None
            c._recheck_cache_only=True
            selected={'latitude':pts[1][0],'longitude':pts[1][1],'travel_seconds':30.,
                      'optimal_latitude':pts[1][0],'optimal_longitude':pts[1][1],'optimal_travel_seconds':30.}
            c._routing_context=None
            c.routing_speeds=lambda points:(CAR_CAP_KMH/3.6,0.)
            c.active_modes=lambda:('car','stationary')
            with patch.dict(type(c).uncertainty.__globals__,{'estimate_mixed':lambda *a:self.fail('unexpected scenario solver')}):
                for accuracy,status in [([5.,0.],'graph_too_large'),([None,0.],'missing_gps_accuracy'),([100000.,0.],'gps_accuracy_too_large')]:
                    result=await c.uncertainty(pts,selected,accuracy)
                    self.assertEqual(result['uncertainty_status'],status)
                c._profiles_cache[1]['car'].graph.edges=[]
                c.uncertainty_key=None
                result=await c.uncertainty(pts,selected,[5.,0.])
                self.assertEqual(result['uncertainty_status'],'deferred_gps_change')
                self.assertEqual(result['meeting_accuracy_m'],0)
                self.assertIsNone(c.uncertainty_key)
