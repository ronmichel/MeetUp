"""Presentation contracts: mode changes, traffic gating and reason-specific states."""
import asyncio
import tempfile
import types
import unittest
from datetime import datetime, timezone
from unittest.mock import AsyncMock

import test_tiles as fixtures
from test_mode_switches import init_modes
import test_static_departure_plan as departure_tests
from test_static_departure_plan import route
import test_variable_people as people_tests
from test_proximity import BASE, east
from tile_test.const import STATUSES

NOW = datetime(2026,11,27,tzinfo=timezone.utc)


def example(**kw):
    return {**route([120,90],[160,5]), 'status':'provisional', 'calculation_mode':'network',
            'travel_modes':['car','walking'], 'traffic_enabled':[True,False],
            'latitude':BASE[0], 'longitude':BASE[1], 'traffic_status':'partial',
            'traffic_path_states':{'vector':3}, **kw}


class PresentationTests(unittest.IsolatedAsyncioTestCase):
    async def test_immediate_unknown_all_entities_and_stationary_delay(self):
        mod=fixtures.get_coordinator()
        view,entities,sensor=await departure_tests.EntityStabilityTests().entities(2)
        with tempfile.TemporaryDirectory() as td:
            c=init_modes(people_tests.CoordinatorTests().make(td,[BASE,east(200)],[5,5],fixtures.CoordinatorTests.road([BASE,east(200)],[(1,2)])),2)
            c._mode_started=True
            c._queue_mode_refresh=lambda:None
            c.data=mod.publication_data(mod.add_schedule(example(traffic_enabled=[False,False],travel_modes=['walking','walking'],speeds_kmh=[5,5]),NOW))
            CoordinateTracker=type(entities[-1])
            from test_zone_sources import state
            c.hass.states={t:state(p) for t,p in zip(c.trackers,[BASE,east(200)])}
            for e in entities: e.coordinator=c
            notifications=[]
            c.async_update_listeners=lambda:notifications.append(dict(c.data))
            c.set_mode(0,'car',True)
            self.assertEqual(len(notifications),1)
            self.assertTrue(c.data['mode_change_pending'])
            self.assertNotIn('individual_seconds',c.data)
            for e in entities:
                if getattr(e,'i',-1)>=2:
                    self.assertFalse(e.available)
                    continue
                if isinstance(e,CoordinateTracker):
                    self.assertTrue(e.available)
                    self.assertEqual((e.latitude,e.longitude),[BASE,east(200)][e.i])
                    continue
                self.assertTrue(e.available)
                if hasattr(e,'native_value'): self.assertIsNone(e.native_value)
                else:
                    self.assertIsNone(e.state);self.assertIsNone(e.latitude);self.assertIsNone(e.longitude)
                    self.assertNotIn('google_maps_url',e.extra_state_attributes)
            c.set_mode(0,'car',True)
            self.assertEqual(len(notifications),1)
            c.set_traffic(0,True)
            self.assertEqual(len(notifications),2)
            self.assertEqual(c.data['traffic_enabled'],[True,False])
            c.set_mode(0,'stationary',True)
            delay=[e for e in entities if isinstance(e,sensor.DepartureDelay) and e.i<2]
            self.assertEqual([e.available for e in delay],[False,True])
            self.assertEqual([e.native_value for e in delay],[None,None])
            self.assertEqual(c.data['traffic_enabled'],[False,False])

    async def test_old_aba_generation_cannot_publish(self):
        mod=fixtures.get_coordinator()
        with tempfile.TemporaryDirectory() as td:
            c=init_modes(people_tests.CoordinatorTests().make(td,[BASE,east(200)],[5,5],fixtures.CoordinatorTests.road([BASE,east(200)],[(1,2)])),2)
            c.run_number=0;c.entry_tag="test";c._mode_started=True;c._queue_mode_refresh=lambda:None
            c.data={'status':'optimal_model','travel_seconds':42}
            start=asyncio.Event();release=asyncio.Event()
            async def old():
                start.set();await release.wait()
                return example(traffic_enabled=[False,False],travel_modes=['walking','walking'])
            c._calculate_checked=old
            task=asyncio.create_task(c._async_update_data());await asyncio.wait_for(start.wait(),2)
            c.set_mode(0,'car',True);c.set_mode(0,'car',False)
            release.set();out=await task
            self.assertTrue(out['mode_change_pending']);self.assertNotIn('travel_seconds',out)
            self.assertEqual(out['travel_modes'],['walking','walking'])
            c._calculate_checked=AsyncMock(return_value=example(traffic_enabled=[False,False],travel_modes=['walking','walking'],speeds_kmh=[5,5]))
            fresh=await c._async_update_data()
            self.assertNotIn('mode_change_pending',fresh);self.assertTrue(fresh['route_available'])

    async def test_traffic_no_key_pending_and_budget_keep_estimated_result(self):
        mod=fixtures.get_coordinator()
        c,entities,sensor=await departure_tests.EntityStabilityTests().entities(2)
        CoordinateTracker=type(entities[-1])
        for state,reason,expected in [('unavailable','no_api_key','traffic_api_key_missing'),('pending','osm_first','waiting_for_osm_tiles'),('unavailable','budget_exhausted','waiting_for_traffic_budget'),('paused_or_cache_only','cache_only','waiting_for_traffic_cache'),('partial','unobserved_or_ambiguous_path','traffic_matching_incomplete')]:
            with self.subTest(reason=reason):
                raw=mod.add_schedule(example(traffic_status=state,traffic_reason=reason,traffic_path_states={'unknown':4,'unmonitored':1}),NOW)
                c.data=mod.publication_data(raw)
                self.assertTrue(c.data['traffic_data_incomplete']);self.assertTrue(c.data['route_available'])
                self.assertEqual(c.data['traffic_action_status'],expected)
                self.assertEqual(c.data['travel_seconds'],raw['travel_seconds'])
                self.assertIn('latitude',c.data);self.assertIn('meeting_timestamp',c.data)
                self.assertFalse(c.data['within_tolerance'])
                for e in entities:
                    if getattr(e,'i',-1)>=2:
                        self.assertFalse(e.available)
                        continue
                    if isinstance(e,CoordinateTracker):
                        self.assertFalse(e.available)  # no source state in this fixture
                        self.assertIsNone(e.latitude)
                        continue
                    if isinstance(e,sensor.MeetingStatus):
                        self.assertTrue(e.available)
                        self.assertEqual(e.native_value,'traffic_data_incomplete' if reason=='unobserved_or_ambiguous_path' else expected)
                    elif isinstance(e,(sensor.MeetingTime,sensor.IndividualTime)):
                        self.assertTrue(e.available)
                        self.assertIsNotNone(e.native_value)

    def test_evaluated_partial_unmonitored_and_local_results_remain_visible(self):
        mod=fixtures.get_coordinator()
        for fields in ({'traffic_status':'partial','traffic_path_states':{'partial_vector':1,'unknown':3}},
                       {'traffic_status':'partial','traffic_path_states':{'raster_estimate':2}},
                       {'traffic_status':'vector_model','traffic_path_states':{'unmonitored':4}},
                       {'traffic_status':'partial','traffic_path_model_complete':True,'traffic_reason':'optimality_unproven','traffic_path_states':{'unmonitored':4}},
                       {'traffic_status':'unavailable','traffic_reason':'no_api_key','calculation_mode':'co_located','status':'co_located'},
                       {'traffic_status':'disabled','traffic_enabled':[False,False]}):
            with self.subTest(fields=fields):
                out=mod.publication_data(example(**fields))
                self.assertTrue(out['route_available']);self.assertNotIn('traffic_result_hidden',out)

    def test_specific_statuses_and_original_model_classification(self):
        mod=fixtures.get_coordinator()
        cases=[
            ({'reason':'Overpass cooldown active','overpass_block_reason':'cooldown','search_pending':True},'waiting_for_overpass'),
            ({'reason':'Daily Overpass request budget reached','overpass_block_reason':'request_budget','search_pending':True},'waiting_for_request_budget'),
            ({'reason':'Daily Overpass download budget reached','overpass_block_reason':'download_budget','search_pending':True},'waiting_for_download_budget'),
            ({'reason':'Waiting for next permitted tile download','search_pending':True},'waiting_for_osm_tiles'),
            ({'reason':'Search area limit or unsupported geographic boundary reached','search_exhausted':True},'search_area_exhausted'),
            ({'reason':'OSM tile versions conflict or references missing','tile_conflicts':1},'osm_data_conflict'),
            ({'reason':'Map cache expired','map_cache_expired':True},'osm_cache_expired'),
            ({'reason':'GPS changed during refresh; map download deferred to next refresh'},'gps_changed_recalculating'),
            ({'reason':'Local search step limit reached; continuing next refresh'},'osm_search_step_limit'),
            ({'reason':'Search region needs expansion','search_pending':True},'osm_search_incomplete'),
            ({'traffic_enabled':[True,False],'traffic_reason':'snapshot_expired'},'waiting_for_traffic_refresh'),
            ({'traffic_enabled':[True,False],'traffic_reason':'http_429'},'waiting_for_traffic_retry'),
            ({'traffic_enabled':[True,False],'traffic_reason':'auth_disabled'},'traffic_auth_failed'),
            ({'traffic_enabled':[True,False],'traffic_reason':'unobserved_or_ambiguous_path'},'traffic_matching_incomplete'),
            ({'traffic_enabled':[True,False],'traffic_joint_model_within_tolerance':True},'estimate'),
            ({'traffic_enabled':[True,False]},'estimate'),
            ({},'estimate'),
        ]
        for fields,expected in cases:
            with self.subTest(expected=expected):
                raw=example(**{'traffic_enabled':[False,False],**fields})
                out=mod.publication_data(raw)
                self.assertEqual(out['status'],expected);self.assertIn(expected,STATUSES)
                model='estimate' if out['route_available'] else 'provisional'
                self.assertEqual(out['model_status'],model);self.assertEqual(raw['status'],'provisional')
                self.assertEqual(out.get('reason'),raw.get('reason'))

    async def test_real_solver_switch_traffic_off_on_missing_key_and_recovery(self):
        from test_traffic import FakeClient, Feature, raw, xyz
        a,b=BASE,east(200)
        with tempfile.TemporaryDirectory() as td:
            c=init_modes(people_tests.CoordinatorTests().make(td,[a,b],[5,5],raw([a,b],[((1,2),{'maxspeed':'36'})])),2)
            c.run_number=0;c.entry_tag='test';c._mode_started=True;c._queue_mode_refresh=lambda:None
            c.traffic_client=None;c.data={}
            c.set_mode(0,'car',True);c.set_mode(1,'stationary',True)
            c.data=await c._async_update_data()
            self.assertTrue(c.data['route_available']);static=c.data['travel_seconds']
            c.set_traffic(0,True);self.assertTrue(c.data['mode_change_pending'])
            c.data=await c._async_update_data()
            self.assertEqual(c.data['status'],'traffic_api_key_missing')
            self.assertEqual(c.data['traffic_action_status'],'traffic_api_key_missing')
            self.assertTrue(c.data['route_available'])
            self.assertAlmostEqual(c.data['travel_seconds'],static,places=6)
            self.assertAlmostEqual(c.last_result['travel_seconds'],static,places=6)
            client=FakeClient({('vector',xyz(a)):(Feature((a,b),'residential',.25,9.,False,True),)})
            c.traffic_client=client
            # The user's actual off/on commands force a fresh solve regardless of GPS movement.
            c.set_traffic(0,False);c.set_traffic(0,True)
            c.data=await c._async_update_data()
            self.assertTrue(c.data['route_available']);self.assertGreater(c.data['travel_seconds'],static*3.9)
            self.assertNotIn('traffic_result_hidden',c.data);self.assertNotIn('mode_change_pending',c.data)
            self.assertIn(c.data['status'],('optimal_model','within_tolerance'))
            self.assertTrue(c.data['within_tolerance']);self.assertFalse(c.data['estimate'])
            self.assertTrue(c.data['traffic_live_estimate']);self.assertFalse(c.data['traffic_verified'])
            c.set_traffic(0,False);self.assertNotIn('travel_seconds',c.data)
            c.data=await c._async_update_data()
            self.assertAlmostEqual(c.data['travel_seconds'],static,places=6)
            self.assertEqual(c.data['traffic_status'],'disabled')
