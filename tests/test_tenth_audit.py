"""Bounded publication under movement and non-flickering opt-in schedules."""
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import tempfile
import types
import unittest
from unittest.mock import AsyncMock

import test_tiles as fixtures
import test_ninth_audit as gps_fixtures
from test_proximity import east
from test_static_departure_plan import route, NOW


class ScheduleRegressionTests(unittest.TestCase):
    def test_first_expiry_renews_entire_plan(self):
        mod = fixtures.get_coordinator()
        for times, first in (([120,120],120), ([240,360],120),
                             ([100,339,350,400],61), ([500,900],300)):
            with self.subTest(times=times):
                data = route(times)
                a = mod.add_schedule(data,NOW)
                self.assertEqual(mod.add_schedule(data,NOW+timedelta(seconds=first-.001),a),a)
                b = mod.add_schedule(data,NOW+timedelta(seconds=first),a)
                self.assertEqual(b['schedule_reference_timestamp'],(NOW+timedelta(seconds=first)).isoformat())
                self.assertEqual(datetime.fromisoformat(b['meeting_timestamp']),NOW+timedelta(seconds=first+max(times)))
                for timestamp, status, duration in zip(b['departure_timestamps'], b['departure_statuses'],times):
                    if status=='wait':
                        self.assertEqual(datetime.fromisoformat(timestamp),NOW+timedelta(seconds=first+max(times)-duration))
                    else:
                        self.assertIsNone(timestamp)
                self.assertEqual(a['departure_statuses'],b['departure_statuses'])
                self.assertEqual(a['departure_delays_seconds'],b['departure_delays_seconds'])

    def test_eight_hours_optional_timestamps_no_unknown_or_subminute_renewal(self):
        mod=fixtures.get_coordinator()
        for times in ([61,61],[240,360],[339,400],[600,1000]):
            with self.subTest(times=times):
                data=route(times); previous=None; last_ref=None; count=0
                for elapsed in range(0,28801,20):
                    now=NOW+timedelta(seconds=elapsed)
                    result=mod.add_schedule(data,now,previous)
                    reference=datetime.fromisoformat(result['schedule_reference_timestamp'])
                    if reference!=last_ref:
                        if last_ref is not None:
                            self.assertGreaterEqual((reference-last_ref).total_seconds(),60)
                        last_ref=reference;count+=1
                    self.assertGreater(datetime.fromisoformat(result['meeting_timestamp']),now)
                    for t,status in zip(result['departure_timestamps'],result['departure_statuses']):
                        if status=='wait': self.assertGreater(datetime.fromisoformat(t),now)
                        else: self.assertIsNone(t)
                    previous=result
                self.assertLessEqual(count,361) # 20 s polls, earliest expiry >60 s

    def test_translation_keys_and_placeholders(self):
        root=Path(__file__).resolve().parents[1]/'custom_components/meetup'
        def leaves(d, prefix=()):
            return {p for k,v in d.items() for p in (leaves(v,prefix+(k,)) if isinstance(v,dict) else {prefix+(k,)})}
        base=json.loads((root/'strings.json').read_text())
        for path in ('translations/de.json','translations/en.json'):
            localized=json.loads((root/path).read_text())
            self.assertEqual(leaves(localized),leaves(base))
            sensor=localized['entity']['sensor']
            self.assertEqual(set(sensor['departure_status']['state']),{'already_together','leave_now','wait','stationary'})
            self.assertIn('{tracker}',sensor['departure_status']['name'])
            self.assertIn('{tracker}',sensor['departure_delay']['name'])


class MovementRegressionTests(unittest.IsolatedAsyncioTestCase):
    def make(self, td):
        pts=[east(100),east(300),east(600)]
        c=gps_fixtures.GPSTests().make(td,pts,[5]*3)
        now=datetime.now(timezone.utc)
        c.hass.states={t:types.SimpleNamespace(state='home', attributes={'latitude':p[0],'longitude':p[1],'gps_accuracy':5},last_updated=now) for t,p in zip(c.trackers,pts)}
        c.positions=type(c).positions.__get__(c)
        return c, now

    @staticmethod
    def move(c, p, accuracy, stamp):
        state=c.hass.states[c.trackers[-1]]
        state.attributes.update(latitude=p[0],longitude=p[1],gps_accuracy=accuracy)
        state.last_updated=stamp

    async def test_superseded_route_keeps_its_own_accuracy_and_timestamp_then_catches_up(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=self.make(td); c.settings['movement']=0
            original=c._calculate; calls=[]
            async def calculate():
                r=await original(); calls.append(c._recheck_cache_only)
                self.move(c,east(600+100*len(calls)),5 if len(calls)==1 else 100,now+timedelta(seconds=len(calls)))
                return r
            c._calculate=calculate
            r=await c._refresh_locked()
            self.assertEqual(calls,[False,True]); self.assertEqual(len(c.calls),1)
            self.assertTrue(r['gps_snapshot_superseded']);self.assertTrue(r['route_available'])
            self.assertTrue(r['boundary_checked']);self.assertEqual(r['position_quality'],'good')
            self.assertEqual(r['input_gps_accuracy_m'],[5,5,5]);self.assertEqual(c.last_accuracy,[5]*3)
            self.assertEqual(r['gps_state_updated_at'][-1],(now+timedelta(seconds=1)).isoformat())
            self.assertEqual(c.last_points[-1],east(700))
            self.assertFalse(c._recheck_cache_only); self.assertIsNone(c._refresh_input)
            c._calculate=original
            s=await c._refresh_locked()
            self.assertFalse(s['gps_snapshot_superseded']);self.assertTrue(s['route_available'])
            self.assertEqual(s['position_quality'],'low'); self.assertEqual(c.last_points[-1],east(800))
            self.assertEqual(len(c.calls),1)

    async def test_missing_or_expired_gps_after_second_attempt_still_invalidates(self):
        for missing in (True,False):
            with self.subTest(missing=missing), tempfile.TemporaryDirectory() as td:
                c,now=self.make(td);c.settings['max_gps_age_seconds']=30
                original=c._calculate
                async def calculate():
                    r=await original()
                    if c._recheck_cache_only:
                        if missing: c.hass.states.pop(c.trackers[-1])
                        else: self.move(c,east(800),5,now-timedelta(seconds=60))
                    else: self.move(c,east(700),5,now)
                    return r
                c._calculate=calculate
                r=await c._refresh_locked()
                self.assertEqual(r['status'],'waiting_for_gps');self.assertFalse(r['route_available'])
                self.assertIsNone(c.last_result);self.assertIsNone(c.last_points)
                self.assertEqual(len(c.calls),1)

    async def test_retry_without_valid_route_is_not_promoted(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=self.make(td);original=c._calculate
            async def calculate():
                r=await original()
                if c._recheck_cache_only:
                    self.move(c,east(800),5,now)
                    return {'status':'no_common_path'}
                self.move(c,east(700),5,now)
                return r
            c._calculate=calculate
            r=await c._refresh_locked()
            self.assertEqual(r['status'],'not_available');self.assertFalse(r['route_available'])
            self.assertIsNone(c.last_result);self.assertEqual(len(c.calls),1)

    async def test_superseded_result_forces_recompute_even_if_position_returns(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=self.make(td);r=await c._refresh_locked()
            self.assertFalse(r['gps_snapshot_superseded'])
            c.last_result['gps_snapshot_superseded']=True
            original=c.search_tiles;c.search_tiles=AsyncMock(wraps=original)
            r=await c._refresh_locked()
            c.search_tiles.assert_awaited_once()
            self.assertFalse(r['gps_snapshot_superseded']);self.assertTrue(r['route_available'])

    async def test_event_filter_does_not_suppress_pending_uncertainty_or_superseded_route(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=self.make(td);await c._refresh_locked()
            requests=[]
            def schedule(hass,coro,name): requests.append(name);coro.close()
            c.config_entry=types.SimpleNamespace(async_create_background_task=schedule)
            async def refresh(): pass
            c.async_request_refresh=refresh
            def state(p): return types.SimpleNamespace(state='home',attributes={'latitude':p[0],'longitude':p[1],'gps_accuracy':5})
            event=types.SimpleNamespace(data={'entity_id':c.trackers[-1],'old_state':state(east(600)),'new_state':state(east(601))})
            c._changed(event);self.assertEqual(requests,[])
            c.last_result['uncertainty_status']='deferred_gps_change'
            c._changed(event);self.assertEqual(len(requests),1)
            c.last_result['uncertainty_status']='estimated';c.last_result['gps_snapshot_superseded']=True
            c._changed(event);self.assertEqual(len(requests),2)
