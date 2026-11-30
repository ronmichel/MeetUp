"""Live schedules, selective state updates and final GPS validation."""
import tempfile
import types
import unittest
from datetime import datetime, timedelta, timezone
from unittest.mock import patch

import test_tiles as fixtures
from test_proximity import BASE, east
import test_proximity as proximity_fixtures
from test_second_audit import load_ui


class ScheduleTests(unittest.TestCase):
    def test_short_and_zero_plans_are_static(self):
        mod = fixtures.get_coordinator()
        now = datetime(2026, 11, 25, 21, 41, 4, tzinfo=timezone.utc)
        for seconds in (0, 8.056, 60):
            data = {'individual_seconds': [seconds]*3, 'speeds_kmh': [5]*3, 'person_count': 3}
            a = mod.add_schedule(data, now)
            self.assertNotIn('meeting_timestamp', a)
            self.assertEqual(a['departure_statuses'], ['leave_now']*3)
            for elapsed in (8, 20, 60, 300, 28800):
                self.assertEqual(mod.add_schedule(data, now + timedelta(seconds=elapsed), a), a)

    def test_optional_expiry_and_malformed_reference(self):
        mod = fixtures.get_coordinator()
        now = datetime(2026, 11, 25, tzinfo=timezone.utc)
        data = {'individual_seconds': [100, 200, 0], 'speeds_kmh': [5, 5, 0]}
        a = mod.add_schedule(data, now)
        b = mod.add_schedule(data, now + timedelta(seconds=100), a)
        self.assertEqual(b['departure_timestamps'], [(now+timedelta(seconds=200)).isoformat(),None,None])
        self.assertEqual(b['meeting_timestamp'], (now+timedelta(seconds=300)).isoformat())
        c = mod.add_schedule(data, now + timedelta(seconds=200), b)
        self.assertEqual(c['meeting_timestamp'], (now+timedelta(seconds=400)).isoformat())
        self.assertEqual(c['schedule_reference_timestamp'], (now+timedelta(seconds=200)).isoformat())
        d = mod.add_schedule(data, now + timedelta(seconds=300), c)
        self.assertEqual(datetime.fromisoformat(d['meeting_timestamp']), now + timedelta(seconds=500))
        for corrupted in ('invalid', '2026-11-25T00:00:00', None):
            previous = {**a, 'schedule_reference_timestamp': corrupted}
            b = mod.add_schedule(data, now + timedelta(seconds=1), previous)
            self.assertEqual(datetime.fromisoformat(b['meeting_timestamp']), now + timedelta(seconds=201))

    def test_seconds_and_no_rolling_attributes_on_history_sensors(self):
        _, sensor, tracker = load_ui()
        now = datetime(2026, 11, 25, tzinfo=timezone.utc)
        data = {'person_count': 2, 'individual_seconds': [21.234, 0], 'travel_seconds': 21.234,
                'minutes': .35, 'individual_minutes': [.35, 0], 'speeds_kmh': [5, 0],
                'latitude': 48., 'longitude': 11., 'status': 'optimal_model', 'distance_m': 29,
                'input_gps_accuracy_m': [5, 5]}
        c = types.SimpleNamespace(trackers=['person.a', 'person.b'], data=fixtures.get_coordinator().add_schedule(data, now))
        entry = types.SimpleNamespace(entry_id='e', title='MeetUp')
        meeting = sensor.MeetingTime(c, entry); individual = sensor.IndividualTime(c, entry, 0)
        self.assertEqual(meeting.native_value, 21); self.assertEqual(individual.native_value, 21)
        self.assertEqual(meeting._attr_native_unit_of_measurement, 's')
        self.assertEqual(sensor.IndividualTime(c, entry, 1).native_value, 0)
        self.assertNotIn('meeting_timestamp', meeting.extra_state_attributes or {})
        self.assertNotIn('departure_timestamp', individual.extra_state_attributes)
        self.assertNotIn('meeting_timestamp', tracker.MeetingTracker(c, entry).extra_state_attributes)
        for entity in (meeting, individual):
            self.assertIn('*', entity._unrecorded_attributes)
        dep = sensor.DepartureTimestamp(c, entry, 1)
        self.assertFalse(dep.available); self.assertIsNone(dep.native_value)
        self.assertTrue(dep.extra_state_attributes['stationary'])
        self.assertEqual(sensor.MeetingTimestamp(c, entry).extra_state_attributes['schedule_kind'], 'meeting')

    def test_entity_update_only_for_own_state_attributes_and_availability(self):
        _, sensor, tracker = load_ui()
        c = types.SimpleNamespace(trackers=['a','b'], data={'travel_seconds': 10, 'individual_seconds':[10, 5], 'latitude':48., 'longitude':11.})
        entry = types.SimpleNamespace(entry_id='e', title='MeetUp')
        meeting = sensor.MeetingTime(c, entry); marker = tracker.MeetingTracker(c, entry)
        base = sensor.MeetingEntity.__mro__[1]
        writes = []
        def write(entity): writes.append(entity)
        with patch.object(base, '_handle_coordinator_update', write, create=True):
            meeting.entity_id = 'sensor.meetup_meeting_time'; marker.entity_id = 'device_tracker.meetup_meeting_point'
            for entity in (meeting, marker): entity._handle_coordinator_update()
            self.assertEqual(writes, [meeting, marker])
            c.data['meeting_timestamp'] = '2026-11-25T00:00:00+00:00'
            c.data['overpass_budget_remaining_requests'] = 5
            for entity in (meeting, marker): entity._handle_coordinator_update()
            self.assertEqual(len(writes), 2)
            c.data['individual_seconds'][1] = 6
            meeting._handle_coordinator_update(); self.assertEqual(len(writes),2)
            c.data['travel_seconds'] = 11
            meeting._handle_coordinator_update(); self.assertEqual(writes[-1], meeting)
            self.assertEqual(len(writes),3)
            c.data['longitude'] = 11.0001
            marker._handle_coordinator_update(); self.assertEqual(writes[-1], marker)
            c.data={}; meeting._handle_coordinator_update(); marker._handle_coordinator_update()
            self.assertEqual(len(writes),6)
            meeting._handle_coordinator_update(); marker._handle_coordinator_update(); self.assertEqual(len(writes),6)


class GPSTests(unittest.IsolatedAsyncioTestCase):
    def make(self, td, points, accuracies):
        raw = fixtures.CoordinatorTests.road([BASE, east(2000)], [(1,2)])
        c = proximity_fixtures.CoordinatorProximityTests().coordinator(td, points, accuracies, raw)
        c.run_number=0; c.entry_tag='test'; c.last_compute=None
        return c

    async def test_moved_during_download_retries_on_same_cached_graph(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[east(100), east(300), east(600)]
            c=self.make(td,pts,[5]*3)
            old_download=c.download_tile
            async def download(b):
                result=await old_download(b)
                pts[2]=east(800)
                return result
            c.download_tile=download
            result=await c._refresh_locked()
            self.assertEqual(result['status'],'optimal_model')
            self.assertEqual(len(c.calls),1)
            self.assertAlmostEqual(result['travel_seconds'],350/ (5/3.6), places=3)
            self.assertEqual(c.last_points,pts)
            self.assertEqual(result['position_quality'],'good')
            self.assertIsNone(c._refresh_input); self.assertFalse(c._recheck_cache_only)

    async def test_accuracy_and_group_transition_below_movement_threshold(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[BASE,east(3),east(9)]
            acc=[5,5,100]
            c=self.make(td,pts,acc)
            orig=c.download_tile
            async def download(b):
                result=await orig(b)
                acc[2]=5  # valid full group, same location
                return result
            c.download_tile=download
            result=await c._refresh_locked()
            self.assertEqual(result['status'],'co_located')
            self.assertEqual(len(c.calls),1)
            self.assertEqual(result['effective_person_count'],1)
            self.assertEqual(result['position_quality'],'good')
            self.assertEqual(result['search_strategy'],'not_required')

    async def test_gps_expiry_or_missing_after_await_discards_result(self):
        for missing in (False,True):
            with self.subTest(missing=missing), tempfile.TemporaryDirectory() as td:
                pts=[east(100),east(300),east(600)]
                c=self.make(td,pts,[5]*3)
                c.settings['max_gps_age_seconds']=30
                now=datetime.now(timezone.utc)
                states={t:types.SimpleNamespace(state='home',attributes={'latitude':p[0],'longitude':p[1],'gps_accuracy':5},last_updated=now) for t,p in zip(c.trackers,pts)}
                c.hass.states=states; c.positions=type(c).positions.__get__(c)
                orig=c.download_tile
                async def download(b):
                    r=await orig(b)
                    if missing: states.pop(c.trackers[-1])
                    else: states[c.trackers[-1]].last_updated=now-timedelta(seconds=60)
                    return r
                c.download_tile=download
                result=await c._refresh_locked()
                self.assertEqual(result['status'],'waiting_for_gps')
                self.assertFalse(result['route_available']);self.assertNotIn('meeting_timestamp',result)
                self.assertIsNone(c.last_result);self.assertIsNone(c.last_points)
                self.assertEqual(len(c.calls),1);self.assertIsNotNone(c.graph)
                if not missing:self.assertEqual(result['gps_age_status'],'stale')

    async def test_continuous_movement_is_bounded_and_cache_only(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[east(100),east(300),east(600)]
            c=self.make(td,pts,[5]*3)
            orig=c._calculate; flags=[]
            async def calculate():
                flags.append(c._recheck_cache_only)
                r=await orig()
                pts[-1]=east(600+100*len(flags))
                return r
            c._calculate=calculate
            result=await c._refresh_locked()
            self.assertEqual(flags,[False,True])
            self.assertEqual(result['status'],'optimal_model')
            self.assertTrue(result['route_available']);self.assertTrue(result['gps_snapshot_superseded'])
            self.assertTrue(result['boundary_checked']);self.assertEqual(result['position_quality'],'good')
            self.assertEqual(c.last_points[-1],east(700))
            self.assertAlmostEqual(result['travel_seconds'],300/(5/3.6),places=3)
            self.assertIsNotNone(result['meeting_timestamp'])
            self.assertEqual(len(c.calls),1)
            c._recheck_cache_only=True
            with self.assertRaisesRegex(ValueError,'deferred to next refresh'):
                await type(c).download_tile(c, (47.,11.,47.01,11.01))

    async def test_quality_separate_from_optimality_and_refreshed_gps_age(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[east(100),east(300),east(600)]
            c=self.make(td,pts,[5,5,100])
            now=datetime.now(timezone.utc)
            c.hass.states={t:types.SimpleNamespace(state='home',attributes={'latitude':p[0],'longitude':p[1],'gps_accuracy':a},last_updated=now) for t,p,a in zip(c.trackers,pts,[5,5,100])}
            c.positions=type(c).positions.__get__(c)
            orig=c.download_tile
            async def download(b):
                r=await orig(b)
                c.hass.states[c.trackers[-1]].last_reported=now-timedelta(seconds=420)
                return r
            c.download_tile=download
            result=await c._refresh_locked()
            self.assertEqual(result['status'],'optimal_model')
            self.assertEqual(result['position_quality'],'low')
            self.assertEqual(result['gps_age_status'],'stale')
            self.assertGreaterEqual(result['oldest_gps_age_seconds'],420)
            self.assertTrue(result['route_available'])

    async def test_expensive_uncertainty_deferred_only_on_retry_and_recovered(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[east(100),east(300),east(600)]
            c=self.make(td,pts,[5]*3)
            orig=c.download_tile
            async def download(b):
                r=await orig(b); pts[2]=east(800); return r
            c.download_tile=download
            # Force work-budget deferral even on this small synthetic graph.
            with patch.dict(type(c).uncertainty.__wrapped__.__globals__, {'RETRY_SCENARIO_WORK': 0}):
                r=await c._refresh_locked()
            self.assertEqual(r['status'],'optimal_model')
            self.assertEqual(r['uncertainty_status'],'deferred_gps_change')
            self.assertIsNone(r['time_uncertainty_seconds'])
            self.assertTrue(r['route_available'])
            self.assertEqual(len(c.calls),1)
            s=await c._refresh_locked()
            self.assertEqual(s['uncertainty_status'],'estimated')
            self.assertIsNotNone(s['time_uncertainty_seconds'])
            self.assertEqual(s['travel_seconds'],r['travel_seconds'])
            self.assertEqual(len(c.calls),1)
