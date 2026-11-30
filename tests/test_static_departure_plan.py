"""Native departure advice, optional timestamps and recorder-friendly states."""
from datetime import datetime, timedelta, timezone
from pathlib import Path
import json
import types
import unittest
from unittest.mock import patch

import test_tiles as fixtures
from test_second_audit import load_ui
from tile_test.const import DEPARTURE_STATUSES

NOW = datetime(2026, 11, 25, 18, tzinfo=timezone.utc)
ROOT = Path(__file__).resolve().parents[1]


def route(times, speeds=None, **extra):
    return {'person_count': len(times), 'individual_seconds': list(times),
            'speeds_kmh': list(speeds if speeds is not None else [5]*len(times)),
            'travel_seconds': max(times), 'minutes': max(times)/60,
            'status': 'optimal_model', 'calculation_mode': 'network',
            'latitude': 48., 'longitude': 11., 'meeting_accuracy_m': 5,
            'time_uncertainty_seconds': 10, 'route_available': True, **extra}


class StaticPlanTests(unittest.TestCase):
    def setUp(self):
        self.mod = fixtures.get_coordinator()

    def test_mixed_four_person_plan(self):
        data = route([900, 1500, 1470, 0], [5, 5, 5, 0])
        out = self.mod.add_schedule(data, NOW)
        self.assertEqual(out['departure_statuses'], ['wait', 'leave_now', 'leave_now', 'stationary'])
        self.assertEqual(out['departure_delays_seconds'], [600, 0, 0, None])
        self.assertEqual(out['meeting_timestamp'], (NOW+timedelta(seconds=1500)).isoformat())
        self.assertEqual(out['departure_timestamps'], [(NOW+timedelta(seconds=600)).isoformat(), None, None, None])
        self.assertEqual(data['individual_seconds'], [900, 1500, 1470, 0])
        self.assertNotIn('departure_statuses', data)

    def test_threshold_raw_and_stationary_precedence(self):
        for t in (0, 8.057, 59.999, 60, 60.0001):
            data = route([0, t], [0, 5], position_quality='low')
            out = self.mod.add_schedule(data, NOW)
            self.assertEqual(out['departure_statuses'], ['stationary', 'leave_now'])
            self.assertEqual(out['departure_delays_seconds'], [None, 0])
            self.assertEqual('meeting_timestamp' in out, t>60)
            self.assertEqual(out['travel_seconds'], t)
        data = route([0, 70], [0,5], calculation_mode='co_located')
        self.assertNotIn('meeting_timestamp', self.mod.add_schedule(data, NOW))
        for delay in (59.999, 60, 60.001, 61):
            out = self.mod.add_schedule(route([200-delay,200]), NOW)
            self.assertEqual(out['departure_statuses'][0], 'wait' if delay>60 else 'leave_now')
            self.assertEqual(out['departure_delays_seconds'][0], round(delay) if delay>60 else 0)
            self.assertEqual(out['departure_timestamps'][0] is not None, delay>60)

    def test_short_route_is_not_proximity_evidence(self):
        for times in ([5.886,8.403],[0,0],[59.999,60]):
            data=route(times,[160,5],position_quality='low')
            out=self.mod.add_schedule(data,NOW)
            self.assertEqual(out['departure_statuses'],['leave_now','leave_now'])
            self.assertEqual(out['departure_delays_seconds'],[0,0])
            self.assertNotIn('meeting_timestamp',out)
        # The actual proximity classifier, not the ETA, permits the label.
        data=route([2,3])
        data.update(status='co_located',calculation_mode='co_located')
        out=self.mod.add_schedule(data,NOW)
        self.assertEqual(out['departure_statuses'],['already_together']*2)
        self.assertNotIn('meeting_timestamp',out)
        # A failed stationary plan cannot keep departure advice from a route.
        conflict=self.mod.add_schedule({**out,'status':'stationary_conflict'},NOW)
        self.assertEqual(conflict['departure_statuses'],[None,None])
        self.assertEqual(conflict['departure_delays_seconds'],[None,None])

    def test_invalid_plan_removes_old_schedule(self):
        data = route([100,200])
        previous = self.mod.add_schedule(data, NOW)
        for bad in ({'status':'waiting_for_gps'}, {'route_available':False}, {'speeds_kmh':[5]},
                    {'individual_seconds':[100]}, {'individual_seconds':[100,float('nan')]},
                    {'individual_seconds':[100,-1]}, {'speeds_kmh':[5,True]}, {'speeds_kmh':None}):
            out = self.mod.add_schedule({**previous, **bad}, NOW+timedelta(seconds=20), previous)
            self.assertEqual(out['departure_statuses'], [None,None])
            self.assertEqual(out['departure_delays_seconds'], [None,None])
            for key in self.mod.SCHEDULE_KEYS:
                self.assertNotIn(key, out)

    def test_optional_refresh_on_new_position_and_clock_rollback(self):
        data = route([900,1500])
        a = self.mod.add_schedule(data,NOW,snapshot=('a',))
        # Actual internal coordinator snapshot differs from public data.
        previous = {'individual_seconds':(900,1500),'speeds_kmh':(5,5),
                    'snapshot':('a',),'schedule_reference_timestamp':a['schedule_reference_timestamp']}
        b = self.mod.add_schedule(data,NOW+timedelta(seconds=20),previous,snapshot=('a',))
        self.assertEqual(a,b)
        c = self.mod.add_schedule(data,NOW+timedelta(seconds=20),previous,snapshot=('b',))
        self.assertNotEqual(c['meeting_timestamp'],a['meeting_timestamp'])
        d = self.mod.add_schedule(data,NOW-timedelta(seconds=1),previous,snapshot=('a',))
        self.assertEqual(d['schedule_reference_timestamp'],(NOW-timedelta(seconds=1)).isoformat())

    def test_short_long_short_transitions(self):
        first = self.mod.add_schedule(route([60,60]), NOW)
        second = self.mod.add_schedule(route([100,300]), NOW+timedelta(seconds=20), first)
        third = self.mod.add_schedule(route([40,40]), NOW+timedelta(seconds=40), second)
        self.assertNotIn('meeting_timestamp',first)
        self.assertIsNotNone(second['meeting_timestamp'])
        self.assertNotIn('meeting_timestamp',third)
        self.assertEqual(third['departure_statuses'],['leave_now']*2)


class EntityStabilityTests(unittest.IsolatedAsyncioTestCase):
    async def entities(self, count):
        _, sensor, tracker = load_ui()
        c = types.SimpleNamespace(trackers=[f'person.p{i}' for i in range(count)], data={})
        entry = types.SimpleNamespace(entry_id='entry', title='MeetUp', runtime_data=c)
        entities=[]
        await sensor.async_setup_entry(None,entry,entities.extend)
        await tracker.async_setup_entry(None,entry,entities.extend)
        for e in entities: e.entity_id = e._attr_unique_id
        return c, entities, sensor

    async def test_default_enabled_counts(self):
        for n in (2,3,4):
            _, entities, sensor = await self.entities(n)
            optional = [e for e in entities if getattr(e,'_attr_entity_registry_enabled_default',True) is False]
            self.assertEqual(len(entities),29)
            self.assertEqual(len(optional),5)
            self.assertTrue(all(isinstance(e,sensor.ScheduleTimestamp) for e in optional))
            self.assertEqual(len(entities)-len(optional),24)
            self.assertTrue(all(not e._attr_entity_registry_visible_default for e in entities if getattr(e,'i',-1)>=n))
            self.assertTrue(all('*' in e._unrecorded_attributes for e in entities))

    async def test_eight_hour_stillness_no_default_entity_publications(self):
        mod=fixtures.get_coordinator()
        for times in ([8.057]*3,[900,1500,1470,0]):
            c, entities, sensor = await self.entities(len(times))
            active = [e for e in entities if getattr(e,'_attr_entity_registry_enabled_default',True)]
            speeds = [5]*3 if len(times)==3 else [5,5,5,0]
            data = route(times,speeds,gps_age_status='fresh',position_quality='low',
                         map_fetched_at=NOW.isoformat(),osm_data_timestamp=NOW.isoformat())
            c.data = mod.publication_data(mod.add_schedule(data,NOW))
            writes=[]
            with patch.object(sensor.MeetingEntity.__mro__[1], '_handle_coordinator_update', lambda e:writes.append(e), create=True):
                for e in active: e._handle_coordinator_update()
                self.assertEqual(len(writes),len(active))
                writes.clear()
                previous = c.data
                for elapsed in range(20,28801,20):
                    now = NOW+timedelta(seconds=elapsed)
                    # Periodic identical GPS reports and ticking ages must not
                    # reach any default entity's published attributes.
                    current={**data,'map_age_hours':elapsed/3600,'cache_age_hours':elapsed/3600,
                             'osm_data_age_hours':elapsed/3600,'oldest_gps_age_seconds':elapsed,
                             'gps_state_updated_at':[now.isoformat()]*len(times)}
                    c.data=mod.publication_data(mod.add_schedule(current,now,previous))
                    previous=c.data
                    for e in active: e._handle_coordinator_update()
                self.assertEqual(writes,[])
                # An actual change of route should still publish the durations.
                c.data=mod.publication_data(mod.add_schedule(route([100]*len(times),speeds),NOW))
                for e in active: e._handle_coordinator_update()
                self.assertTrue(any(isinstance(e,sensor.MeetingTime) for e in writes))

    async def test_subsecond_duration_noise_and_diagnostics_only(self):
        c, entities, sensor = await self.entities(2)
        mod=fixtures.get_coordinator()
        active=[e for e in entities if isinstance(e,(sensor.MeetingTime,sensor.IndividualTime,sensor.DepartureStatus,sensor.DepartureDelay)) and getattr(e,'i',-1)<2]
        c.data=mod.publication_data(mod.add_schedule(route([8.057,8.057]),NOW))
        writes=[]
        with patch.object(sensor.MeetingEntity.__mro__[1], '_handle_coordinator_update', lambda e:writes.append(e), create=True):
            for e in active: e._handle_coordinator_update()
            writes.clear()
            c.data=mod.publication_data(mod.add_schedule(route([8.422,8.499],input_gps_accuracy_m=[5,100],time_uncertainty_seconds=318),NOW))
            for e in active: e._handle_coordinator_update()
            self.assertEqual(writes,[])
            c.data=mod.publication_data(mod.add_schedule(route([8.6,8.6]),NOW))
            for e in active: e._handle_coordinator_update()
            self.assertEqual(len(writes),3)

    async def test_native_stationary_unknown_and_missing_plan(self):
        c, entities, sensor = await self.entities(2)
        mod=fixtures.get_coordinator()
        c.data=mod.publication_data(mod.add_schedule(route([0,8],[0,5]),NOW))
        status=[e for e in entities if isinstance(e,sensor.DepartureStatus) and e.i<2]
        delay=[e for e in entities if isinstance(e,sensor.DepartureDelay) and e.i<2]
        self.assertEqual([e.native_value for e in status],['stationary','leave_now'])
        self.assertEqual([e.native_value for e in delay],[None,0])
        self.assertTrue(all(e.available for e in status))
        self.assertEqual([e.available for e in delay],[False,True])
        c.data=mod.publication_data(mod.add_schedule({'status':'waiting_for_gps','person_count':2},NOW))
        self.assertTrue(all(not e.available and e.native_value is None for e in status+delay))

    async def test_localized_status_keys_and_no_frontend_files(self):
        for file in ('strings.json','translations/de.json','translations/en.json'):
            data=json.loads((ROOT/'custom_components/meetup'/file).read_text())['entity']['sensor']
            self.assertEqual(set(data['departure_status']['state']),set(DEPARTURE_STATUSES))
            self.assertIn('{tracker}',data['departure_status']['name'])
            self.assertIn('{tracker}',data['departure_delay']['name'])
        self.assertFalse((ROOT/'examples').exists())
