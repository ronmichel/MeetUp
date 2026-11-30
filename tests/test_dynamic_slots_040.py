"""Native number controls and the registry lifecycle of all four slots."""
import importlib
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock,patch

from test_second_audit import load_ui
from test_zone_sources import ZoneRuntime
from test_proximity import east
from tile_test.const import entry_settings,configured_trackers,configured_speeds
from tile_test.slots import SLOT_KEYS,sync_slot_registry,restore_slot_preferences


def load_number():
    flow,sensor,_=load_ui()
    entity=types.ModuleType('tile_test.entity')
    entity.MeetingEntity=sensor.MeetingEntity
    entity.source_name=sensor.source_name
    number=types.ModuleType('homeassistant.components.number')
    number.NumberEntity=type('NumberEntity',(),{})
    number.NumberMode=types.SimpleNamespace(BOX='box')
    exceptions=types.ModuleType('homeassistant.exceptions')
    exceptions.HomeAssistantError=type('HomeAssistantError',(Exception,),{})
    with patch.dict(sys.modules,{'tile_test.entity':entity,'tile_test.config_flow':flow,
                                 'homeassistant.components.number':number,'homeassistant.exceptions':exceptions}):
        return importlib.import_module('tile_test.number')


class CountAndSpeed(unittest.IsolatedAsyncioTestCase):
    async def test_native_count_and_speed_controls_keep_inactive_preferences(self):
        mod=load_number()
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            data={**c.settings,'person_count':2,'tracker_1':'person.a','tracker_2':'person.b','tracker_3':'person.c'}
            entry=types.SimpleNamespace(entry_id='slots',title='MeetUp',data=data,
                                        options={'speed_3':8.5,'mode_3':'taxi','traffic_3':True},runtime_data=c)
            from test_mode_switches import init_modes
            init_modes(c,2)
            c.person_count=2;c.trackers=['person.a','person.b'];c.settings=entry_settings(entry.data,entry.options)
            c._configured_settings=dict(c.settings)
            c.hass.states['person.a'].attributes['friendly_name']='A'
            c.hass.states['person.b'].attributes['friendly_name']='B'
            c.hass.config_entries=types.SimpleNamespace(async_update_entry=lambda e,**kw:setattr(e,'options',kw['options']))
            entities=[]
            await mod.async_setup_entry(c.hass,entry,entities.extend)
            self.assertEqual(len(entities),5)
            count,*speeds=entities
            self.assertEqual(count.entity_id,'number.meetup_coordinate_source_count')
            self.assertEqual(count.native_value,2)
            self.assertEqual((count._attr_native_min_value,count._attr_native_max_value,count._attr_native_step,count._attr_mode),(2,4,1,'box'))
            self.assertEqual([s.entity_id for s in speeds],[f'number.meetup_walking_speed_{i}' for i in range(1,5)])
            self.assertTrue(all(not s._attr_entity_registry_enabled_default for s in speeds[2:]))
            for entity in entities:
                entity.hass=c.hass
                entity._handle_coordinator_update=Mock()
            with patch.object(mod,'excluded_trackers',return_value=[]):
                for invalid in (True,1,5,2.5,float('nan')):
                    with self.assertRaises(mod.HomeAssistantError):await count.async_set_native_value(invalid)
                await speeds[0].async_set_native_value(6.5)
                new=entry_settings(entry.data,entry.options)
                self.assertTrue(c.request_source_settings(new))
                c.apply_source_settings()
                self.assertEqual(configured_speeds(c.settings),(6.5,5.))
                with self.assertRaises(mod.HomeAssistantError):await speeds[2].async_set_native_value(6.)
                await count.async_set_native_value(4)
                self.assertEqual(entry.options['desired_person_count'],4)
                self.assertEqual(entry_settings(entry.data,entry.options)['person_count'],2)
                expanded=mod.desired_settings(entry)
                self.assertFalse(c.request_source_settings(expanded))
                self.assertEqual(configured_trackers(expanded),['person.a','person.b','person.c',''])
                self.assertEqual(configured_speeds(expanded),(6.5,5.,8.5,5.))
                self.assertEqual(count.native_value,4)
                await count.async_set_native_value(2)
                self.assertEqual(entry.options['speed_3'],8.5)
                self.assertEqual(entry.options['mode_3'],'taxi')
                self.assertTrue(entry.options['traffic_3'])
                # A formerly inactive source has been reassigned to slot 2.
                entry.options={**entry.options,'tracker_2':'person.c'}
                await count.async_set_native_value(3)
                self.assertEqual(configured_trackers(mod.desired_settings(entry)),['person.a','person.c',''])
                self.assertEqual(entry.options['speed_3'],8.5)

    async def test_zone_speed_is_fixed_but_mobile_preference_is_not_lost(self):
        mod=load_number()
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            entry=types.SimpleNamespace(entry_id='z',title='MeetUp',data=c.settings,options={'speed_1':7.2},runtime_data=c)
            c.hass.states['zone.example'].attributes['friendly_name']='Destination'
            number=mod.WalkingSpeed(c,entry,0)
            self.assertFalse(number.available)
            self.assertEqual(number.native_value,7.2)
            with self.assertRaises(mod.HomeAssistantError):await number.async_set_native_value(4.)
            self.assertEqual(configured_speeds(entry_settings(entry.data,entry.options))[0],0.)
            c.trackers[0]='person.a'
            self.assertTrue(number.available)
            self.assertEqual(number.native_value,7.2)


class RegistryLifecycle(unittest.TestCase):
    def test_inactive_slots_and_optional_timestamps(self):
        entry=types.SimpleNamespace(entry_id='e')
        registry=Mock()
        records=[]
        for i in range(1,5):
            for prefix in SLOT_KEYS:
                disabled='integration' if (i>2 and prefix!='source') or prefix=='departure' else None
                if i==2 and prefix=='route':disabled='user'
                records.append(types.SimpleNamespace(unique_id=f'e_{prefix}_{i}',entity_id=f'sensor.test_{prefix}_{i}',
                             platform='meetup',disabled_by=disabled,options={}))
        by_id={r.entity_id:r for r in records}
        registry.async_update_entity.side_effect=lambda eid,**kw:setattr(by_id[eid],'disabled_by',kw['disabled_by'])
        def options(eid,domain,value):
            by_id[eid].options={domain:value} if value is not None else {}
        registry.async_update_entity_options.side_effect=options
        er=types.ModuleType('homeassistant.helpers.entity_registry')
        er.RegistryEntryDisabler=types.SimpleNamespace(INTEGRATION='integration')
        er.async_get=lambda hass:registry
        er.async_entries_for_config_entry=lambda reg,eid:records
        helpers=types.ModuleType('homeassistant.helpers')
        helpers.entity_registry=er
        with patch.dict(sys.modules,{'homeassistant.helpers':helpers,'homeassistant.helpers.entity_registry':er}):
            sync_slot_registry(None,entry,4)
            self.assertTrue(all(r.disabled_by is None for r in records if r.unique_id.endswith(('_3','_4')) and '_departure_' not in r.unique_id))
            self.assertEqual(by_id['sensor.test_departure_3'].disabled_by,'integration')
            self.assertEqual(by_id['sensor.test_route_2'].disabled_by,'user')
            by_id['sensor.test_departure_3'].disabled_by=None
            sync_slot_registry(None,entry,2)
            self.assertTrue(all(r.disabled_by=='integration' for r in records if r.unique_id.endswith(('_3','_4')) and '_source_' not in r.unique_id))
            self.assertTrue(by_id['sensor.test_departure_3'].options['meetup']['slot_was_enabled'])
            sync_slot_registry(None,entry,4)
            self.assertIsNone(by_id['sensor.test_departure_3'].disabled_by)
            self.assertEqual(by_id['sensor.test_departure_4'].disabled_by,'integration')
            self.assertEqual(by_id['sensor.test_route_2'].disabled_by,'user')
            registry.reset_mock()
            sync_slot_registry(None,entry,4)
            registry.async_update_entity.assert_not_called()
            registry.async_update_entity_options.assert_not_called()

    def test_preferences_restore_even_when_control_entity_is_disabled(self):
        coordinator=types.SimpleNamespace(person_count=3,set_travel_mode=Mock(),set_traffic=Mock())
        entry=types.SimpleNamespace(data={},options={'mode_1':'taxi','traffic_1':True,'mode_3':'stationary','mode_4':'car'})
        restore_slot_preferences(coordinator,entry)
        self.assertEqual(coordinator.set_travel_mode.call_count,2)
        coordinator.set_travel_mode.assert_any_call(0,'taxi',restore=True)
        coordinator.set_travel_mode.assert_any_call(2,'stationary',restore=True)
        coordinator.set_traffic.assert_called_once_with(0,True,restore=True)
