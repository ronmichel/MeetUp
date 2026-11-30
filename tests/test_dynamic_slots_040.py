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
from tile_test.slots import SLOT_KEYS,sync_slot_registry,restore_slot_preferences,SlotConfiguration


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



class StagedLifecycle(unittest.IsolatedAsyncioTestCase):
    def make_controller(self):
        entry=types.SimpleNamespace(entry_id='stage',data={'person_count':2,'tracker_1':'person.a','tracker_2':'person.b'},options={})
        c=types.SimpleNamespace(person_count=2,trackers=['person.a','person.b'],
                                _mode_changed=Mock(),async_update_listeners=Mock())
        hass=types.SimpleNamespace(loop=Mock(),config_entries=types.SimpleNamespace(
            async_update_entry=lambda e,**kw:setattr(e,'options',kw['options']),
            async_schedule_reload=Mock()))
        controller=SlotConfiguration(hass,entry,c)
        c.slot_configuration=controller
        return controller,hass,entry,c

    async def test_empty_slots_no_reload_and_only_final_count_committed(self):
        flow,sensor,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        with patch('tile_test.slots.sync_source_controls') as controls, \
             patch('tile_test.slots.sync_slot_registry',return_value=True) as registry, \
             patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
             patch.object(flow,'excluded_trackers',return_value=[]):
            self.assertFalse(controller.changed())
            for count in (3,4):
                entry.options={**entry.options,'desired_person_count':count}
                self.assertTrue(controller.changed())
                self.assertEqual(entry_settings(entry.data,entry.options)['person_count'],2)
                self.assertEqual(controller.pending_data()['status'],'waiting_for_sources')
            self.assertEqual(c._mode_changed.call_count,1)
            hass.loop.call_later.assert_not_called()
            registry.assert_not_called()
            hass.config_entries.async_schedule_reload.assert_not_called()
            # Even an accidental direct commit must not bypass completeness.
            controller.commit()
            registry.assert_not_called()
            entry.options={**entry.options,'tracker_3':'person.c'}
            self.assertTrue(controller.changed())
            self.assertEqual(controller.pending_data()['unassigned_source_slots'],[4])
            hass.loop.call_later.assert_not_called()
            c.data={'travel_seconds':100,'route_available':True,'latitude':47.,'longitude':11.}
            ui_entry=types.SimpleNamespace(entry_id='stage',title='MeetUp')
            meeting=sensor.MeetingTime(c,ui_entry)
            status=sensor.MeetingStatus(c,ui_entry)
            self.assertIsNone(meeting.native_value)
            self.assertEqual(status.native_value,'waiting_for_sources')
            entry.options={**entry.options,'tracker_4':'person.d'}
            self.assertTrue(controller.changed())
            hass.loop.call_later.assert_called_once_with(2.,controller.commit)
            # Duplicate listener delivery does not reset or duplicate the timer.
            controller.changed()
            self.assertEqual(hass.loop.call_later.call_count,1)
            controller.commit()
            self.assertEqual(entry.options['person_count'],4)
            self.assertEqual(c.person_count,2)
            registry.assert_called_once_with(hass,entry,4)
            hass.config_entries.async_schedule_reload.assert_not_called()
            self.assertTrue(controller.changed())
            controller.commit()
            self.assertEqual(registry.call_count,1)
            self.assertEqual(controller.pending_data()['status'],'initializing')
            controls.assert_any_call(hass,entry,3)
            controls.assert_any_call(hass,entry,4)

    async def test_debounce_retained_sources_and_cancel(self):
        flow,_,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        with patch('tile_test.slots.sync_source_controls'), \
             patch('tile_test.slots.sync_slot_registry') as registry, \
             patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
             patch.object(flow,'excluded_trackers',return_value=[]):
            entry.options={'desired_person_count':3,'tracker_3':'person.c'}
            controller.changed()
            first=hass.loop.call_later.return_value
            entry.options['desired_person_count']=4
            controller.changed()
            first.cancel.assert_called_once()
            self.assertIsNone(controller.timer)
            entry.options['desired_person_count']=2
            self.assertFalse(controller.changed())
            self.assertIsNone(controller.pending_data())
            self.assertEqual(c._mode_changed.call_count,2)
            registry.assert_not_called()
            hass.config_entries.async_schedule_reload.assert_not_called()
            controller.close()
            controller.commit()
            registry.assert_not_called()

    async def test_reduction_explicit_reload_once_and_update_queued_target(self):
        flow,_,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        c.person_count=4
        entry.data.update(person_count=4,tracker_3='person.c',tracker_4='person.d')
        with patch('tile_test.slots.sync_source_controls'), \
             patch('tile_test.slots.sync_slot_registry',return_value=False) as registry, \
             patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
             patch.object(flow,'excluded_trackers',return_value=[]):
            entry.options={'desired_person_count':3}
            controller.changed()
            self.assertEqual(entry_settings(entry.data,entry.options)['person_count'],4)
            controller.commit()
            hass.config_entries.async_schedule_reload.assert_called_once_with('stage')
            self.assertEqual(entry.options['person_count'],3)
            entry.options['desired_person_count']=2
            controller.changed()
            self.assertEqual(entry.options['person_count'],2)
            self.assertEqual(registry.call_count,2)
            hass.config_entries.async_schedule_reload.assert_called_once_with('stage')

    async def test_unload_suspends_timer_and_failed_unload_resumes(self):
        flow,_,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        with patch('tile_test.slots.sync_source_controls'), \
             patch('tile_test.slots.sync_slot_registry') as registry, \
             patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
             patch.object(flow,'excluded_trackers',return_value=[]):
            entry.options={'desired_person_count':3,'tracker_3':'person.c'}
            controller.changed()
            timer=controller.timer
            controller.close()
            timer.cancel.assert_called_once()
            self.assertTrue(controller.changed())
            controller.commit()
            registry.assert_not_called()
            controller.resume()
            self.assertFalse(controller.closed)
            self.assertIsNotNone(controller.timer)
            self.assertEqual(hass.loop.call_later.call_count,2)

    async def test_staged_replacement_disables_old_slot_controls(self):
        from tile_test.slots import slot_controls_current
        controller,hass,entry,c=self.make_controller()
        self.assertTrue(slot_controls_current(c,0))
        entry.options={'desired_person_count':4,'tracker_1':'zone.destination'}
        self.assertFalse(slot_controls_current(c,0))
        self.assertTrue(slot_controls_current(c,1))
        entry.options={'desired_person_count':2,'tracker_1':'person.a'}
        self.assertTrue(slot_controls_current(c,0))

    async def test_pending_refresh_does_not_run_routing(self):
        from unittest.mock import AsyncMock
        from test_mode_switches import init_modes
        from test_zone_sources import ZoneRuntime
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            init_modes(c,2)
            c.person_count=2
            c.slot_configuration=types.SimpleNamespace(pending_data=lambda:{'status':'waiting_for_sources','route_available':False})
            c._refresh_locked=AsyncMock(side_effect=AssertionError('routing while selecting sources'))
            self.assertEqual((await c._async_update_data())['status'],'waiting_for_sources')
            c._refresh_locked.assert_not_awaited()

    def test_setup_controls_hidden_without_disabled_changes(self):
        from tile_test.slots import sync_source_controls
        entry=types.SimpleNamespace(entry_id='e')
        records=[types.SimpleNamespace(unique_id=f'e_source_{i}',entity_id=f'select.test_{i}',platform='meetup',
                                       hidden_by=None if i<=2 else 'integration',disabled_by=None)
                 for i in range(1,5)]
        records[1].hidden_by='user'
        registry=Mock()
        def update(eid,**kw):
            item=next(r for r in records if r.entity_id==eid)
            self.assertNotIn('disabled_by',kw)
            item.hidden_by=kw['hidden_by']
        registry.async_update_entity.side_effect=update
        er=types.ModuleType('homeassistant.helpers.entity_registry')
        er.RegistryEntryHider=types.SimpleNamespace(INTEGRATION='integration')
        er.async_get=lambda hass:registry
        er.async_entries_for_config_entry=lambda reg,eid:records
        helpers=types.ModuleType('homeassistant.helpers')
        helpers.entity_registry=er
        with patch.dict(sys.modules,{'homeassistant.helpers':helpers,'homeassistant.helpers.entity_registry':er}):
            sync_source_controls(None,entry,3)
            self.assertEqual([r.hidden_by for r in records],[None,'user',None,'integration'])
            sync_source_controls(None,entry,4)
            self.assertEqual([r.hidden_by for r in records],[None,'user',None,None])
            sync_source_controls(None,entry,2)
            self.assertEqual([r.hidden_by for r in records],[None,'user','integration','integration'])
