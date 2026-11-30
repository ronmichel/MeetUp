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
            self.assertTrue(all(not s._attr_entity_registry_visible_default for s in speeds[2:]))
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
    def test_visibility_never_changes_disabled_state(self):
        entry=types.SimpleNamespace(entry_id='e',data={'person_count':2},options={})
        registry=Mock()
        records=[]
        for i in range(1,5):
            for prefix in SLOT_KEYS:
                disabled='integration' if prefix=='departure' else None
                if i==2 and prefix=='route':disabled='user'
                records.append(types.SimpleNamespace(unique_id=f'e_{prefix}_{i}',entity_id=f'sensor.test_{prefix}_{i}',
                             platform='meetup',disabled_by=disabled,hidden_by='integration' if i>2 else None))
        by_id={r.entity_id:r for r in records}
        before={r.entity_id:r.disabled_by for r in records}
        def update(eid,**kw):
            self.assertEqual(set(kw),{'hidden_by'})
            by_id[eid].hidden_by=kw['hidden_by']
        registry.async_update_entity.side_effect=update
        er=types.ModuleType('homeassistant.helpers.entity_registry')
        er.RegistryEntryHider=types.SimpleNamespace(INTEGRATION='integration')
        er.async_get=lambda hass:registry
        er.async_entries_for_config_entry=lambda reg,eid:records
        helpers=types.ModuleType('homeassistant.helpers');helpers.entity_registry=er
        with patch.dict(sys.modules,{'homeassistant.helpers':helpers,'homeassistant.helpers.entity_registry':er}):
            sync_slot_registry(None,entry,2,desired=4)
            self.assertIsNone(by_id['sensor.test_source_4'].hidden_by)
            self.assertEqual(by_id['sensor.test_route_4'].hidden_by,'integration')
            sync_slot_registry(None,entry,4,desired=4)
            self.assertTrue(all(r.hidden_by is None for r in records))
            by_id['sensor.test_route_2'].hidden_by='user'
            sync_slot_registry(None,entry,2,desired=2)
            self.assertEqual(by_id['sensor.test_route_2'].hidden_by,'user')
            self.assertTrue(all(r.hidden_by=='integration' for r in records if r.unique_id.endswith(('_3','_4'))))
            self.assertEqual({r.entity_id:r.disabled_by for r in records},before)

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
        settings=entry_settings(entry.data,entry.options)
        c=types.SimpleNamespace(person_count=2,trackers=['person.a','person.b'],settings=settings,
                                _configured_settings=dict(settings),_mode_changed=Mock(),async_update_listeners=Mock(),
                                pending_mode_data=lambda:{'status':'initializing','mode_change_pending':True})
        def apply(settings,entry):
            c.person_count=settings['person_count'];c.trackers=configured_trackers(settings)
            c._configured_settings=dict(settings);c.settings=dict(settings)
        c.apply_slot_configuration=Mock(side_effect=apply)
        hass=types.SimpleNamespace(loop=Mock(),config_entries=types.SimpleNamespace(
            async_update_entry=lambda e,**kw:setattr(e,'options',kw['options']),
            async_schedule_reload=Mock()))
        controller=SlotConfiguration(hass,entry,c)
        c.slot_configuration=controller
        return controller,hass,entry,c

    async def test_empty_slots_no_reload_and_only_final_count_committed(self):
        flow,sensor,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        with patch('tile_test.slots.sync_slot_registry') as registry, \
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
            self.assertFalse(controller.apply_ready())
            entry.options={**entry.options,'draft_tracker_3':'person.c'}
            controller.changed()
            self.assertEqual(controller.pending_data()['unassigned_source_slots'],[4])
            c.data={'travel_seconds':100,'route_available':True,'latitude':47.,'longitude':11.}
            ui_entry=types.SimpleNamespace(entry_id='stage',title='MeetUp')
            self.assertIsNone(sensor.MeetingTime(c,ui_entry).native_value)
            self.assertEqual(sensor.MeetingStatus(c,ui_entry).native_value,'waiting_for_sources')
            entry.options['draft_tracker_4']='person.d'
            controller.changed()
            generation=controller.generation
            hass.loop.call_later.assert_called_once_with(.5,controller.commit,generation)
            controller.changed()
            controller.commit(generation)
            self.assertEqual(c.person_count,2)
            self.assertEqual(entry_settings(entry.data,entry.options)['person_count'],2)
            self.assertTrue(controller.apply_ready())
            self.assertEqual(c.person_count,4)
            self.assertEqual(configured_trackers(entry_settings(entry.data,entry.options)),['person.a','person.b','person.c','person.d'])
            self.assertIsNone(controller.pending_data())
            self.assertFalse(controller.apply_ready())
            c.apply_slot_configuration.assert_called_once()
            hass.config_entries.async_schedule_reload.assert_not_called()
            registry.assert_any_call(hass,entry,4,desired=4)

    async def test_superseded_timer_and_restart_keep_applied_sources(self):
        flow,_,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        with patch('tile_test.slots.sync_slot_registry'), \
             patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
             patch.object(flow,'excluded_trackers',return_value=[]):
            entry.options={'desired_person_count':3,'draft_tracker_3':'person.c'}
            controller.changed()
            old=controller.generation
            entry.options['desired_person_count']=4
            entry.options['draft_tracker_1']='person.x'
            controller.changed()
            controller.commit(old)
            self.assertFalse(controller.apply_ready())
            self.assertEqual(configured_trackers(entry_settings(entry.data,entry.options)),['person.a','person.b'])
            controller.close()
            restarted=SlotConfiguration(hass,entry,c)
            self.assertTrue(restarted.changed())
            self.assertEqual(restarted.pending_data()['unassigned_source_slots'],[4])
            self.assertEqual(c.person_count,2)

    async def test_validation_failure_recovers_without_edit(self):
        flow,_,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        with patch('tile_test.slots.sync_slot_registry'), \
             patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
             patch.object(flow,'excluded_trackers',return_value=[]) as excluded:
            entry.options={'desired_person_count':3,'draft_tracker_3':'person.c'}
            controller.changed()
            excluded.return_value=['person.c']
            controller.commit(controller.generation)
            self.assertEqual(controller.pending_data()['status'],'configuration_invalid')
            self.assertEqual(controller.pending_data()['configuration_error'],'self_tracking')
            self.assertIn('cannot be coordinate sources',controller.pending_data()['reason'])
            self.assertFalse(controller.apply_ready())
            excluded.return_value=[]
            controller.changed(revalidate=True)
            controller.commit(controller.generation)
            self.assertTrue(controller.apply_ready())
            self.assertEqual(c.person_count,3)

    async def test_initial_and_cleared_sources_wait_for_selection(self):
        flow,_,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        with patch('tile_test.slots.sync_slot_registry'), \
             patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
             patch.object(flow,'excluded_trackers',return_value=[]):
            entry.options={'draft_tracker_2':''}
            self.assertTrue(controller.changed())
            self.assertEqual(controller.pending_data()['status'],'waiting_for_sources')
            self.assertEqual(controller.pending_data()['unassigned_source_slots'],[2])
            self.assertFalse(controller.apply_ready())
            entry.options['draft_tracker_2']='person.x'
            controller.changed()
            self.assertTrue(controller.apply_ready())
            self.assertEqual(c.trackers,['person.a','person.x'])
            hass.config_entries.async_schedule_reload.assert_not_called()

    async def test_real_runtime_resize_preserves_graph_and_modes(self):
        from test_hot_sources_0330 import HotSourceRuntime
        from test_zone_sources import state
        from test_proximity import BASE
        from unittest.mock import AsyncMock
        flow,_,_=load_ui()
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            data=entry_settings(HotSourceRuntime().configured(c),{})
            c.settings.update(data);c._configured_settings=dict(data)
            # Build the real walking graph before selecting a car profile.
            await c._async_update_data()
            c.set_travel_mode(1,'taxi')
            c.set_traffic(1,True)
            c.hass.states['person.d']=state(east(500))
            entry=types.SimpleNamespace(entry_id='runtime',data=data,options={'mode_4':'stationary','traffic_4':True})
            hass=types.SimpleNamespace(loop=Mock(),config_entries=types.SimpleNamespace(
                async_update_entry=lambda e,**kw:setattr(e,'options',kw['options']),async_schedule_reload=Mock()))
            controller=SlotConfiguration(hass,entry,c);c.slot_configuration=controller
            graph=c.graph;disk=c.tile_disk;profiles=c._profiles_cache
            self.assertIsNotNone(graph)
            async def snapshot():
                return {'count':c.person_count,'modes':c.requested_modes(),'traffic':c.requested_traffic()}
            c._refresh_locked=AsyncMock(side_effect=snapshot)
            with patch('tile_test.slots.sync_slot_registry'), \
                 patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
                 patch.object(flow,'excluded_trackers',return_value=[]):
                entry.options.update(desired_person_count=4,draft_tracker_4='person.d')
                controller.changed()
                controller.commit(controller.generation)
                result=await c._async_update_data()
                self.assertEqual(result['count'],4)
                self.assertEqual(result['modes'],('stationary','car','walking','stationary'))
                self.assertTrue(result['traffic'][1])
                self.assertIs(c.graph,graph);self.assertIs(c.tile_disk,disk);self.assertIs(c._profiles_cache,profiles)
                entry.options['desired_person_count']=2
                controller.changed();controller.commit(controller.generation)
                result=await c._async_update_data()
                self.assertEqual(result['count'],2)
                self.assertEqual(len(c.car_modes),2)
                self.assertIs(c.graph,graph)
                hass.config_entries.async_schedule_reload.assert_not_called()

    async def test_pending_refresh_does_not_run_routing(self):
        from unittest.mock import AsyncMock
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            c.slot_configuration=types.SimpleNamespace(pending_data=lambda:{'status':'waiting_for_sources','route_available':False})
            c._refresh_locked=AsyncMock(side_effect=AssertionError('routing while selecting sources'))
            self.assertEqual((await c._async_update_data())['status'],'waiting_for_sources')
            c._refresh_locked.assert_not_awaited()


    async def test_inflight_worker_sees_old_dimension_until_lock_release(self):
        import asyncio
        from test_hot_sources_0330 import HotSourceRuntime
        from test_zone_sources import state
        flow,_,_=load_ui()
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            data=entry_settings(HotSourceRuntime().configured(c),{})
            c.settings.update(data);c._configured_settings=dict(data)
            await c._async_update_data()
            self.assertIsNotNone(c.graph)
            graph=c.graph
            # Offline fixtures bypass __init__; production initializes this
            # array before entity setup.
            c.traffic_modes=[False]*c.person_count
            c.hass.states['person.d']=state(east(500))
            entry=types.SimpleNamespace(entry_id='worker',data=data,options={})
            hass=types.SimpleNamespace(loop=Mock(),config_entries=types.SimpleNamespace(
                async_update_entry=lambda e,**kw:setattr(e,'options',kw['options']),async_schedule_reload=Mock()))
            controller=SlotConfiguration(hass,entry,c);c.slot_configuration=controller
            entered=asyncio.Event();release=asyncio.Event()
            original=c._calculate
            async def blocked():
                result=await original()
                entered.set()
                await release.wait()
                self.assertEqual(c.person_count,3)
                self.assertEqual(len(c.requested_modes()),3)
                self.assertTrue(c.search_cancel_probe()())
                return result
            c._calculate=blocked
            with patch('tile_test.slots.sync_slot_registry'), \
                 patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
                 patch.object(flow,'excluded_trackers',return_value=[]):
                controller.changed()
                old_task=asyncio.create_task(c._async_update_data())
                await asyncio.wait_for(entered.wait(),3.)
                entry.options.update(desired_person_count=4,draft_tracker_4='person.d')
                controller.changed()
                controller.commit(controller.generation)
                self.assertEqual(c.person_count,3)
                self.assertEqual(entry_settings(entry.data,entry.options)['person_count'],3)
                release.set()
                old_result=await old_task
                self.assertFalse(old_result['route_available'])
                self.assertNotIn('latitude',old_result)
                c._calculate=original
                new=await c._async_update_data()
                self.assertEqual(c.person_count,4)
                self.assertEqual(new['person_count'],4)
                self.assertEqual(len(new['individual_seconds']),4)
                self.assertIs(c.graph,graph)
                hass.config_entries.async_schedule_reload.assert_not_called()

    async def test_randomized_draft_edits_never_commit_incomplete_generation(self):
        import random
        flow,_,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        rng=random.Random(420)
        with patch('tile_test.slots.sync_slot_registry'), \
             patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
             patch.object(flow,'excluded_trackers',return_value=[]):
            controller.changed()
            for _ in range(500):
                old=controller.generation
                event=rng.randrange(4)
                if event==0:entry.options['desired_person_count']=rng.randint(2,4)
                elif event==1:
                    i=rng.randint(1,4)
                    entry.options[f'draft_tracker_{i}']=rng.choice(('',f'person.p{i}'))
                elif event==2:
                    controller.commit(old)
                    controller.apply_ready()
                else:
                    controller.commit(old-1)
                controller.changed()
                applied=entry_settings(entry.data,entry.options)
                ids=configured_trackers(applied)
                self.assertEqual(len(ids),len(set(ids)))
                self.assertTrue(all(ids))
                self.assertEqual(c.person_count,applied['person_count'])
                self.assertEqual(c.trackers,ids)
            hass.config_entries.async_schedule_reload.assert_not_called()


class CatalogTests(unittest.TestCase):
    def test_one_catalog_scan_for_multiple_entries_and_gps_updates(self):
        from tile_test.slots import SourceCatalog
        flow,_,_=load_ui()
        state=types.SimpleNamespace(entity_id='person.a',attributes={'source':'device_tracker.a','latitude':47.})
        other=types.SimpleNamespace(entity_id='person.a',attributes={'source':'device_tracker.a','latitude':48.})
        hass=types.SimpleNamespace(loop=Mock(),states=types.SimpleNamespace(async_all=Mock(return_value=[state])))
        catalog=SourceCatalog(hass)
        first=Mock();second=Mock();catalog.listeners.update((first,second))
        with patch.dict(sys.modules,{'tile_test.config_flow':flow}),patch.object(flow,'excluded_trackers',return_value=[]) as excluded:
            original=catalog.snapshot()
            self.assertIs(catalog.snapshot(),original)
            self.assertEqual(hass.states.async_all.call_count,3)
            self.assertFalse(catalog.relevant_state({'entity_id':'person.a','old_state':state,'new_state':other}))
            self.assertFalse(catalog.relevant_registry({'entity_id':'device_tracker.meetup','action':'update','changes':{'hidden_by':None}}))
            other.attributes['source']='device_tracker.b'
            self.assertTrue(catalog.relevant_state({'entity_id':'person.a','old_state':state,'new_state':other}))
            catalog.invalidate();catalog.invalidate()
            hass.loop.call_soon.assert_called_once_with(catalog.publish)
            catalog.publish()
            first.assert_called_once();second.assert_called_once()
            self.assertIsNot(catalog.snapshot(),original)
            self.assertEqual(excluded.call_count,2)
            self.assertEqual(hass.states.async_all.call_count,6)
            catalog.invalidate();handle=catalog.handle
            catalog.close();handle.cancel.assert_called_once()

    def test_optional_timestamp_visibility_does_not_schedule_native_reload(self):
        from tile_test.slots import SourceCatalog
        self.assertFalse(SourceCatalog.relevant_registry({'entity_id':'sensor.meetup_departure_time_4','action':'update','changes':{'hidden_by':None}}))


class DraftControlRegression(unittest.IsolatedAsyncioTestCase):
    make_controller=StagedLifecycle.make_controller
    async def test_stale_controls_and_continuous_status(self):
        from tile_test.slots import slot_controls_current
        flow,sensor,_=load_ui()
        controller,hass,entry,c=self.make_controller()
        ui_entry=types.SimpleNamespace(entry_id='stage',title='MeetUp')
        status=sensor.MeetingStatus(c,ui_entry)
        with patch('tile_test.slots.sync_slot_registry'), \
             patch.dict(sys.modules,{'tile_test.config_flow':flow}), \
             patch.object(flow,'excluded_trackers',return_value=[]):
            controller.changed()
            entry.options.update(desired_person_count=4,draft_tracker_1='zone.new')
            controller.changed()
            self.assertFalse(slot_controls_current(c,0))
            self.assertTrue(slot_controls_current(c,1))
            self.assertFalse(slot_controls_current(c,2))
            entry.options.update(desired_person_count=2,draft_tracker_1='person.new')
            controller.changed()
            self.assertIsNotNone(controller.ready)
            self.assertTrue(slot_controls_current(c,0))
            self.assertEqual(status.native_value,'initializing')
            self.assertTrue(controller.apply_ready())
            self.assertEqual(status.native_value,'initializing')
            self.assertTrue(slot_controls_current(c,0))
            self.assertEqual(c.trackers[0],'person.new')
            c.data={'status':'optimal_model','route_available':True}
            self.assertEqual(status.native_value,'optimal_model')
            entry.options['draft_tracker_1']=''
            controller.changed()
            self.assertFalse(slot_controls_current(c,0))
            self.assertTrue(slot_controls_current(c,1))
            self.assertEqual(status.native_value,'waiting_for_sources')


    async def test_empty_speed_and_zone_controls(self):
        mod=load_number()
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            entry=types.SimpleNamespace(entry_id='z',title='MeetUp',data=c.settings,options={},runtime_data=c)
            c.hass.states['zone.example'].attributes['friendly_name']='Destination'
            speed=mod.WalkingSpeed(c,entry,0)
            self.assertFalse(speed.available)
            c.trackers[0]=''
            self.assertFalse(speed.available)
            c.trackers[0]='person.a'
            self.assertTrue(speed.available)

    def test_flat_text_fields_report_own_errors(self):
        flow,_,_=load_ui()
        base={'person_count':2,'tracker_1':'person.a','tracker_2':'person.b','endpoint':'https://example.org/api'}
        for key,value,error in (
            ('overpass_fallbacks','not-an-endpoint','invalid_endpoint'),
            ('pbf_path','bad.txt','invalid_pbf_path'),
            ('pbf_index_dir','../bad','invalid_pbf_path'),
            ('traffic_api_key','bad key','invalid_traffic'),
            ('traffic_strategy','bad','invalid_traffic'),
            ('traffic_refresh_stationary','bad','invalid_traffic')):
            with self.subTest(key=key):
                self.assertEqual(flow.validate({**base,key:value}),{key:error})


    def test_catalog_start_failure_unsubscribes_partial_listener(self):
        from tile_test.slots import SourceCatalog
        unsubscribe=Mock()
        core=types.ModuleType('homeassistant.core')
        core.callback=lambda f:f
        hass=types.SimpleNamespace(bus=types.SimpleNamespace(async_listen=Mock(side_effect=[unsubscribe,RuntimeError('second listener failed')])))
        catalog=SourceCatalog(hass)
        with patch.dict(sys.modules,{'homeassistant.core':core}):
            with self.assertRaises(RuntimeError):catalog.start()
        unsubscribe.assert_called_once()
        self.assertEqual(catalog.unsubscribe,[])
