"""Dynamic source slots: no reload, no superseded publication."""
import asyncio
import importlib
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch

from test_zone_sources import ZoneRuntime, state
from test_proximity import BASE, east
from test_second_audit import load_ui


class HotSourceRuntime(unittest.IsolatedAsyncioTestCase):
    def configured(self,c):
        c.person_count=len(c.trackers)
        c._configured_settings=dict(c.settings)
        c._pending_source_settings=None
        c._source_unsubscribe=None
        return dict(c.settings)

    async def test_zone_person_tracker_change_same_coordinator(self):
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            settings=self.configured(c)
            first=await c._async_update_data()
            graph=c.graph;disk=c.tile_disk;client=c.traffic_client if hasattr(c,'traffic_client') else None
            c.hass.states['zone.new']=state(east(200),zone=True)
            self.assertTrue(c.request_source_settings({**settings,'tracker_1':'zone.new'}))
            self.assertEqual(c.trackers[0],'zone.example')
            self.assertEqual(c.requested_trackers()[0],'zone.new')
            second=await c._async_update_data()
            self.assertEqual((second['latitude'],second['longitude']),east(200))
            self.assertIs(c.graph,graph);self.assertIs(c.tile_disk,disk)
            self.assertIs(getattr(c,'traffic_client',None),client)
            self.assertNotEqual(first['travel_seconds'],second['travel_seconds'])
            c.hass.states['device_tracker.new']=state(east(500))
            self.assertTrue(c.request_source_settings({**settings,'tracker_1':'device_tracker.new','speed_1':6.}))
            third=await c._async_update_data()
            self.assertEqual(c.trackers[0],'device_tracker.new')
            self.assertFalse(third['fixed_target'])
            self.assertEqual(third['speeds_kmh'][0],6.)
            self.assertIs(c.tile_disk,disk)
            self.assertFalse(c.request_source_settings({**settings,'max_area':123}))

    async def test_pbf_window_hints_reset_only_when_source_identity_changes(self):
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            settings=self.configured(c)
            await c._async_update_data()
            graph=c.graph;disk=c.tile_disk;profiles=c._profiles_cache
            anchor=tuple(c.last_points)
            c._local_window_anchor=anchor
            c._local_window_peak_span=10000.
            self.assertTrue(c.request_source_settings({**settings,'speed_2':6.}))
            c.apply_source_settings()
            self.assertIs(c._local_window_anchor,anchor)
            self.assertEqual(c._local_window_peak_span,10000.)
            self.assertTrue(c.request_source_settings({**settings,'tracker_1':'zone.new'}))
            c.apply_source_settings()
            self.assertIsNone(c._local_window_anchor)
            self.assertIsNone(c._local_window_peak_span)
            self.assertIs(c.graph,graph)
            self.assertIs(c.tile_disk,disk)
            self.assertIs(c._profiles_cache,profiles)

    async def test_superseded_source_snapshot_never_published(self):
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            settings=self.configured(c)
            await c._async_update_data()
            c.hass.states['zone.new']=state(east(200),zone=True)
            started=asyncio.Event();release=asyncio.Event()
            old_calc=c._calculate
            async def blocked():
                result=await old_calc()
                started.set()
                await release.wait()
                self.assertEqual(c.trackers[0],'zone.example')
                self.assertTrue(c.search_cancel_probe()())
                return result
            c._calculate=blocked
            task=asyncio.create_task(c._async_update_data())
            await started.wait()
            c.request_source_settings({**settings,'tracker_1':'zone.new'})
            release.set()
            old=await task
            self.assertFalse(old['route_available'])
            self.assertNotIn('latitude',old)
            self.assertEqual(old['trackers'][0],'zone.new')
            c._calculate=old_calc
            new=await c._async_update_data()
            self.assertEqual((new['latitude'],new['longitude']),east(200))

    async def test_unassigned_and_rebind(self):
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            settings=self.configured(c)
            c._mode_started=True
            c._queue_mode_refresh=lambda:None
            subscriptions=[];removed=[]
            def subscribe(hass,ids,callback):
                subscriptions.append(tuple(ids))
                return lambda:removed.append(tuple(ids))
            with patch.dict(type(c)._bind_sources.__globals__,{'async_track_state_change_event':subscribe}):
                c._bind_sources()
                c.request_source_settings({**settings,'tracker_1':''})
                data=await c._async_update_data()
                self.assertEqual(data['status'],'waiting_for_sources')
                self.assertEqual(data['unassigned_source_slots'],[1])
                self.assertFalse(data['route_available'])
                self.assertEqual(subscriptions[-1],('person.a','person.b'))
                self.assertEqual(len(removed),1)
                c.stop_sources()
                self.assertEqual(len(removed),2)


class NativeSourceSelectTests(unittest.IsolatedAsyncioTestCase):
    async def test_select_persists_slot_and_rejects_duplicates(self):
        flow,sensor,_=load_ui()
        entity=types.ModuleType('tile_test.entity')
        entity.MeetingEntity=sensor.MeetingEntity
        select=types.ModuleType('homeassistant.components.select')
        select.SelectEntity=type('SelectEntity',(),{})
        exc=types.ModuleType('homeassistant.exceptions')
        exc.HomeAssistantError=type('HomeAssistantError',(Exception,),{})
        event=types.ModuleType('homeassistant.helpers.event')
        event.async_track_state_added_domain=event.async_track_state_removed_domain=lambda *args:lambda:None
        restore=types.ModuleType('homeassistant.helpers.restore_state')
        restore.RestoreEntity=type('RestoreEntity',(),{})
        restore.ExtraStoredData=type('ExtraStoredData',(),{})
        core=types.ModuleType('homeassistant.core');core.callback=lambda f:f
        with patch.dict(sys.modules,{'tile_test.entity':entity,'tile_test.sensor':sensor,'tile_test.config_flow':flow,
                                     'homeassistant.components.select':select,'homeassistant.exceptions':exc,
                                     'homeassistant.helpers.event':event,'homeassistant.core':core,
                                      'homeassistant.helpers.restore_state':restore}):
            mod=importlib.import_module('tile_test.select')
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            c.person_count=3;c._pending_source_settings=None
            entry=types.SimpleNamespace(entry_id='test',title='MeetUp',runtime_data=c,data=dict(c.settings),options={})
            c._configured_settings=mod.entry_settings(entry.data,entry.options)
            sources={'zone.example','zone.new','person.a','person.b','device_tracker.new','device_tracker.meetup'}
            states=types.SimpleNamespace(async_all=lambda domain:[types.SimpleNamespace(entity_id=x) for x in sources if x.startswith(domain+'.')])
            def update(e,**kwargs):
                e.options=kwargs['options']
                # Simulate the registered config-entry update listener.
                c.request_source_settings(mod.entry_settings(e.data,e.options))
            hass=types.SimpleNamespace(states=states,config_entries=types.SimpleNamespace(async_update_entry=update))
            entities=[]
            with patch.object(mod,'source_name',side_effect=lambda c,i:c.requested_trackers()[i] if i<len(c.requested_trackers()) else str(i+1)):
                await mod.async_setup_entry(hass,entry,entities.extend)
            self.assertEqual(len(entities),8)
            self.assertFalse(entities[3].available)
            self.assertFalse(entities[7].available)
            self.assertTrue(entities[3]._attr_entity_registry_enabled_default)
            self.assertFalse(entities[3]._attr_entity_registry_visible_default)
            for item in entities: item.hass=hass
            with patch.object(mod,'excluded_trackers',return_value=['device_tracker.meetup']),patch.object(mod,'source_name',side_effect=lambda c,i:c.requested_trackers()[i]):
                source=entities[0]
                self.assertEqual(source._attr_unique_id,'test_source_1')
                self.assertEqual(source.entity_id,'select.meetup_coordinate_source_1')
                self.assertNotIn('person.a',source.options)
                self.assertNotIn('device_tracker.meetup',source.options)
                await source.async_select_option('zone.new')
                self.assertEqual(entry.options['tracker_1'],'zone.new')
                self.assertEqual(source.current_option,'zone.new')
                with self.assertRaises(exc.HomeAssistantError): await source.async_select_option('person.a')
                await source.async_select_option('device_tracker.new')
                self.assertEqual(source.current_option,'device_tracker.new')
                await source.async_select_option(mod.UNASSIGNED)
                self.assertEqual(source.current_option,mod.UNASSIGNED)
                self.assertEqual(source._attr_unique_id,'test_source_1')
                self.assertFalse(entities[4].available)
                # A mode selection must publish exactly one transition:
                # no intermediate strict car route when selecting Taxi.
                mode=entities[4]
                self.assertEqual(mode.entity_id,'select.meetup_travel_mode_1')
                await source.async_select_option('device_tracker.new')
                self.assertTrue(mode.available)
                self.assertEqual(mode.options,['stationary','walking','car','taxi'])
                for option,expected,mixed in (('taxi','car',True),('car','car',False),
                        ('stationary','stationary',False),('walking','walking',False),('taxi','car',True)):
                    before=c._mode_generation
                    await mode.async_select_option(option)
                    self.assertEqual(c._mode_generation,before+1)
                    self.assertEqual(mode.current_option,option)
                    self.assertEqual(c.requested_modes()[0],expected)
                    self.assertEqual(c.requested_mixed_routing()[0],mixed)
                    await mode.async_select_option(option)
                    self.assertEqual(c._mode_generation,before+1)
                c.set_traffic(0,True)
                await source.async_select_option('zone.new')
                self.assertEqual(mode.options,['stationary'])
                self.assertEqual(mode.current_option,'stationary')
                self.assertEqual(mode.extra_restore_state_data.as_dict(),{'preference':'taxi'})
                with self.assertRaises(exc.HomeAssistantError):await mode.async_select_option('car')
                await mode.async_select_option('stationary')
                await source.async_select_option('device_tracker.new')
                self.assertEqual(mode.current_option,'taxi')
                self.assertTrue(c.requested_traffic()[0])
                # Simulate fresh select restoration before/after traffic.
                c._explicit_modes.clear()
                c.set_travel_mode(0,'walking',restore=True)
                c.set_travel_mode(0,'taxi',restore=True)
                self.assertTrue(c.requested_traffic()[0])
                await mode.async_select_option('car')
                c.set_travel_mode(0,'taxi',restore=True)
                self.assertEqual(mode.current_option,'car')


class CoordinateMirrorTests(unittest.IsolatedAsyncioTestCase):
    async def test_source_mirror_rebinds_and_ignores_route_threshold(self):
        _,sensor,tracker=load_ui()
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[BASE,east(100),east(200)])
            entry=types.SimpleNamespace(entry_id='mirror',title='MeetUp',runtime_data=c)
            c.hass.states['person.a'].attributes.update(friendly_name='First',entity_picture='/first.png')
            c.hass.states['zone.example'].attributes['friendly_name']='Zone'
            entity=tracker.CoordinateTracker(c,entry,1)
            entity.hass=c.hass
            self.assertEqual(entity.entity_id,'device_tracker.meetup_coordinate_source_2')
            self.assertEqual(entity._attr_translation_placeholders,{'tracker':'First'})
            self.assertEqual(entity.entity_picture,'/first.png')
            self.assertTrue(entity.available)
            self.assertEqual((entity.latitude,entity.longitude),east(100))
            self.assertEqual(entity.location_accuracy,5)
            first_unsub=Mock();second_unsub=Mock()
            event=types.ModuleType('homeassistant.helpers.event')
            event.async_track_state_change_event=Mock(side_effect=[first_unsub,second_unsub])
            before=entity.coordinator_state()
            c.hass.states['person.a']=state(east(101))
            c.hass.states['person.a'].attributes.update(friendly_name='First',entity_picture='/new.png')
            self.assertNotEqual(entity.coordinator_state(),before)
            self.assertEqual((entity.latitude,entity.longitude),east(101))
            with patch.dict(sys.modules,{'homeassistant.helpers.event':event}), \
                 patch.object(entity,'_handle_coordinator_update') as publish:
                entity._sync_source()
                entity._source_changed(None)
                self.assertEqual(publish.call_count,2)
                c.trackers[1]='zone.example'
                entity._sync_source()
                first_unsub.assert_called_once()
                self.assertEqual(event.async_track_state_change_event.call_args.args[1],['zone.example'])
                self.assertEqual((entity.latitude,entity.longitude),BASE)
                self.assertEqual(entity.location_accuracy,0)
                c.trackers[1]=''
                entity._sync_source()
                second_unsub.assert_called_once()
                self.assertFalse(entity.available)
                self.assertIsNone(entity.latitude)
                self.assertIsNone(entity.longitude)
                self.assertIsNone(entity.entity_picture)
            self.assertEqual(entity.entity_id,'device_tracker.meetup_coordinate_source_2')


class DynamicNames(unittest.TestCase):
    def test_integration_name_updates_but_entity_id_and_user_name_do_not(self):
        _,sensor,_=load_ui()
        c=types.SimpleNamespace(trackers=['person.old','zone.old'],data={})
        entry=types.SimpleNamespace(entry_id='test',title='MeetUp')
        entity=sensor.IndividualTime(c,entry,0)
        entity.entity_id='sensor.meetup_travel_time_old'
        entity.hass=object()
        registry_module=sensor.MeetingEntity.sync_source_name.__globals__['er']
        registry=Mock();registry.async_get.return_value=types.SimpleNamespace(original_name='Travel time person.old',name='My custom name')
        c.trackers[0]='person.new'
        with patch.object(registry_module,'async_get',return_value=registry,create=True),patch.object(type(entity),'name',property(lambda self:'Travel time '+self._attr_translation_placeholders['tracker']),create=True):
            self.assertTrue(entity.sync_source_name())
            self.assertFalse(entity.sync_source_name())
        registry.async_update_entity.assert_called_once_with('sensor.meetup_travel_time_old',original_name='Travel time person.new')
        self.assertEqual(entity._attr_unique_id,'test_person_1')
        self.assertEqual(entity.entity_id,'sensor.meetup_travel_time_old')

class StoredSourcePreferences(unittest.IsolatedAsyncioTestCase):
    async def test_zone_options_roundtrip_preserves_walking_preference(self):
        flow,_,_=load_ui()
        data={'person_count':2,'tracker_1':'zone.example','tracker_2':'person.example',
              'endpoint':'https://example.org/api','speed_1':7.5}
        opts=flow.MeetUpOptionsFlow()
        opts.hass=types.SimpleNamespace(config_entries=types.SimpleNamespace(async_entries=lambda domain:[]));opts.config_entry=types.SimpleNamespace(entry_id='self',data=data,options={})
        opts.async_show_form=lambda **kw:kw;opts.async_create_entry=lambda **kw:kw
        with patch.object(flow,'excluded_trackers',return_value=[]),patch.object(flow,'schema',return_value='settings'):
            await opts.async_step_init()
            result=await opts.async_step_init({'endpoint':'https://example.org/api'})
        self.assertNotIn('speed_1',result['data'])
        self.assertEqual(flow.entry_settings(data,result['data'])['speed_1'],7.5)
        self.assertEqual(flow.validate_sources({'tracker_1':'zone.a','tracker_2':'zone.b'},2),{'base':'all_zone_sources'})
        self.assertEqual(flow.validate_sources({'tracker_1':'zone.a','tracker_2':''},2,allow_unassigned=True),{})

    async def test_zone_and_unassigned_restore_mobile_preferences(self):
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            c.restore_mode(0,'car',True)
            c.restore_mode(0,'stationary',False)
            c.set_traffic(0,True,restore=True)
            self.assertEqual(c.requested_modes()[0],'stationary')
            self.assertFalse(c.requested_traffic()[0])
            c.trackers[0]=''
            self.assertEqual(c.requested_modes()[0],'car')
            c.trackers[0]='person.new'
            self.assertEqual(c.requested_modes()[0],'car')
            self.assertTrue(c.requested_traffic()[0])

class SourceShutdownTests(unittest.IsolatedAsyncioTestCase):
    async def test_stop_drains_cancelled_workers_and_prevents_mode_loop(self):
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            c._mode_started=True
            started=asyncio.Event();finished=asyncio.Event();calls=[]
            async def worker():
                try:
                    started.set()
                    await asyncio.Event().wait()
                finally:
                    await asyncio.sleep(0)
                    finished.set()
            c._http_task=asyncio.create_task(worker())
            await started.wait()
            async def refresh():
                calls.append(1)
                c._mode_started=False
                c._mode_generation+=1
            c.async_refresh=refresh
            await c._refresh_modes()
            self.assertEqual(calls,[1])
            await c.async_stop_sources()
            self.assertTrue(finished.is_set())
            self.assertTrue(c._http_task.cancelled())
            generation=c._http_generation
            await c.async_stop_sources()
            self.assertEqual(c._http_generation,generation)
            self.assertEqual(calls,[1])

class BuildCancellationTests(unittest.TestCase):
    def test_graph_builds_and_sensitivity_cancel_before_work(self):
        from tile_test.routing import from_osm
        from tile_test.driving import driving_profile
        from tile_test.uncertainty import estimate, estimate_mixed
        from tile_test.cancellation import SearchSuperseded
        cancel=lambda:True
        for fn,args in ((from_osm,({'elements':[]},)),(driving_profile,({'elements':[]},)),
                        (estimate,(None,None,None,None,None,None,None)),
                        (estimate_mixed,(None,None,None,None,None,None,None,None))):
            with self.subTest(fn=fn.__name__),self.assertRaises(SearchSuperseded):
                fn(*args,cancel=cancel)

class RasterFirstDefaultTests(unittest.IsolatedAsyncioTestCase):
    async def test_configured_default_prefetches_raster_and_keeps_explicit_hybrid(self):
        from tile_test.const import entry_settings
        from test_traffic import FakeClient,Matcher,Run,route,solve_profiles
        from test_traffic_refresh import two_tiles
        settings=entry_settings({'person_count':2},{})
        self.assertEqual(settings['traffic_strategy'],'raster_first')
        self.assertEqual(entry_settings({'person_count':2},{'traffic_strategy':'hybrid'})['traffic_strategy'],'hybrid')
        args,a,b,fs=two_tiles();initial,bounds=solve_profiles(**args)
        client=FakeClient({('vector',a):(fs[0],),('vector',b):(fs[1],)})
        async def execute(fn,*args):return fn(*args)
        await route(client,settings,Run.start(),Matcher(args['profiles']['car']),execute,args,initial,bounds,{0})
        self.assertEqual({t for k,t in client.calls if k=='raster'},{a,b})
        for tile in (a,b):
            self.assertLess(client.calls.index(('raster',tile)),client.calls.index(('vector',tile)))
