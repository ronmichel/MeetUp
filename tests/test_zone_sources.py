"""Fixed HA zone sources: exact targets, lifecycle and UI regression."""
import asyncio
from datetime import datetime, timedelta, timezone
import importlib
import sys
import tempfile
import types
import unittest
from unittest.mock import AsyncMock, patch

import test_tiles as fixtures
from test_second_audit import load_ui
from test_mode_switches import init_modes
from test_stationary import StationaryCoordinatorTests
from test_proximity import BASE, east
from tile_test.const import entry_settings, configured_speeds
from tile_test.proximity import group_positions, anchor_groups
from tile_test.uncertainty import offset_point

NOW=datetime.now(timezone.utc)

def state(point, *, zone=False, stale=False, status=None, radius=25, accuracy=5):
    return types.SimpleNamespace(
        state=status if status is not None else ('0' if zone else 'home'),
        attributes={'latitude':point[0],'longitude':point[1],
                    **({'radius':radius} if zone else {'gps_accuracy':accuracy})},
        last_updated=NOW-timedelta(days=30 if stale else 0))

class ZoneConfiguration(unittest.IsolatedAsyncioTestCase):
    async def test_new_and_reconfigured_sources(self):
        flow,_,_=load_ui()
        data={'person_count':2,'tracker_1':'zone.example','tracker_2':'person.example','endpoint':'https://example.org/api','speed_1':999}
        self.assertEqual(flow.validate(data),{})
        self.assertEqual(data['speed_1'],5.)
        self.assertEqual(configured_speeds(entry_settings(data,{})),(0.,5.))
        self.assertEqual(flow.validate({**data,'tracker_2':'zone.example'}),{'base':'duplicate_trackers'})
        self.assertEqual(flow.validate({**data,'tracker_1':'zone.'}),{'base':'invalid_tracker'})
        self.assertEqual(flow.validate({**data,'tracker_1':'person.new','speed_1':999}),{'speed_1':'invalid_speed'})
        opts=flow.MeetUpOptionsFlow()
        opts.hass=types.SimpleNamespace(config_entries=types.SimpleNamespace(async_entries=lambda domain:[]));opts.config_entry=types.SimpleNamespace(entry_id='self',data=data,options={})
        opts.async_show_form=lambda **kw:kw;opts.async_create_entry=lambda **kw:kw
        with patch.object(flow,'excluded_trackers',return_value=[]),patch.object(flow,'schema',return_value='settings'):
            self.assertEqual((await opts.async_step_init())['step_id'],'init')
            rejected=await opts.async_step_init({'tracker_1':'person.new'})
            self.assertEqual(rejected['errors'],{'base':'invalid_person_count'})
            result=await opts.async_step_init({'endpoint':'https://example.org/api'})
            self.assertEqual(flow.entry_settings(data,result['data'])['tracker_1'],'zone.example')
            self.assertEqual(flow.entry_settings(data,result['data'])['speed_1'],5.)


class ZoneGrouping(unittest.TestCase):
    def test_exact_zone_anchor_never_averaged(self):
        pts=[BASE,east(4),east(300)]
        a=[0.,10.,5.]
        g=group_positions(pts,a,exact={0})
        x=anchor_groups(pts,a,g,[0.,0.,5.],exact={0})
        self.assertEqual(x.points[0],BASE);self.assertEqual(x.accuracy[0],0.)
        close=[BASE,east(4),east(9)]
        x=anchor_groups(close,a,group_positions(close,a,exact={0}),[0.,5.,5.],exact={0})
        self.assertEqual(x.points,(BASE,));self.assertEqual(x.accuracy,(0.,))
        for p in (BASE,east(200)):
            self.assertEqual(offset_point(p,0.,45),p)

    def test_distinct_zones_conflict_even_if_close(self):
        pts=[BASE,east(1)]
        g=group_positions(pts,[0.,0.],exact={0,1})
        self.assertNotEqual(g.mode,'co_located')
        self.assertIsNone(anchor_groups(pts,[0.,0.],g,[0.,0.],exact={0,1}))
        pts=[BASE,BASE]
        g=group_positions(pts,[0.,0.],exact={0,1})
        self.assertEqual(anchor_groups(pts,[0.,0.],g,[0.,0.],exact={0,1}).points,(BASE,))

class ZoneRuntime(unittest.IsolatedAsyncioTestCase):
    def make(self,td,points):
        road=fixtures.CoordinatorTests.road([BASE,east(1000)],[(1,2)])
        c=StationaryCoordinatorTests().make(td,points,(5,5,5),[5]*3,road)
        init_modes(c)
        c.trackers=['zone.example','person.a','person.b']
        c.settings.update(tracker_1='zone.example',tracker_2='person.a',tracker_3='person.b',max_gps_age_seconds=300)
        c.hass.states={t:state(p,zone=i==0,stale=i==0) for i,(t,p) in enumerate(zip(c.trackers,points))}
        c.positions=type(c).positions.__get__(c)
        c.run_number=0
        return c

    async def test_old_zone_no_radius_uncertainty_and_exact_route(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[east(100),east(300),east(400)]
            c=self.make(td,pts)
            self.assertEqual(c.gps_readiness()['gps_ready_count'],3)
            self.assertEqual(c.positions(),pts)
            self.assertEqual(c.gps_accuracy,[0.,5.,5.])
            self.assertEqual(c.gps_metadata()['gps_age_status'],'fresh')
            r=await c._refresh_locked()
            self.assertEqual(r['status'],'optimal_model')
            self.assertTrue(r['fixed_target'])
            self.assertEqual((r['latitude'],r['longitude']),pts[0])
            self.assertEqual(r['individual_seconds'][0],0.)
            self.assertEqual(r['departure_statuses'][0],'stationary')
            self.assertEqual(r['zone_sources'],[1])
            self.assertEqual(r['walking_speeds_kmh'][0],None)
            self.assertEqual(r['meeting_accuracy_m'],0.)
            # A centre edit below the mobile movement threshold is not jitter.
            moved=east(101)
            c.hass.states[c.trackers[0]]=state(moved,zone=True,stale=True)
            r=await c._refresh_locked()
            self.assertEqual((r['latitude'],r['longitude']),moved)
            self.assertEqual(len(c.calls),1)

    async def test_zone_arrival_short_circuits_all_network_and_traffic_work(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE,east(40),east(90)])
            c.set_travel_mode(1,'car')
            c.set_traffic(1,True)
            c.hass.states[c.trackers[0]]=state(BASE,zone=True,radius=100)
            c.search_tiles=AsyncMock(side_effect=AssertionError('arrival must not search'))
            c.load_cache=AsyncMock(side_effect=AssertionError('arrival must not load map'))
            c.check_pbf_version=AsyncMock(side_effect=AssertionError('arrival must not check PBF'))
            for _ in range(2):
                r=await c._refresh_locked()
                self.assertEqual(r['status'],'co_located')
                self.assertTrue(r['zone_arrived'])
                self.assertTrue(r['route_available'])
                self.assertEqual(r['travel_seconds'],0.)
                self.assertEqual(r['individual_seconds'],[0.,0.,0.])
                self.assertEqual(r['individual_m'],[0.,0.,0.])
                self.assertEqual(r['route_geometry'],[[],[],[]])
                self.assertEqual(r['departure_statuses'],['stationary','already_together','already_together'])
                self.assertEqual(r['traffic_status'],'not_required')
                self.assertEqual(r['osm_data_status'],'not_required')
                self.assertFalse(r['search_pending'])
                self.assertNotIn('meeting_timestamp',r)
            c.search_tiles.assert_not_awaited()
            c.load_cache.assert_not_awaited()
            c.check_pbf_version.assert_not_awaited()

    async def test_zone_boundary_crossing_below_movement_threshold(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE,east(40),east(99)])
            c.hass.states[c.trackers[0]]=state(BASE,zone=True,radius=100)
            r=await c._refresh_locked()
            self.assertTrue(r['zone_arrived'])
            self.assertTrue(r['zone_arrival_boundary_uncertain'])
            self.assertIsNone(r['time_uncertainty_seconds'])
            c.hass.states[c.trackers[2]]=state(east(101))
            r=await c._refresh_locked()
            self.assertFalse(r.get('zone_arrived',False))
            self.assertGreater(r['travel_seconds'],0.)
            c.hass.states[c.trackers[2]]=state(east(99))
            r=await c._refresh_locked()
            self.assertTrue(r['zone_arrived'])
            self.assertEqual(r['travel_seconds'],0.)
            c.hass.states[c.trackers[0]]=state(BASE,zone=True,radius=98)
            r=await c._refresh_locked()
            self.assertFalse(r.get('zone_arrived',False))

    async def test_arrival_during_network_search(self):
        from threading import Event
        from tile_test.cancellation import check_cancelled
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE,east(40),east(101)])
            c.hass.states[c.trackers[0]]=state(BASE,zone=True,radius=100)
            c._search_cancel=Event()
            c._mode_generation_snapshot=c._mode_generation
            c.async_request_refresh=AsyncMock()
            tasks=[]
            def schedule(hass,coro,name):
                task=asyncio.create_task(coro);tasks.append(task);return task
            c.config_entry.async_create_background_task=schedule
            async def obsolete(*args,**kwargs):
                key=c.trackers[2];old=c.hass.states[key];new=state(east(99))
                c.hass.states[key]=new
                c._changed(types.SimpleNamespace(data={'entity_id':key,'old_state':old,'new_state':new}))
                self.assertTrue(c._search_cancel.is_set())
                check_cancelled(c.search_cancel_probe())
                self.fail('obsolete network calculation continued')
            c.search_tiles=AsyncMock(side_effect=obsolete)
            r=await c._refresh_locked()
            await asyncio.gather(*tasks)
            self.assertTrue(r['zone_arrived'])
            self.assertEqual(r['travel_seconds'],0.)
            self.assertFalse(r.get('gps_snapshot_superseded'))
            c.search_tiles.assert_awaited_once()

    async def test_single_strict_car_and_zone_no_search(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE,east(40),east(90)])
            init_modes(c,count=2)
            c.trackers=['person.a','zone.example']
            c.settings.update(person_count=2,tracker_1=c.trackers[0],tracker_2=c.trackers[1])
            c.traffic_modes=[False,False]
            c._traffic_explicit=set()
            c.mixed_routing_modes=[False,False]
            c._mixed_routing_explicit=set()
            c.hass.states={c.trackers[0]:state(east(40)),c.trackers[1]:state(BASE,zone=True,radius=100)}
            c.set_travel_mode(0,'car')
            c.set_traffic(0,True)
            c.search_tiles=AsyncMock(side_effect=AssertionError('arrival must not search'))
            c.load_cache=AsyncMock(side_effect=AssertionError('arrival must not load map'))
            r=await c._refresh_locked()
            self.assertEqual(r['travel_modes'],['car','stationary'])
            self.assertEqual(r['traffic_enabled'],[True,False])
            self.assertTrue(r['zone_arrived'])
            self.assertEqual(r['individual_seconds'],[0.,0.])
            self.assertEqual(r['departure_statuses'],['already_together','stationary'])
            self.assertEqual(r['traffic_status'],'not_required')
            self.assertEqual(r['optimality_gap_seconds'],0.)
            self.assertTrue(r['route_available'])
            c.search_tiles.assert_not_awaited()
            c.load_cache.assert_not_awaited()

    async def test_invalid_zone_radius_does_not_claim_arrival(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE,east(40),east(90)])
            for radius in (None,False,-1,float('nan'),float('inf')):
                c.hass.states[c.trackers[0]]=state(BASE,zone=True,radius=radius)
                self.assertIsNone(c.zone_arrival(c.positions(),c.model_speeds()))

    async def test_invalid_zone_and_stale_mobile(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE,east(100),east(200)])
            c.hass.states[c.trackers[0]]=state(BASE,zone=True,status='unavailable')
            self.assertEqual(c.gps_readiness()['gps_missing_sources'],[1])
            r=await c._refresh_locked()
            self.assertEqual(r['status'],'waiting_for_gps');self.assertFalse(r['route_available'])
            c.hass.states[c.trackers[0]]=state(BASE,zone=True,stale=True)
            c.hass.states[c.trackers[1]]=state(east(100),stale=True)
            self.assertEqual(c.gps_readiness()['gps_stale_sources'],[2])
            r=await c._refresh_locked()
            self.assertEqual(r['status'],'waiting_for_gps')

    async def test_zone_modes_immutable_even_with_restored_car(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE,east(100),east(200)])
            for mode,on in [('car',True),('stationary',False)]:
                c.restore_mode(0,mode,on);c.set_mode(0,mode,on)
            c.set_traffic(0,True,restore=True);c.set_traffic(0,True)
            self.assertEqual(c.requested_modes(),('stationary','walking','walking'))
            self.assertEqual(c.requested_traffic(),(False,False,False))
            self.assertEqual(c.model_speeds()[0],0.)
            self.assertEqual(c._mode_generation,0)
            c.set_mode(1,'car',True)
            self.assertEqual(c.requested_modes(),('stationary','car','walking'))

    async def test_zone_centre_changes_during_both_attempts_no_old_target(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[east(100),east(300),east(400)])
            calculate=c._calculate
            count=0
            async def move():
                nonlocal count
                data=await calculate()
                count+=1
                c.hass.states[c.trackers[0]]=state(east(100+count),zone=True)
                return data
            c._calculate=move
            r=await c._refresh_locked()
            self.assertEqual(count,2)
            self.assertFalse(r['route_available'])
            self.assertNotIn('latitude',r)

    async def test_zone_occupancy_does_not_trigger_routing_but_edit_does(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[east(100),east(300),east(400)])
            c.data=await c._refresh_locked()
            c.async_request_refresh=AsyncMock()
            pending=[]
            def schedule(hass,coro,name):
                task=asyncio.create_task(coro);pending.append(task);return task
            c.config_entry.async_create_background_task=schedule
            key=c.trackers[0];old=c.hass.states[key]
            occupied=state(east(100),zone=True,status='7')
            c.hass.states[key]=occupied
            c._changed(types.SimpleNamespace(data={'entity_id':key,'old_state':old,'new_state':occupied}))
            self.assertFalse(pending)
            moved=state(east(101),zone=True,status='7')
            c.hass.states[key]=moved
            c._changed(types.SimpleNamespace(data={'entity_id':key,'old_state':occupied,'new_state':moved}))
            await asyncio.gather(*pending)
            c.async_request_refresh.assert_awaited_once()


class ZoneSwitchUI(unittest.IsolatedAsyncioTestCase):
    async def test_switch_entities_unavailable_and_calls_cannot_change_zone(self):
        _,sensor,_=load_ui()
        entity=types.ModuleType('tile_test.entity')
        entity.MeetingEntity=sensor.MeetingEntity
        switch=types.ModuleType('homeassistant.components.switch')
        restore=types.ModuleType('homeassistant.helpers.restore_state')
        switch.SwitchEntity=type('SwitchEntity',(),{})
        restore.RestoreEntity=type('RestoreEntity',(),{})
        restore.ExtraStoredData=type('ExtraStoredData',(),{})
        with patch.dict(sys.modules,{'homeassistant.components.switch':switch,
                                     'homeassistant.helpers.restore_state':restore,
                                     'tile_test.entity':entity,'tile_test.sensor':sensor}):
            mod=importlib.import_module('tile_test.switch')
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[BASE,east(100),east(200)])
            # Name lookup is tested separately; isolate HA registry helpers.
            with patch.object(mod,'source_name',side_effect=lambda c,i:c.trackers[i] if i<len(c.trackers) else str(i+1)):
                entry=types.SimpleNamespace(entry_id='fixture',title='MeetUp',runtime_data=c)
                entities=[]
                await mod.async_setup_entry(None,entry,entities.extend)
            self.assertEqual(len(entities),4)
            self.assertFalse(entities[3]._attr_entity_registry_visible_default)
            before=[(e.entity_id,e._attr_unique_id) for e in entities]
            self.assertEqual([e.entity_id for e in entities],
                [f'switch.meetup_traffic_mode_{i}' for i in range(1,5)])
            for entity in entities:
                self.assertFalse(entity.available)
                await entity.async_turn_on()
                await entity.async_turn_off()
            self.assertEqual(c.requested_modes()[0],'stationary')
            self.assertFalse(c.requested_traffic()[0])
            c.trackers[0]='person.replacement'
            with patch.object(mod,'source_name',side_effect=lambda c,i:c.trackers[i] if i<len(c.trackers) else str(i+1)):
                recreated=[]
                await mod.async_setup_entry(None,entry,recreated.extend)
            self.assertEqual([(e.entity_id,e._attr_unique_id) for e in recreated],before)
            self.assertEqual(recreated[0]._attr_translation_placeholders,{'tracker':'person.replacement'})
            for mode in ('car','taxi'):
                c.set_travel_mode(0,mode)
                self.assertTrue(entities[0].available)
                await entities[0].async_turn_on()
                self.assertTrue(entities[0].is_on)
            c.set_travel_mode(0,'walking')
            self.assertFalse(entities[0].available)
            await entities[0].async_turn_off()
            c.trackers[0]='zone.example'
            self.assertFalse(entities[0].available)
            saved=entities[0].extra_restore_state_data
            self.assertEqual(saved.as_dict(),{'preference':True})
            entities[0].async_get_last_extra_data=AsyncMock(return_value=saved)
            entities[0].async_get_last_state=AsyncMock(return_value=types.SimpleNamespace(state='unavailable',attributes={}))
            self.assertTrue(await entities[0]._restore_preference('traffic_preference'))
            entities[0].async_get_last_state.assert_not_awaited()
