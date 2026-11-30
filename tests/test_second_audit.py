"""Second review regressions; HA-facing checks use deliberately minimal shims."""
from osm_fixtures import coverage_for_bbox
import asyncio
import importlib
import json
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch, AsyncMock

import test_tiles as fixtures
from test_tiles import FakeStore, record
from tile_test.routing import Graph, Edge, distance, snap, solve
from tile_test.search import point_tile
from tile_test.tiles import merge_records, tile_bbox, TileDisk
from tile_test import uncertainty

ROOT = Path(__file__).parents[1] / 'custom_components/meetup'


class RoutingRegressions(unittest.TestCase):
    def test_nonwalkable_way_changes_and_missing_refs(self):
        k = point_tile((47.95, 56.36)); other = (k[0], k[1]+1)
        way = {'type':'way', 'id':1, 'nodes':[1,2], 'tags':{'highway':'motorway'}}
        revised = {**way, 'nodes':[1,3,2]}
        records = {k:record(k,[way]), other:record(other,[revised],when=2000)}
        merged = merge_records(records, tile_bbox(k), 'endpoint')
        self.assertEqual(merged['tile_conflicts'],1)
        self.assertEqual(merged['tile_missing_refs'],3)
        revised['tags'] = {'highway':'footway'}
        merged = merge_records(records, tile_bbox(k), 'endpoint')
        self.assertEqual(merged['tile_conflicts'],1)
        self.assertEqual(merged['tile_missing_refs'],3)

    def test_virtual_ids_below_sparse_barrier_terminals(self):
        nodes = {-1000:(0,0), -1:(0,.01), 12:(0,.02)}
        graph = Graph(nodes, [Edge(-1000,-1,distance(nodes[-1000],nodes[-1])),
                              Edge(-1,12,distance(nodes[-1],nodes[12]))])
        view, starts, offsets = snap(graph,[(0,.003),(0,.005),(0,.015)],100)
        self.assertEqual(graph.next_virtual_id,-1001)
        self.assertEqual(set(starts),{-1001,-1002,-1003})
        self.assertEqual(len(graph.nodes),3)
        self.assertTrue(all(x<.001 for x in offsets))
        self.assertIs(type(graph.adjacency),dict)
        self.assertIs(type(graph.incidence),dict)
        self.assertIsNotNone(solve(graph,[(0,.003),(0,.005),(0,.015)], speeds=(1.,)*len([(0,.003),(0,.005),(0,.015)])))

    def test_uncertainty_rejects_bad_snap_before_dijkstra(self):
        g=Graph({1:(0,0),2:(0,.01)},[Edge(1,2,distance((0,0),(0,.01)))])
        points=[(0,.002),(0,.004),(0,.006)]
        result=solve(g,points, speeds=(1.,)*len(points))
        result.update(optimal_distance_m=result['distance_m'],optimal_travel_seconds=result['travel_seconds'],optimal_latitude=result['latitude'],optimal_longitude=result['longitude'])
        # Invalid samples must never reach Dijkstra, but other samples
        # are evaluated independently so a single invalid one cannot hide
        # recoverable attachments or other failures.
        from tile_test.routing import nearest
        def valid_solve(graph, positions, max_snap, **kw):
            for p in positions:
                self.assertLessEqual(nearest(graph,p,max_distance=max_snap)[2],max_snap)
            return solve(graph,positions,max_snap,**kw)
        with patch.object(uncertainty,'solve',side_effect=valid_solve) as searches:
            out=uncertainty.estimate(g,coverage_for_bbox((-.1,-.1,.1,.1)),points,[1,1,200],result,(1.,)*3,50)
        self.assertEqual(out['uncertainty_status'],'incomplete_scenarios')
        self.assertGreater(out['uncertainty_failed_scenarios'],0)
        self.assertGreater(out['uncertainty_scenarios'],0)
        self.assertEqual(out['uncertainty_scenarios']+out['uncertainty_failed_scenarios'],56)
        self.assertEqual(searches.call_count,out['uncertainty_scenarios'])
        self.assertIsNone(out['time_uncertainty_seconds'])

    def test_disk_stats_match_compressed_file_size(self):
        k=point_tile((47.95,56.36))
        with tempfile.TemporaryDirectory() as td:
            disk=TileDisk(td,'endpoint')
            disk.stats()
            disk.write(k,record(k))
            self.assertEqual(disk.stats()['tile_cache_size_bytes'],disk.path(k).stat().st_size)
            disk.write(k,record(k,when=98765))
            self.assertEqual(disk.stats()['tile_cache_size_bytes'],disk.path(k).stat().st_size)
            disk._stats={'tile_cache_total':0,'tile_cache_size_bytes':2}
            disk.prune(1,set())
            self.assertEqual(disk.stats(),{'tile_cache_total':0,'tile_cache_size_bytes':0})


class CountingStore(FakeStore):
    def __init__(self):
        super().__init__(); self.loads=0; self.saves=0
    async def async_load(self):
        self.loads+=1; return self.data
    async def async_save(self,d):
        self.saves+=1; await super().async_save(d)
    async def async_remove(self):
        self.data=None


class CacheRegressions(unittest.IsolatedAsyncioTestCase):
    async def test_metadata_restart_does_not_rewrite(self):
        pts=[(47.951,56.366),(47.951,56.367),(47.951,56.368)]
        fixture=fixtures.CoordinatorTests()
        with tempfile.TemporaryDirectory() as td:
            c,_=fixture.make(td,fixture.road(pts,[(1,2),(2,3)]))
            await c.search_tiles(pts)
            restart,_=fixture.make(td)
            restart.store=CountingStore(); restart.store.data=c.store.data
            restart.budget_store=CountingStore()
            restart.loaded=False; restart.fetch_times=[]; restart.downloads=[]; restart.fetch_failures=0
            await restart.load_cache()
            self.assertIsNotNone(restart.graph)
            self.assertEqual(restart.store.saves,0)

    async def test_conflict_cooldown_and_clear(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            k=point_tile((47.95,56.36)); now=time.time()
            c.cache={'tile_conflict_keys':[list(k)]}; c.conflict_attempts={k:now}
            self.assertFalse(c.repair_pending(now+3599))
            self.assertTrue(c.repair_pending(now+3601))
            c.store=CountingStore(); c._maintenance_lock=asyncio.Lock()
            c.async_request_refresh=AsyncMock()
            await c.clear_cached_maps()
            self.assertEqual(c.conflict_attempts,{})

    async def test_repair_deferral_reason_and_jitter_pending(self):
        fixture = fixtures.CoordinatorTests()
        pts = [(47.940,56.36),(47.967,56.36),(47.965,56.36)]
        raw = fixture.road(pts,[(1,3),(3,2)])
        keys = sorted({point_tile(p) for p in pts})
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixture.make(td,raw)
            a=record(keys[0],raw['elements'],when=time.time()-100)
            a['raw']['elements']=[dict(el) for el in a['raw']['elements']]
            a['raw']['elements'][0]['lat']+=.00001
            b=record(keys[1],raw['elements'],when=time.time()-1)
            c.tile_disk.write(keys[0],a); c.tile_disk.write(keys[1],b)
            async def deferred(bbox):
                raise mod.FetchDeferred('test cooldown')
            c.download_tile=deferred
            # Force the branch where a valid local result already satisfies
            # the tolerance. The conflict maintenance reason must survive.
            original=c.run_solver
            async def valid_result(points,candidates=None):
                result,checked=await original(points,candidates)
                result['within_tolerance']=True
                return result,checked
            c.run_solver=valid_result
            r,_,reason=await c.search_tiles(pts)
            self.assertTrue(r['within_tolerance']); self.assertEqual(reason,'test cooldown')
            self.assertTrue(c.tile_progress['search_pending'])
            c.conflict_attempts={key:time.time() for key in keys}
            r,_,_=await c.search_tiles(pts)
            self.assertFalse(c.tile_progress['search_pending'])
            self.assertGreater(c.cache['tile_conflicts'],0)

    async def test_diagnostics_numeric_settings_only(self):
        from tile_test.diagnostics import async_get_config_entry_diagnostics
        private={'person_count':3,'endpoint':'https://secret.invalid','tracker_1':'person.secret','daily_requests':12,'speed_1':5.,'name':'secret'}
        entry=types.SimpleNamespace(runtime_data=types.SimpleNamespace(data={'fetch_failures':3,'bound_scope':'osm_snapshot_model'},settings=private))
        out=await async_get_config_entry_diagnostics(None,entry)
        self.assertEqual(out['settings'],{'person_count':3,'daily_requests':12,'speed_1':5.})
        self.assertEqual(out['status']['fetch_failures'],3)
        self.assertNotIn('secret',json.dumps(out))


# These contract tests exercise integration methods without pretending to be HA.
# The real selector schema serialization, entity registry and recorder require HA.
def load_ui():
    names=('homeassistant','homeassistant.core','homeassistant.const','homeassistant.config_entries',
           'homeassistant.data_entry_flow','homeassistant.helpers','homeassistant.helpers.entity_registry',
           'homeassistant.helpers.selector','homeassistant.helpers.device_registry','homeassistant.helpers.update_coordinator',
           'homeassistant.helpers.entity','homeassistant.components','homeassistant.components.sensor',
           'homeassistant.components.device_tracker','voluptuous')
    m={n:types.ModuleType(n) for n in names}
    class Flow:
        def __init_subclass__(cls,**kwargs): super().__init_subclass__()
    class CoordinatorEntity:
        def __init__(self,c): self.coordinator=c
        @property
        def available(self): return True
        @property
        def extra_state_attributes(self): return None
    m['homeassistant'].config_entries=m['homeassistant.config_entries']
    m['homeassistant.config_entries'].ConfigFlow=Flow; m['homeassistant.config_entries'].OptionsFlow=Flow
    m['homeassistant.data_entry_flow'].section=lambda schema,options:(schema,options)
    for name in ('selector','entity_registry'):
        setattr(m['homeassistant.helpers'],name,m['homeassistant.helpers.'+name])
    m['homeassistant.core'].callback=lambda f:f
    m['homeassistant.helpers.update_coordinator'].CoordinatorEntity=CoordinatorEntity
    m['homeassistant.helpers.device_registry'].DeviceInfo=dict
    m['homeassistant.helpers.device_registry'].DeviceEntryType=types.SimpleNamespace(SERVICE='service')
    m['homeassistant.helpers.entity'].EntityCategory=types.SimpleNamespace(DIAGNOSTIC='diagnostic')
    m['homeassistant.components.sensor'].SensorEntity=type('SensorEntity',(),{})
    m['homeassistant.components.sensor'].SensorDeviceClass=types.SimpleNamespace(DURATION='duration',ENUM='enum',TIMESTAMP='timestamp',DISTANCE='distance')
    m['homeassistant.components.device_tracker'].TrackerEntity=type('TrackerEntity',(),{})
    m['homeassistant.components.device_tracker'].SourceType=types.SimpleNamespace(GPS='gps')
    m['homeassistant.const'].UnitOfTime=types.SimpleNamespace(MINUTES='min',SECONDS='s')
    m['homeassistant.const'].UnitOfLength=types.SimpleNamespace(KILOMETERS='km')
    m['homeassistant.const'].MATCH_ALL='*'
    with patch.dict(sys.modules,m):
        return tuple(importlib.import_module('tile_test.'+n) for n in ('config_flow','sensor','device_tracker'))


class UIRegressions(unittest.TestCase):
    def test_form_flatten_and_validation(self):
        flow,_,_=load_ui()
        data=flow.flatten({'person_count':3,'name':'  Treffen  ','endpoint':' https://example.org/api ',
                           'tracker_1':'person.a','tracker_2':'device_tracker.b','tracker_3':'person.c',
                           'expert':{'daily_requests':23.0}})
        self.assertEqual(flow.validate(data),{})
        self.assertEqual(data['name'],'Treffen'); self.assertEqual(data['daily_requests'],23)
        self.assertIs(type(data['daily_requests']),int); self.assertNotIn('expert',data)
        self.assertEqual(flow.validate(dict(data),['person.a']),{'base':'self_tracking'})
        for endpoint in ('https://example.org:abc/api','https://example.org:65536/api','https://example.org:0/api','https://a b.org/api','https://user@a.org/api'):
            self.assertEqual(flow.validate({**data,'endpoint':endpoint}),{'endpoint':'invalid_endpoint'})
        self.assertEqual(flow.validate({**data,'name':''}),{'name':'invalid_name'})
        self.assertEqual(flow.validate({**data,'daily_requests':1.5}),{'base':'invalid_number'})

    def test_entities_handle_none_and_short_arrays(self):
        _,sensor,tracker=load_ui()
        c=types.SimpleNamespace(data=None,trackers=['a','b','c'])
        entry=types.SimpleNamespace(entry_id='e',title='meeting')
        t=tracker.MeetingTracker(c,entry); s=sensor.MeetingTime(c,entry); u=sensor.MeetingUncertainty(c,entry); i=sensor.IndividualTime(c,entry,2)
        self.assertIsNone(t.latitude); self.assertEqual(t.location_accuracy,0); self.assertIs(type(t.location_accuracy),int)
        self.assertFalse(t.available); self.assertFalse(s.available); self.assertFalse(u.available)
        self.assertIsNone(i.native_value)
        c.data={'minutes':2,'latitude':47.,'individual_minutes':[1.], 'tile_count':2, 'meeting_accuracy_m':5}
        self.assertNotIn('google_maps_url',t.extra_state_attributes)
        self.assertNotIn('latitude',s.extra_state_attributes or {}); self.assertNotIn('tile_count',s.extra_state_attributes or {})
        self.assertTrue(u.available); self.assertIsNone(u.native_value)
        self.assertIsNone(i.native_value)
        status=sensor.MeetingStatus(c,entry); self.assertEqual(status.extra_state_attributes['tile_count'],2)
        c.data.update(longitude=11.,individual_m=[1,2,3],snap_m=[4,5,6],input_gps_accuracy_m=[7,8,9])
        self.assertIn('google_maps_url',t.extra_state_attributes)
        self.assertEqual(i.extra_state_attributes,{'source_tracker':'c','speed_kmh':None})
        self.assertEqual(t._attr_unique_id,'e_location'); self.assertEqual(t._attr_translation_key,'location')

    def test_translations_same_keys(self):
        def keys(d):
            return { (k,*p) for k,v in d.items() for p in (keys(v) if isinstance(v,dict) else {()}) }
        source=json.loads((ROOT/'strings.json').read_text())
        self.assertEqual(source,json.loads((ROOT/'translations/en.json').read_text()))
        self.assertEqual(keys(source),keys(json.loads((ROOT/'translations/de.json').read_text())))
        _,sensor,_=load_ui()
        self.assertEqual(set(sensor.MeetingStatus._attr_options),set(source['entity']['sensor']['status']['state']))
