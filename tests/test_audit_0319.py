"""Regressions for the v0.3.18 audit, applied to v0.3.19."""
import asyncio
import sys
import types
import ast
import sqlite3
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

import test_tiles as fixtures
from test_pbf_sources import BOX, KEY, fixture
from test_car_profile import BASE, east, raw
from test_traffic import field, vi, mvt, png, chunk
from tile_test import pbf
from tile_test.traffic.mvt import decode, lines
from tile_test.traffic.png import decode as png_decode
from tile_test.traffic.client import ttl, shared_client, release_client
from tile_test.tile_grid import xyz


class DecoderHardening(unittest.TestCase):
    def test_quantized_stubs_and_near_unity_speed(self):
        tile=xyz(BASE)
        data=mvt([([(10,20),(10,20)],{'relative_speed':.6}),
                  ([(10,20),(30,40)],{'relative_speed':1.00001})])
        result=decode(data,tile)
        self.assertEqual(len(result),1)
        self.assertEqual(result[0].relative,1.)
        self.assertEqual(decode(mvt([([(10,20),(10,20)],{})]),tile),())
        # A single point is still a malformed line, as is a bad command.
        for bad in ([9,0,0],[9,0,0,10,0],[9,0,0,15]):
            with self.assertRaises(ValueError): list(lines(bad))
        for invalid in (1.01,-.01,float('nan'),float('inf')):
            with self.assertRaises(ValueError):
                decode(mvt([([(10,20),(30,40)],{'relative_speed':invalid})]),tile)

    def test_extent_bounds_and_conversion_error(self):
        feat=field(3,2,0)+field(4,b''.join(map(vi,[9,0,0,10,2,1<<23])))
        data=field(3,field(1,b'Traffic flow')+field(2,feat)+field(5,1,0)+field(15,2,0))
        with self.assertRaisesRegex(ValueError,'geometry coordinate'): decode(data,xyz(BASE))
        data=mvt([([(10,20),(30,40)],{})])
        with patch('tile_test.traffic.mvt.pixel_to_latlon',side_effect=OverflowError):
            with self.assertRaisesRegex(ValueError,'geometry coordinate'): decode(data,xyz(BASE))

    def test_multi_header_and_png_zlib(self):
        from multidict import CIMultiDict
        self.assertEqual(ttl(CIMultiDict([('Cache-Control','max-age=300'),('Cache-Control','no-store')])),0.)
        self.assertEqual(ttl(CIMultiDict([('Cache-Control','max-age=300'),('Cache-Control','max-age=5')])),5.)
        valid=png()
        broken=valid[:33]+chunk(b'IDAT',b'not a zlib stream')+valid[-12:]
        with self.assertRaisesRegex(ValueError,'compressed data'): png_decode(broken)


class PbfRecovery(unittest.TestCase):
    def test_corruption_rebuild_clears_failures_and_none_errorcode(self):
        with tempfile.TemporaryDirectory() as td:
            source=Path(td)/'bayern-latest.osm.pbf';fixture(source)
            provider=pbf.PBFProvider(source,Path(td)/'index.sqlite')
            self.assertTrue(provider.prepare())
            old_version=provider.probe()
            error=sqlite3.DatabaseError('bad index');error.sqlite_errorcode=sqlite3.SQLITE_CORRUPT
            with patch.object(pbf,'extract_tile',side_effect=error):
                self.assertIsNone(provider.tile(BOX,1_000_000,False))
            self.assertFalse(provider.index.exists())
            self.assertNotIn(tuple(BOX),provider._tile_failures)
            self.assertTrue(provider.prepare())
            self.assertEqual(provider.probe(),old_version)
            self.assertIsNotNone(provider.tile(BOX,1_000_000,False))
            err=sqlite3.OperationalError('transient');err.sqlite_errorcode=None
            with patch.object(pbf,'extract_tile',side_effect=err):
                self.assertIsNone(provider.tile(BOX,1_000_000,False))
            self.assertTrue(provider.index.exists())

    def test_stale_worker_failure_cannot_poison_rebuilt_index(self):
        with tempfile.TemporaryDirectory() as td:
            source=Path(td)/'bayern-latest.osm.pbf';fixture(source)
            provider=pbf.PBFProvider(source,Path(td)/'index.sqlite')
            self.assertTrue(provider.prepare())
            version=provider.probe();epoch=provider._index_epoch
            provider.index.unlink()
            self.assertTrue(provider.prepare())
            provider.note_tile_failure(BOX,version,epoch)
            self.assertEqual(provider.coverage_mask([BOX]),[True])
            self.assertIsNotNone(provider.tile(BOX,1_000_000,False))


class CoordinatorHardening(unittest.IsolatedAsyncioTestCase):
    async def test_setup_failure_and_cancellation_release_only_owner(self):
        integration=fixtures.load_integration()
        for error in (RuntimeError('setup failed'),asyncio.CancelledError()):
            unsubscribers=[Mock(),Mock()]
            hass=SimpleNamespace(data={},bus=SimpleNamespace(async_listen=Mock(side_effect=unsubscribers)),
                                 config_entries=SimpleNamespace(async_forward_entry_setups=AsyncMock(side_effect=error)))
            store=fixtures.FakeStore()
            owner=shared_client(hass,None,'fixture-key',lambda _:store,{},entry_id='other')
            shared_client(hass,None,'fixture-key',lambda _:store,{},entry_id='failed')
            entry=SimpleNamespace(entry_id='failed',title='fixture')
            core=types.ModuleType('homeassistant.core')
            core.callback=lambda f:f
            with patch.object(integration,'MeetingCoordinator',return_value=SimpleNamespace(traffic_client=owner,person_count=2)), \
                 patch.object(integration,'sync_slot_registry'),patch.object(integration,'restore_slot_preferences'), \
                 patch.dict(sys.modules,{'homeassistant.core':core}):
                with self.assertRaises(type(error)): await integration.async_setup_entry(hass,entry)
            self.assertNotIn('meetup_source_catalog',hass.data)
            for unsubscribe in unsubscribers:unsubscribe.assert_called_once()
            self.assertEqual(set(owner.registrations),{'other'})
            release_client(hass,owner,'other')
            self.assertFalse(hass.data['meetup_traffic_clients'])

    async def test_pbf_pending_before_executor_starts(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td)
            c.pbf_provider=SimpleNamespace(status='available')
            task=asyncio.get_running_loop().create_future()
            c._pbf_task=task
            self.assertTrue(c.pbf_index_pending())
            self.assertEqual(mod.presentation_status({'status':'provisional','search_pending':True,'reason':'Waiting for local PBF index; continuing next refresh','overpass_block_reason':'cooldown'}),'waiting_for_osm_tiles')
            task.set_result(None)
            self.assertFalse(c.pbf_index_pending())

    async def test_pbf_current_version_has_no_periodic_maintenance(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c._pbf_version='fixture-version';c._pbf_source_available=True
            now=time.time();old=fixtures.record(KEY,when=now-8*86400)
            local={**old,'source':'pbf','pbf_version':'fixture-version'}
            self.assertFalse(c.tile_expired(local,now))
            self.assertTrue(c.tile_expired(old,now))
            self.assertTrue(c.tile_expired({**local,'pbf_version':'old-version'},now))
            c.active_records={KEY:local};c.cache=local
            self.assertFalse(c.map_expired(now))
            c._pbf_source_available=False
            self.assertTrue(c.map_expired(now))

    async def test_preferred_disk_tile_not_written_twice(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td)
            c.download_tile=type(c).download_tile.__get__(c)
            c.pbf_provider=SimpleNamespace(snapshot_timestamp=lambda:1.,tile=Mock(side_effect=AssertionError('unnecessary extraction')))
            old=fixtures.record(KEY,when=time.time())
            c.tile_disk.write(KEY,old)
            record=await c.download_tile(BOX)
            with patch.object(c.tile_disk,'write',side_effect=AssertionError('unnecessary write')):
                await c.persist_tile(KEY,record)
            self.assertEqual(record,old)

    async def test_http_notice_restore_only_unpublished_and_current(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            notice=('OSM download failed: HTTP 503',False,False,time.time()+60)
            c._http_errors={KEY:notice}
            c._consumed_http_notices={}
            self.assertEqual(c.consume_http_notice(KEY),notice)
            self.assertNotIn(KEY,c._http_errors)
            c.restore_http_notices()
            self.assertEqual(c.consume_http_notice(KEY),notice)
            c._http_errors[KEY]=('new failure',False,False,time.time()+120)
            c.restore_http_notices()
            self.assertEqual(c._http_errors[KEY][0],'new failure')
            c._consumed_http_notices={KEY:('expired',False,False,time.time()-1)}
            c._http_errors={}
            c.restore_http_notices()
            self.assertFalse(c._http_errors)

    async def test_shared_exact_raw_indexes_and_trim(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.settings['person_count']=2
            c.car_modes=[True,False];c._pbf_ready=True
            data=raw([BASE,east(BASE,100)],[((1,2),{})])
            rec={**fixtures.record(KEY,data['elements'],when=time.time()),'source':'pbf','pbf_version':'v'}
            await c.activate({KEY:rec})
            state=c.graph._osm_build_state
            car=c._profiles_cache[1]['car']._osm_build_state
            self.assertIs(state[0],car[0]);self.assertIs(state[1],car[1])
            c.trim_build_state()
            self.assertIs(c.graph._osm_build_state,state)
            class Large(dict):
                def __len__(self): return 500_001
            c.graph._osm_build_state=(Large(),*state[1:])
            c.trim_build_state()
            self.assertIsNone(c.graph._osm_build_state)
            self.assertIsNone(c._profiles_cache[1]['car']._osm_build_state)


class ExpertFields(unittest.TestCase):
    def test_initial_optional_fields_default_and_schema_has_no_default(self):
        from test_second_audit import load_ui
        flow,_,_=load_ui()
        fields={'pbf_path','pbf_index_dir','overpass_fallbacks','traffic_api_key'}
        values=flow.flatten({'expert':{'pbf_path':'  ','daily_requests':24}})
        self.assertTrue(all(values[k]=='' for k in fields-{'overpass_fallbacks'}))
        self.assertEqual(values['overpass_fallbacks'],'auto')
        self.assertEqual(flow.flatten({'overpass_fallbacks':'auto'})['overpass_fallbacks'],'auto')
        source=Path(flow.__file__).read_text()
        calls=[n for n in ast.walk(ast.parse(source)) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)
               and n.func.attr in ('Required','Optional') and n.args and isinstance(n.args[0],ast.Constant) and n.args[0].value in fields]
        self.assertEqual({n.args[0].value for n in calls},fields)
        self.assertTrue(all(n.func.attr=='Optional' and not any(k.arg=='default' for k in n.keywords) for n in calls))
