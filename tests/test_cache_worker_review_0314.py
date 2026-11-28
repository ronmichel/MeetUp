"""v0.3.14: worker lifetime, fresh-cache precedence, and stable car windows."""
import asyncio
from hashlib import sha256
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import test_tiles as fixtures
import test_tenth_audit as movement_fixtures
from test_compact_pbf_review import write_fixture
from test_pbf_sources import BOX, KEY
from tile_test import pbf
from tile_test.routing import bbox_area
from tile_test.search import point_tile
from tile_test.tiles import tile_bbox, stamp


def background(c):
    c._maintenance_lock=asyncio.Lock()
    c._http_task=None
    c._http_generation=0
    c._http_ready_changed=False
    c.config_entry=SimpleNamespace(async_create_background_task=lambda h,co,n:asyncio.create_task(co))
    c.download_tile=type(c).download_tile.__get__(c)


def center(key):
    s,w,n,e=tile_bbox(key)
    return ((s+n)/2,(w+e)/2)


class HTTPWorker(unittest.IsolatedAsyncioTestCase):
    async def test_pending_request_not_cooldown_even_at_last_budget_slot(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td)
            c.settings.update(endpoint='https://example.invalid/api',overpass_fallbacks='https://backup.invalid/api',daily_requests=1)
            response,_=fixtures.DownloadTests().make(200,b'{"elements":[]}')
            original=response.session.post
            started=asyncio.Event();release=asyncio.Event()
            class Slow:
                def __init__(self,*args,**kwargs): self.response=original(*args,**kwargs)
                async def __aenter__(self): started.set();await release.wait();return self.response
                async def __aexit__(self,*args): return False
            c.session=SimpleNamespace(post=Slow);background(c)
            with self.assertRaisesRegex(mod.FetchDeferred,'Waiting for Overpass'):
                await c.download_tile(BOX)
            task=c._http_task
            try:
                await asyncio.wait_for(started.wait(),1)
                self.assertNotIn('cooldown',c.http_blockers(time.time()))
                self.assertIn('request_budget',c.http_blockers(time.time()))
                meta=c.map_metadata()
                self.assertTrue(meta['overpass_download_pending'])
                self.assertEqual(mod.presentation_status({**meta,'status':'not_available','search_pending':True,
                    'reason':'Waiting for Overpass tile download'}),'waiting_for_osm_tiles')
                with self.assertRaisesRegex(mod.FetchDeferred,'Waiting for Overpass'):
                    await c.download_tile(BOX)
            finally:
                release.set();result=await task
            self.assertIsInstance(result[2],float)  # no raw elements in Task result
            self.assertFalse(c.http_in_flight())
            self.assertIn('cooldown',c.http_blockers(time.time()))
            self.assertIn(KEY,await c.read_tiles([KEY]))
            self.assertIsNotNone(c.reap_http_task());self.assertIsNone(c._http_task)

    async def test_repair_updates_ram_before_different_frontier_key(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td)
            a=center(KEY);b=(a[0],a[1]+.0001);d=(a[0],a[1]+.0002)
            old=fixtures.record(KEY,fixtures.CoordinatorTests.road([a,b],[(1,2)])['elements'],when=time.time()-100)
            new=fixtures.record(KEY,fixtures.CoordinatorTests.road([a,b,d],[(1,2,3)])['elements'],when=time.time())
            c.tile_disk.write(KEY,old);await c.activate({KEY:old});old_graph=c.graph
            background(c);c.cache['tile_conflict_keys']=[list(KEY)]
            calls=[]
            async def fetch(box):
                calls.append(box)
                return new if box==BOX else fixtures.record(point_tile(((box[0]+box[2])/2,(box[1]+box[3])/2)),when=time.time())
            c._download_overpass_pool=fetch
            with self.assertRaises(mod.FetchDeferred): await c.download_tile(BOX)
            first=c._http_task;await first
            self.assertIs(c.graph,old_graph)  # graph not mutated behind refresh
            self.assertEqual(c.active_records[KEY],new)
            self.assertEqual((await c.read_tiles([KEY]))[KEY],new)
            self.assertEqual(c.tile_disk.read(KEY),new)
            self.assertIn(KEY,c.conflict_attempts)
            other=(KEY[0],KEY[1]+1)
            with self.assertRaises(mod.FetchDeferred): await c.download_tile(tile_bbox(other))
            self.assertIsNot(c._http_task,first);await c._http_task
            self.assertEqual((await c.read_tiles([KEY]))[KEY],new)
            await c.activate(await c.read_tiles([KEY]))
            self.assertIsNot(c.graph,old_graph);self.assertEqual(len(c.graph.edges),2)
            self.assertEqual(len(calls),2)
            self.assertTrue(c._http_ready_changed)

    async def test_certified_refresh_reaps_worker_and_rebuilds_changed_snapshot(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=movement_fixtures.MovementRegressionTests().make(td)
            first=await c._refresh_locked()
            self.assertTrue(first['within_tolerance'])
            key=next(iter(c.active_records));old=c.active_records[key];graph=c.graph
            new={**old,'timestamp':time.time()+.001,'source':'overpass'}
            background(c);calls=[]
            async def fetch(box):calls.append(box);return new
            c._download_overpass_pool=fetch
            with self.assertRaisesRegex(ValueError,'Waiting for Overpass'):await c.download_tile(tile_bbox(key))
            task=c._http_task;await task
            second=await c._refresh_locked()
            self.assertTrue(second['within_tolerance'])
            self.assertIsNone(c._http_task)
            self.assertIsNot(c.graph,graph)
            self.assertEqual(c.active_records[key],new)
            self.assertEqual(c.cache['tile_signature'],[[*key,new['timestamp']]])
            self.assertEqual(len(calls),1)

    async def test_snapshot_reaps_finished_worker_even_with_no_gps(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=movement_fixtures.MovementRegressionTests().make(td)
            background(c)
            task=asyncio.get_running_loop().create_future()
            task.set_result((0,BOX,time.time(),None,False,False));c._http_task=task
            def no_gps():raise ValueError('GPS absent')
            c.positions=no_gps
            data=await c._calculate_snapshot()
            self.assertEqual(data['status'],'waiting_for_gps')
            self.assertIsNone(c._http_task)


class FreshCache(unittest.IsolatedAsyncioTestCase):
    async def test_newer_overpass_no_extraction_and_no_repeat_at_online_cap(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td)
            k2=(KEY[0],KEY[1]+1);k3=(KEY[0],KEY[1]+2)
            rec=fixtures.record(KEY,stamp='2026-11-27T12:00:00Z',when=time.time());rec['source']='overpass'
            c.tile_disk.write(KEY,rec)
            calls=[]
            def tile(box,*args):
                self.assertNotEqual(box,BOX)
                calls.append(box)
                return {**fixtures.record(k3,when=time.time()),'source':'pbf','pbf_version':'v'}
            c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:[True]*len(boxes),tile=tile,
                  snapshot_timestamp=lambda:stamp(fixtures.record(KEY)['raw'])[0])
            c._pbf_version='v';c._local_online_only=set()
            records={}
            self.assertEqual(await c.local_batch(records,[KEY],1024,8,64),1)
            self.assertEqual(records[KEY],rec);self.assertEqual(calls,[])
            records={k2:{**fixtures.record(k2),'source':'overpass'}}
            cap=bbox_area(tile_bbox(k2))+.000001
            self.assertEqual(await c.local_batch(records,[KEY,k3],1024,8,cap),1)
            self.assertEqual(await c.local_batch(records,[KEY],1024,8,cap),0)
            self.assertNotIn(KEY,records);self.assertEqual(calls,[tile_bbox(k3)])
            self.assertIn(KEY,c._local_online_only)
            self.assertEqual(c.tile_disk.read(KEY),rec)
            # Direct expansion must not re-extract it either.
            c.download_tile=type(c).download_tile.__get__(c)
            self.assertEqual(await c.download_tile(BOX),rec)
            c._restrict_overpass=True
            with self.assertRaises(mod.FetchDeferred):await c.download_tile(BOX)
            self.assertEqual(calls,[tile_bbox(k3)])

    async def test_older_overpass_is_replaced_with_local_snapshot(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            old={**fixtures.record(KEY,stamp='2026-11-20T12:00:00Z',when=time.time()-100),'source':'overpass'}
            new={**fixtures.record(KEY,stamp='2026-11-24T16:00:00Z',when=time.time()),'source':'pbf','pbf_version':'v'}
            c.tile_disk.write(KEY,old)
            c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:[True]*len(boxes),tile=lambda *args:new,
                snapshot_timestamp=lambda:stamp(new['raw'])[0])
            c._pbf_version='v';records={}
            self.assertEqual(await c.local_batch(records,[KEY],1024,8,0),1)
            self.assertEqual(records[KEY],new);self.assertEqual(c.tile_disk.read(KEY),new)


class LocalProviderAndPublication(unittest.IsolatedAsyncioTestCase):
    async def test_provider_initialization_resolves_symlinks_in_executor(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            root=Path(td);source=root/'real.osm.pbf';a=center(KEY)
            write_fixture(source,[(1,*a,{})],[])
            alias=root/'alias.osm.pbf';alias.symlink_to(source)
            (root/'alias.geojson').symlink_to(root/'real.geojson')
            c.settings.update(pbf_path=str(alias),pbf_index_dir=str(root/'cache'))
            c._pbf_provider_pending=True;c.pbf_provider=None
            async def executor(fn,*args):return await asyncio.to_thread(fn,*args)
            c.hass.async_add_executor_job=executor
            main=threading.get_ident();threads=[];original=c.make_pbf_provider
            def make():threads.append(threading.get_ident());return original()
            with patch.object(c,'make_pbf_provider',side_effect=make):
                await c.check_pbf_version()
            self.assertTrue(threads);self.assertNotEqual(threads[0],main)
            self.assertFalse(c._pbf_provider_pending)
            self.assertEqual(c.pbf_provider.index,root/'cache'/sha256(str(source.resolve()).encode()).hexdigest()[:24]/'pbf-index-v2.sqlite')

    async def test_outside_tile_does_not_disable_ready_provider(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf';a=center(KEY);b=(a[0],a[1]+.0001)
            write_fixture(path,[(1,*a,{}),(2,*b,{})],[(3,[1,2],{'highway':'residential'})])
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            self.assertTrue(provider.prepare());self.assertIsNotNone(provider.snapshot_timestamp())
            outside=tile_bbox(point_tile((46.,9.)))
            self.assertIsNone(provider.tile(outside,100000,False));self.assertEqual(provider.status,'ready')
            self.assertEqual(provider.coverage_mask([outside,BOX]),[False,True])
            self.assertIsNotNone(provider.tile(BOX,100000,False));self.assertEqual(provider.status,'ready')

    async def test_car_translation_retains_window_but_major_contraction_trims(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td);c._pbf_ready=True
            c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:[True]*len(boxes))
            c.car_modes=[True,False,False];c.stationary_modes=[False]*3
            keys={(KEY[0]+dy,KEY[1]+dx) for dy in range(-4,5) for dx in range(-4,5)}
            a=center(KEY);b=center((KEY[0],KEY[1]+1));points=[a,b]
            c._local_window_anchor=tuple(points)
            translated=[(a[0]+.03,a[1]),(b[0]+.03,b[1])]
            self.assertEqual(await c.local_working_set(keys,translated),keys)
            far=[center((KEY[0],KEY[1]-3)),center((KEY[0],KEY[1]+3))]
            self.assertEqual(await c.local_working_set(keys,far),keys)
            # Anchor remains from translation; use a later clustered position.
            short=[(a[0]+.025,a[1]),(a[0]+.026,a[1])]
            kept=await c.local_working_set(keys,short)
            self.assertLess(len(kept),len(keys)//2)
            self.assertTrue({point_tile(p) for p in short}<=kept)
            self.assertEqual(await c.local_working_set(keys,short),keys)

    async def test_progress_publishes_departure_advice_once_only(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=movement_fixtures.MovementRegressionTests().make(td)
            points=c.positions();acc=list(c.gps_accuracy)
            c._refresh_input=(tuple(points),tuple(acc));c.last_points=points
            _,groups=c.make_groups(points,acc,c.model_speeds())
            c._routing_context=(groups,tuple(v/3.6 for v in c.model_speeds()))
            c._mode_snapshot=c.requested_modes();c._traffic_snapshot=c.requested_traffic();c._mode_generation=c._mode_generation_snapshot=0
            result,_,_=await c.search_tiles(list(groups.points))
            result={**result,'within_tolerance':False,'optimality_gap_seconds':1.}
            seen=[];c.async_update_listeners=lambda:seen.append(c.data)
            c.data={'route_available':True,'individual_seconds':[1,2,3]}
            self.assertFalse(c.publish_local_progress(result,list(groups.points),c.active_records,1024,64))
            self.assertEqual(seen,[])
            c.data={'status':'initializing'}
            self.assertTrue(c.publish_local_progress(result,list(groups.points),c.active_records,1024,64))
            self.assertEqual(len(seen[-1]['departure_statuses']),3)
            self.assertNotIn(None,seen[-1]['departure_statuses'])
            self.assertNotIn(None,seen[-1]['departure_delays_seconds'])
            self.assertNotIn('departure_timestamps',seen[-1])
            self.assertFalse(c.publish_local_progress(result,list(groups.points),c.active_records,1024,64))
            self.assertEqual(len(seen),1)

    async def test_performance_fields_exported_without_locations(self):
        from tile_test.diagnostics import async_get_config_entry_diagnostics
        data={'local_search_batches':2,'local_search_tiles_added':8,'search_evaluations':3,'overpass_download_pending':True,'latitude':1.2,'trackers':['private']}
        result=await async_get_config_entry_diagnostics(None,SimpleNamespace(runtime_data=SimpleNamespace(data=data,settings={})))
        self.assertEqual(result['status'],{k:v for k,v in data.items() if k not in ('latitude','trackers')})


class IncrementalOrder(unittest.TestCase):
    def test_reordered_ways_fall_back_to_identical_cold_graph(self):
        from tile_test.routing import from_osm
        a=center(KEY);points=[(a[0],a[1]+i*.0001) for i in range(4)]
        old=fixtures.CoordinatorTests.road(points[:3],[(1,2),(2,3)])
        graph=from_osm(old,incremental=True)
        expanded=fixtures.CoordinatorTests.road(points,[(1,2),(2,3),(3,4)])
        nodes=expanded['elements'][:4];ways=expanded['elements'][4:]
        reordered={'elements':nodes+[ways[2],ways[0],ways[1]]}
        result=from_osm(reordered,graph,True);cold=from_osm(reordered)
        self.assertFalse(hasattr(result,'_osm_parent_token'))
        self.assertEqual(result.edges,cold.edges);self.assertEqual(result.nodes,cold.nodes)
