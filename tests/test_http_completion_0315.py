"""Regression tests for HTTP completion delivery and local retry coverage."""
import asyncio
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock

import test_tiles as fixtures
import test_tenth_audit as movement
from test_cache_worker_review_0314 import background, center
import test_proximity as proximity
from test_pbf_sources import BOX, KEY
from tile_test.search import point_tile
from tile_test.tiles import tile_bbox

ERROR='OSM download failed: ValueError: Overpass HTTP 503'


class Completion(unittest.IsolatedAsyncioTestCase):
    async def test_failed_seed_survives_reaping_at_start_of_refresh(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=movement.MovementRegressionTests().make(td)
            background(c)
            calls=[]
            async def fetch(box):
                calls.append(box);c.next_fetch=time.time()+120
                raise ValueError(ERROR)
            c._download_overpass_pool=fetch
            first=await c._refresh_locked()
            self.assertEqual(first['status'],'waiting_for_osm_tiles')
            await c._http_task
            second=await c._refresh_locked()
            self.assertEqual(second['status'],'osm_download_failed')
            self.assertEqual(second['reason'],ERROR)
            self.assertEqual(second['overpass_block_reason'],'cooldown')
            self.assertIsNone(c._http_task);self.assertEqual(c._http_errors,{})
            self.assertEqual(len(calls),1)
            third=await c._refresh_locked()
            self.assertEqual(third['status'],'osm_download_failed')
            self.assertEqual(len(calls),1)

    async def test_failed_frontier_survives_reaping_with_seeds_cached(self):
        from osm_fixtures import subset_raw
        k=point_tile((47.95,56.36));s,w,n,e=tile_bbox(k)
        mid=(s+n)/2;width=e-w;height=n-s
        pts=[(mid,w+.2*width),(mid,w+1.8*width),(mid+.002,w+.2*width)]
        roadpts=pts+[(n+.2*height,w+.2*width),(n+.2*height,w+1.8*width)]
        raw=fixtures.CoordinatorTests.road(roadpts,[(1,3),(3,4),(4,5),(5,2)])
        with tempfile.TemporaryDirectory() as td:
            c=proximity.CoordinatorProximityTests().coordinator(td,pts,[5]*3,raw)
            mod=fixtures.get_coordinator();background(c)
            c.settings['max_area']=400
            seeds={point_tile(p) for p in pts}
            for key in seeds:
                c.tile_disk.write(key,fixtures.record(key,subset_raw(raw,tile_bbox(key))['elements'],when=time.time()))
            calls=[]
            async def fetch(box):
                calls.append(box);c.next_fetch=time.time()+120
                raise ValueError(ERROR)
            c._download_overpass_pool=fetch
            first=await c._calculate()
            self.assertEqual(first['tiles_missing_start'],0)
            self.assertTrue(first['search_pending'])
            self.assertIsNotNone(c._http_task)
            await c._http_task
            self.assertNotIn(calls[0],{tile_bbox(k) for k in seeds})
            second=await c._calculate()
            self.assertEqual(second['reason'],ERROR)
            self.assertEqual(mod.presentation_status(second),'osm_download_failed')
            self.assertEqual(len(calls),1)
            self.assertIsNone(c._http_task)

    async def test_failure_during_same_calculation_survives_finally(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td)
            background(c)
            async def fetch(box):raise ValueError(ERROR)
            c._download_overpass_pool=fetch
            async def calculation():
                with self.assertRaises(mod.FetchDeferred):await c.download_tile(BOX)
                await c._http_task
                return {'status':'not_available'}
            c._calculate_snapshot=calculation
            await c._calculate()
            self.assertIsNone(c._http_task)
            self.assertIn(KEY,c._http_errors)
            # Another tile may be selected before the original one.
            other=(KEY[0],KEY[1]+1)
            with self.assertRaises(mod.FetchDeferred):await c.download_tile(tile_bbox(other))
            await c._http_task
            with self.assertRaisesRegex(ValueError,'HTTP 503') as ctx:await c.download_tile(BOX)
            self.assertNotIsInstance(ctx.exception,mod.FetchDeferred)
            self.assertNotIn(KEY,c._http_errors)
            self.assertIn(other,c._http_errors)
            self.assertIsNone(c._http_task)

    async def test_failed_conflict_repair_keeps_hourly_cooldown_and_reason(self):
        pts=[(47.940,56.36),(47.967,56.36),(47.965,56.36)]
        raw=fixtures.CoordinatorTests.road(pts,[(1,3),(3,2)])
        keys=sorted({point_tile(p) for p in pts})
        with tempfile.TemporaryDirectory() as td:
            c=proximity.CoordinatorProximityTests().coordinator(td,pts,[5]*3,raw)
            mod=fixtures.get_coordinator();background(c)
            a=fixtures.record(keys[0],raw['elements'],when=time.time()-100)
            a['raw']['elements']=[dict(el) for el in a['raw']['elements']]
            a['raw']['elements'][0]['lat']+=.00001
            c.tile_disk.write(keys[0],a)
            c.tile_disk.write(keys[1],fixtures.record(keys[1],raw['elements'],when=time.time()-1))
            calls=[]
            async def fetch(box):
                calls.append(box);c.next_fetch=time.time()+120
                raise ValueError(ERROR)
            c._download_overpass_pool=fetch
            original=c.run_solver
            async def valid_result(points,candidates=None):
                result,checked=await original(points,candidates)
                result['within_tolerance']=True
                return result,checked
            c.run_solver=valid_result
            first=await c._calculate()
            self.assertGreater(first['tile_conflicts'],0)
            self.assertIsNotNone(c._http_task)
            await c._http_task
            second=await c._calculate()
            self.assertEqual(second['reason'],ERROR)
            self.assertEqual(mod.presentation_status(second),'osm_download_failed')
            self.assertIsNone(c._http_task)
            self.assertEqual(len(calls),1)
            attempted=c.conflict_attempts[keys[0]]
            self.assertIn(keys[0],c.recent_conflict_attempts(attempted+3599))
            c.next_fetch=0
            await c._calculate()
            # A DIFFERENT conflicting tile can be repaired immediately; the
            # failed tile may not be retried until its own hour has passed.
            if c._http_task is not None: await c._http_task
            self.assertEqual(calls.count(tile_bbox(keys[0])),1)
            self.assertNotIn(keys[0],c.recent_conflict_attempts(attempted+3601))

    async def test_repair_deferral_does_not_start_conflict_cooldown(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td);background(c)
            c._repair_request_key=KEY
            async def defer(box):raise mod.FetchDeferred('Overpass cooldown active')
            c._download_overpass_pool=defer
            with self.assertRaises(mod.FetchDeferred):await c.download_tile(BOX)
            await c._http_task
            c.reap_http_task()
            self.assertNotIn(KEY,c.conflict_attempts)
            with self.assertRaisesRegex(mod.FetchDeferred,'cooldown active'):await c.download_tile(BOX)
            self.assertEqual(c._http_errors,{})

    async def test_old_generation_failure_is_discarded(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td);background(c)
            c._repair_request_key=KEY
            async def fetch(box):raise ValueError(ERROR)
            c._download_overpass_pool=fetch
            with self.assertRaises(mod.FetchDeferred):await c.download_tile(BOX)
            await c._http_task
            c._http_generation+=1
            self.assertIsNone(c.reap_http_task())
            self.assertEqual(c.conflict_attempts,{})
            self.assertEqual(c.recent_http_errors(),{})


class ReuseAndStatus(unittest.IsolatedAsyncioTestCase):
    async def test_cached_overpass_area_limit_without_route(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=movement.MovementRegressionTests().make(td)
            first=await c._calculate()
            self.assertTrue(first['within_tolerance'])
            c.last_points=None
            async def exhausted(*args,**kwargs):
                c.tile_progress={'search_exhausted':True,'search_pending':False}
                return None,False,'Search area limit reached for cached Overpass tiles'
            c.search_tiles=exhausted
            second=await c._calculate()
            self.assertEqual(second['status'],'search_area_exhausted')

    async def test_outside_provider_does_not_trigger_search_every_refresh(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=movement.MovementRegressionTests().make(td);background(c)
            c._pbf_ready=True
            c.pbf_provider=SimpleNamespace(status='ready',covers=lambda b:False,
                coverage_mask=lambda boxes:[False]*len(boxes),tile=lambda *args:None)
            c.check_pbf_version=AsyncMock(return_value=False)
            c.next_fetch=time.time()+120
            c.search_tiles=AsyncMock(wraps=c.search_tiles)
            first=await c._calculate()
            self.assertEqual(first['reason'],'Overpass cooldown active')
            second=await c._calculate()
            self.assertEqual(second['reason'],first['reason'])
            self.assertEqual(c.search_tiles.await_count,1)
            self.assertEqual(c.pbf_provider.status,'ready')

    async def test_border_frontier_can_still_use_local_coverage(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.cache={'tile_keys':[list(KEY)]}
            neighbor=(KEY[0],KEY[1]+1)
            provider=SimpleNamespace(covers=lambda b:b==tile_bbox(neighbor))
            self.assertTrue(await c.local_retry_possible([center(KEY)],provider))
            self.assertFalse(await c.local_retry_possible([center((KEY[0]+50,KEY[1]+50))],provider))
            self.assertTrue(await c.local_retry_possible([center(neighbor)],provider))
