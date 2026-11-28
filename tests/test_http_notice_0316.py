"""Expiry is independent of repair cooldown; local data beats old HTTP errors."""
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import test_tiles as fixtures
from test_cache_worker_review_0314 import background
from test_http_completion_0315 import ERROR
from test_pbf_sources import BOX, KEY


class HTTPNotice(unittest.IsolatedAsyncioTestCase):
    async def failed(self,c,mod,*,repair=False,backoff=120):
        calls=[]
        async def fetch(box):
            calls.append(box)
            c.next_fetch=time.time()+backoff
            raise ValueError(ERROR)
        c._download_overpass_pool=fetch
        if repair:c._repair_request_key=KEY
        with self.assertRaises(mod.FetchDeferred):await c.download_tile(BOX)
        await c._http_task
        c.reap_http_task()
        self.assertIsNone(c._http_task)
        return calls

    async def test_return_after_cooldown_starts_new_download(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td);background(c)
            now=time.time()
            with patch.object(mod.time,'time',return_value=now):
                calls=await self.failed(c,mod)
                self.assertEqual(c._http_errors[KEY][3],now+120)
            with patch.object(mod.time,'time',return_value=now+1200):
                with self.assertRaisesRegex(mod.FetchDeferred,'Waiting for Overpass'):
                    await c.download_tile(BOX)
                await c._http_task
                self.assertEqual(calls,[BOX,BOX])

    async def test_minimum_notice_window_and_independent_repair_cooldown(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td);background(c)
            now=time.time()
            with patch.object(mod.time,'time',return_value=now):
                await self.failed(c,mod,repair=True,backoff=0)
                self.assertEqual(c._http_errors[KEY][3],now+60)
            with patch.object(mod.time,'time',return_value=now+60):
                self.assertIn(KEY,c.recent_http_errors())
            with patch.object(mod.time,'time',return_value=now+61):
                self.assertNotIn(KEY,c.recent_http_errors())
                self.assertIn(KEY,c.recent_conflict_attempts(now+61))
            self.assertNotIn(KEY,c.recent_conflict_attempts(now+3601))

    async def test_retry_after_longer_than_old_hour_is_respected(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td);background(c)
            now=time.time()
            with patch.object(mod.time,'time',return_value=now):
                await self.failed(c,mod,backoff=7200)
            with patch.object(mod.time,'time',return_value=now+4000):
                self.assertIn(KEY,c.recent_http_errors())
            with patch.object(mod.time,'time',return_value=now+7201):
                self.assertNotIn(KEY,c.recent_http_errors())

    async def test_newly_ready_pbf_beats_unexpired_http_error(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td);background(c)
            calls=await self.failed(c,mod)
            self.assertIn(KEY,c._http_errors)
            new={**fixtures.record(KEY,when=time.time()),'source':'pbf','pbf_version':'v'}
            c._pbf_version='v';c.pbf_provider=SimpleNamespace(tile=lambda *args:new)
            c._recheck_cache_only=True
            self.assertEqual(await c.download_tile(BOX),new)
            self.assertNotIn(KEY,c._http_errors)
            self.assertEqual(calls,[BOX]);self.assertIsNone(c._http_task)

    async def test_unavailable_local_tile_and_explicit_repair_still_report_error(self):
        for repair in (False,True):
            with self.subTest(repair=repair),tempfile.TemporaryDirectory() as td:
                c,mod=fixtures.CoordinatorTests().make(td);background(c)
                await self.failed(c,mod,repair=repair)
                calls=[]
                def tile(*args):calls.append(args);return None
                c.pbf_provider=SimpleNamespace(tile=tile)
                c._prefer_overpass_repair=repair
                with self.assertRaisesRegex(ValueError,'HTTP 503') as ctx:
                    await c.download_tile(BOX)
                self.assertNotIsInstance(ctx.exception,mod.FetchDeferred)
                self.assertEqual(len(calls),0 if repair else 1)
                self.assertNotIn(KEY,c._http_errors)

    async def test_successful_local_batch_resolves_notice(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td);background(c)
            await self.failed(c,mod)
            new={**fixtures.record(KEY,when=time.time()),'source':'pbf','pbf_version':'v'}
            c._pbf_version='v';c.pbf_provider=SimpleNamespace(tile=lambda *args:new,
                coverage_mask=lambda boxes:[True]*len(boxes))
            records={}
            self.assertEqual(await c.local_batch(records,[KEY],1024,4),1)
            self.assertEqual(records[KEY],new)
            self.assertNotIn(KEY,c._http_errors)
