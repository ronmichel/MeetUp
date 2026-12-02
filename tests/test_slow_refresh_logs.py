"""Slow refresh capture: threshold, isolation, redaction and local file lifecycle."""
import asyncio
import logging
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import test_tiles as fixtures
from tile_test import logutil,slowlog


class SlowLogTests(unittest.TestCase):
    def make(self,run=1,**kwargs):
        return slowlog.SlowRefreshCapture('entry',run,'test',**kwargs)

    def test_strict_threshold_and_closed_capture(self):
        for elapsed in (0.,29.9,30.):
            c=self.make()
            c.append('test','start')
            self.assertIsNone(c.checkpoint(elapsed))
            self.assertIsNone(c.close(elapsed,'ok'))
            self.assertFalse(c.head or c.tail)
            c.append('test','late')
            self.assertFalse(c.head or c.tail)
        c=self.make()
        c.append('test','start')
        self.assertIn(b'start',b''.join(c.close(30.001,'ok')))

    def test_checkpoint_and_final_same_file_even_if_late_checkpoint(self):
        with tempfile.TemporaryDirectory() as td:
            folder=Path(td)/'media'
            c=self.make()
            c.append('test','begin')
            first=c.checkpoint(31.)
            self.assertIsNotNone(first)
            self.assertIsNone(c.checkpoint(45.))
            p=slowlog.save_slow_refresh(c,first,(folder,),False)
            self.assertIn('outcome=running',p.read_text())
            c.append('test','end')
            final=c.close(60.,'ok')
            self.assertEqual(p,slowlog.save_slow_refresh(c,final,(folder,)))
            self.assertIn('outcome=ok',p.read_text())
            self.assertIn('end',p.read_text())
            slowlog.save_slow_refresh(c,first,(folder,),False)
            self.assertIn('outcome=ok',p.read_text())
            self.assertEqual(len(list(folder.glob('*.log'))),1)

    def test_rotation_and_fallback(self):
        with tempfile.TemporaryDirectory() as td,patch.object(slowlog,'MAX_FILES',2):
            root=Path(td);unwritable=root/'not-directory';unwritable.write_text('file')
            folder=root/'config'/'meetup'/'slow-logs'
            for run in range(3):
                c=self.make(run)
                c.append('test','log %d',(run,))
                p=slowlog.save_slow_refresh(c,c.close(31.,'ok'),(unwritable/'logs',folder))
                self.assertEqual(p.parent,folder)
            self.assertEqual(len(list(folder.glob('meetup-slow-*.log'))),2)
            unrelated=folder/'other.log';unrelated.write_text('keep')
            c=self.make(4)
            slowlog.save_slow_refresh(c,c.close(31.,'ok'),(folder,))
            self.assertEqual(unrelated.read_text(),'keep')
            self.assertFalse(list(folder.glob('*.tmp')))

    def test_bounded_head_tail_redaction(self):
        c=self.make(limit=4096,secrets=('private-test-value',))
        c.append('test','first api_key=private-test-value https://user:pw@example.invalid/a?key=other')
        for n in range(500):c.append('test','line=%d %s',(n,'x'*80))
        c.append('test','last password=secret Authorization=Bearer abcdef')
        self.assertLessEqual(c.head_bytes+c.tail_bytes,4096)
        payload=b''.join(c.close(31.,'ok')).decode('utf-8','replace')
        self.assertIn('first',payload);self.assertIn('last',payload)
        self.assertIn('intermediate records omitted',payload)
        for secret in ('private-test-value','user:pw','key=other','password=secret','abcdef'):
            self.assertNotIn(secret,payload)

    def test_debug_capture_does_not_change_log_levels(self):
        c=self.make()
        logger=logging.getLogger('tile_test.slow-test')
        detail=logutil.DetailLogger('tile_test.slow-test')
        old=logger.level;logger.setLevel(logging.WARNING)
        root=logutil.ROOT_DETAIL;old_root=root.level;root.setLevel(logging.NOTSET)
        token=slowlog.CAPTURE.set(c)
        try:
            self.assertTrue(detail.isEnabledFor(logging.DEBUG))
            with self.assertNoLogs(logger,level='WARNING'):
                detail.debug('detail=%d',7)
                logutil.run_debug(logger,'summary=%d',8)
            self.assertEqual(logger.level,logging.WARNING)
        finally:
            slowlog.CAPTURE.reset(token);logger.setLevel(old);root.setLevel(old_root)
        result=b''.join(c.close(31.,'ok'))
        self.assertIn(b'detail=7',result);self.assertIn(b'summary=8',result)


class SlowLogAsyncTests(unittest.IsolatedAsyncioTestCase):
    async def test_executor_and_task_capture_isolation(self):
        c1=slowlog.SlowRefreshCapture('one',1,'test')
        c2=slowlog.SlowRefreshCapture('two',2,'test')
        loop=asyncio.get_running_loop()
        async def run(c,label):
            t=slowlog.CAPTURE.set(c)
            try:
                # run_in_executor deliberately does not inherit ContextVars.
                await logutil.captured_executor(lambda fn,*args:loop.run_in_executor(None,fn,*args),
                    lambda:logutil.DetailLogger('tile_test.worker').debug(label))
                await asyncio.sleep(0)
            finally:slowlog.CAPTURE.reset(t)
        await asyncio.gather(run(c1,'first-only'),run(c2,'second-only'))
        p1=b''.join(c1.close(31.,'ok'));p2=b''.join(c2.close(31.,'ok'))
        self.assertIn(b'first-only',p1);self.assertNotIn(b'second-only',p1)
        self.assertIn(b'second-only',p2);self.assertNotIn(b'first-only',p2)
        self.assertIsNone(slowlog.CAPTURE.get())

    async def test_coordinator_retains_only_slow_refresh_and_preserves_result(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td)
            c._slow_log_dirs=(Path(td)/'logs',)
            c.run_number=0;c.entry_tag='test'
            c.last_points=[];c._schedule_snapshot=None
            c.physical_traffic=lambda:()
            c.queue_prepared_snapshot=lambda data:None
            async def calculate():
                c.detail('test calculation marker')
                return {'status':'waiting_for_gps'}
            c._calculate_checked=calculate
            # Force only the persistence threshold, never fake real waits.
            with patch.object(slowlog,'SLOW_REFRESH_SECONDS',1000.):
                self.assertEqual((await c._refresh_locked())['status'],'waiting_for_gps')
                self.assertFalse(c._slow_log_dirs[0].exists())
            with patch.object(slowlog,'SLOW_REFRESH_SECONDS',-1.):
                self.assertEqual((await c._refresh_locked())['status'],'waiting_for_gps')
            logs=list(c._slow_log_dirs[0].glob('*.log'))
            self.assertEqual(len(logs),1)
            content=logs[0].read_text()
            self.assertIn('BEGIN refresh',content);self.assertIn('test calculation marker',content)
            self.assertIn('RESULT data',content);self.assertIn('outcome=ok',content)
            self.assertIsNone(slowlog.CAPTURE.get())
            self.assertIsNone(c._refresh_trace)
