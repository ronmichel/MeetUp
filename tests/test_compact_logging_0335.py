"""Bounded debug output without suppressing errors or leaking worker timers."""
import asyncio
import logging
import unittest
from unittest.mock import patch

import test_tiles  # install the normal integration test package
from tile_test import logutil


class CompactLogging(unittest.TestCase):
    def test_parent_debug_does_not_enable_verbose_trace(self):
        parent=logging.getLogger("tile_test")
        local=logging.getLogger("tile_test.coordinator.detail")
        root=logutil.ROOT_DETAIL
        levels=(parent.level,local.level,root.level)
        try:
            parent.setLevel(logging.DEBUG);local.setLevel(logging.NOTSET);root.setLevel(logging.NOTSET)
            detail=logutil.DetailLogger("tile_test.coordinator")
            self.assertFalse(detail.isEnabledFor(logging.DEBUG))
            with self.assertNoLogs("tile_test",level="DEBUG"):
                detail.debug("coordinates and paths")
            root.setLevel(logging.DEBUG)
            with self.assertLogs(root,level="DEBUG") as logs:
                detail.debug("opt-in")
            self.assertEqual(len(logs.output),1)
            root.setLevel(logging.NOTSET);local.setLevel(logging.DEBUG)
            self.assertTrue(detail.isEnabledFor(logging.DEBUG))
        finally:
            for logger,level in zip((parent,local,root),levels): logger.setLevel(level)

    def test_quiet_filter_only_hides_fast_success(self):
        filt=logutil.QuietCoordinatorRefresh()
        for elapsed,success,level,visible in ((.005,True,logging.DEBUG,False),(2.,True,logging.DEBUG,True),
                (.005,False,logging.DEBUG,True),(.005,True,logging.WARNING,True)):
            record=logging.LogRecord('test',level,'',0,'Finished fetching %s data in %.3f seconds (success: %s)',
                                     ('meetup',elapsed,success),None)
            self.assertEqual(filt.filter(record),visible)
        record=logging.LogRecord('test',logging.DEBUG,'',0,'Finished fetching other data in .005 seconds (success: True)',(),None)
        self.assertTrue(filt.filter(record))

    def test_unchanged_fast_refresh_is_bounded(self):
        data={"status":"within_tolerance","travel_seconds":20.}
        previous=logutil.refresh_summary_due(None,data,.1,100.)
        self.assertIsNotNone(previous)
        self.assertIsNone(logutil.refresh_summary_due(previous,data,.1,159.))
        self.assertIsNotNone(logutil.refresh_summary_due(previous,data,.1,160.))
        self.assertIsNotNone(logutil.refresh_summary_due(previous,data,1.1,101.))
        self.assertIsNotNone(logutil.refresh_summary_due(previous,{**data,"status":"not_available"},.1,101.))


class PhaseLogging(unittest.IsolatedAsyncioTestCase):
    async def test_heartbeat_phase_and_cleanup(self):
        messages=[]
        class Fake:
            def log(self,message,*args): messages.append(message%args)

            @logutil.logged_phase("solver")
            async def run(self):
                await asyncio.sleep(.045)

        c=Fake()
        with patch.object(logutil,"HEARTBEAT_SECONDS",.01),patch.object(logutil,"SLOW_PHASE_SECONDS",0):
            c._refresh_trace=logutil.RefreshTrace(c)
            try:
                await c.run()
                self.assertEqual(c._refresh_trace.phase,"calculate")
                self.assertTrue(any("WAIT" in m and "phase=solver" in m for m in messages))
                self.assertTrue(any("PHASE solver" in m for m in messages))
            finally:
                c._refresh_trace.close()
            count=len(messages)
            await asyncio.sleep(.025)
            self.assertEqual(len(messages),count)

    async def test_nested_phase_does_not_repeat_child_duration(self):
        messages=[]
        class Fake:
            def log(self,message,*args): messages.append(message%args)
            @logutil.logged_phase('inner')
            async def inner(self):
                await asyncio.sleep(.035)
            @logutil.logged_phase('outer')
            async def outer(self):
                await self.inner()
        c=Fake()
        with patch.object(logutil,'SLOW_PHASE_SECONDS',.02):
            c._refresh_trace=logutil.RefreshTrace(c)
            try:await c.outer()
            finally:c._refresh_trace.close()
        self.assertTrue(any('PHASE inner' in m for m in messages))
        self.assertFalse(any('PHASE outer' in m for m in messages))

    async def test_child_task_does_not_overwrite_owner_phase(self):
        class Fake:
            def log(self,*args): pass

            @logutil.logged_phase("other")
            async def run(self):
                self.assert_phase=self._refresh_trace.phase

        c=Fake();c._refresh_trace=logutil.RefreshTrace(c)
        try:
            await asyncio.create_task(c.run())
            self.assertEqual(c.assert_phase,"calculate")
        finally:
            c._refresh_trace.close()
