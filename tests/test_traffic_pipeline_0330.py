"""Concurrent HTTP requests must not bypass account budgets or route authorization."""
import asyncio
import unittest
import time

import test_tiles as fixtures
from test_traffic import Client, Session, Response, FakeClient, Matcher, Run, route, solve_profiles
from test_traffic_refresh import two_tiles


class PipelineTests(unittest.IsolatedAsyncioTestCase):
    async def test_overlap_and_shared_quota(self):
        active=0;peak=0;starts=[]
        class Slow(Response):
            async def __aenter__(self):
                nonlocal active,peak
                starts.append(time.monotonic());active+=1;peak=max(peak,active)
                await asyncio.sleep(.35)
                return self
            async def __aexit__(self,*args):
                nonlocal active
                active-=1
        store=fixtures.FakeStore();session=Session([Slow(b'') for _ in range(3)])
        c=Client(session,store,'test');items=[('vector',(13,4350+i,2840)) for i in range(3)]
        try:
            result=await c.fetch_batch(items,{'traffic_vector_limit':2},remaining=9.)
            self.assertEqual([r[3] for r in result],['downloaded','downloaded','budget_exhausted'])
            self.assertEqual(peak,2);self.assertEqual(len(session.calls),2)
            self.assertGreaterEqual(starts[1]-starts[0],.24)
            self.assertEqual(store.data['used']['vector'],2)
            self.assertEqual(len(c.cache),2);self.assertFalse(c.lock.locked())
            self.assertTrue(all(r[4]>=0 for r in result))
        finally:
            if c._purge_handle: c._purge_handle.cancel()

    async def test_other_entry_cache_hits_and_singleflight_during_http(self):
        from test_traffic import Tile
        started=asyncio.Event();release=asyncio.Event()
        class Slow(Response):
            async def __aenter__(self):
                started.set();await release.wait();return self
        c=Client(Session([Slow(b'')]),fixtures.FakeStore(),'test')
        item=('vector',(13,4350,2840));cached=('vector',(13,4351,2840))
        c.cache[cached]=Tile((),time.monotonic()+100)
        task=asyncio.create_task(c.fetch(*item,{}))
        joined=None
        try:
            await asyncio.wait_for(started.wait(),2)
            self.assertFalse(c.lock.locked())
            self.assertEqual((await asyncio.wait_for(c.fetch(*cached,{}),.2))[1],'cache_hit')
            joined=asyncio.create_task(c.fetch(*item,{}))
            await asyncio.sleep(0)
            self.assertEqual(len(c.session.calls),1)
            release.set()
            self.assertEqual((await task)[1],'downloaded')
            self.assertEqual((await joined)[1],'cache_hit')
            self.assertEqual(c.used['vector'],1)
        finally:
            release.set()
            await asyncio.gather(task,*([joined] if joined is not None else []),return_exceptions=True)
            if c._purge_handle: c._purge_handle.cancel()

    async def test_cancelled_ledger_save_keeps_durable_reservation(self):
        started=asyncio.Event();release=asyncio.Event()
        class SlowStore(fixtures.FakeStore):
            async def async_save(self,data):
                started.set();await release.wait();await super().async_save(data)
        store=SlowStore();c=Client(Session([]),store,'test')
        task=asyncio.create_task(c.fetch('vector',(13,4350,2840),{}))
        await asyncio.wait_for(started.wait(),2)
        task.cancel()
        await asyncio.sleep(0)
        task.cancel()
        await asyncio.sleep(0)
        self.assertTrue(c.lock.locked())
        self.assertFalse(task.done())
        release.set()
        with self.assertRaises(asyncio.CancelledError): await task
        self.assertEqual(c.used['vector'],1)
        self.assertEqual(store.data['used']['vector'],1)
        self.assertEqual(len(c.session.calls),0)
        self.assertFalse(c.lock.locked())

    async def test_release_and_reload_during_shared_http_keeps_ledger_owner(self):
        from tile_test.traffic.client import shared_client, release_client
        from types import SimpleNamespace
        started=asyncio.Event();release=asyncio.Event()
        class Slow(Response):
            async def __aenter__(self):
                started.set();await release.wait();return self
        hass=SimpleNamespace(data={});store=fixtures.FakeStore();session=Session([Slow(b'')])
        c=shared_client(hass,session,'fixture-key',lambda digest:store,entry_id='a')
        task=asyncio.create_task(c.fetch('vector',(13,4350,2840),{}))
        try:
            await asyncio.wait_for(started.wait(),2)
            release_client(hass,c,'a')
            self.assertIs(shared_client(hass,session,'fixture-key',lambda digest:store,entry_id='b'),c)
            release.set()
            self.assertEqual((await task)[1],'downloaded')
            if c._release_task: await c._release_task
            self.assertEqual(c.used['vector'],1)
            release_client(hass,c,'b')
            self.assertEqual(hass.data['meetup_traffic_clients'],{})
        finally:
            release.set()
            await asyncio.gather(task,return_exceptions=True)
            if c._purge_handle: c._purge_handle.cancel()

    async def test_auth_failure_before_next_launch(self):
        c=Client(Session([Response(b'',403)]),fixtures.FakeStore(),'test')
        items=[('vector',(13,4350+i,2840)) for i in range(3)]
        with self.assertLogs('tile_test.traffic.client',level='WARNING'):
            results=await c.fetch_batch(items,{},remaining=9.)
        self.assertEqual(results[0][3],'http_403')
        self.assertEqual(len(c.session.calls),1)
        self.assertEqual(c.used['vector'],1)
        self.assertTrue(c.disabled);self.assertFalse(c.lock.locked())

    async def test_generation_change_stops_launch(self):
        allowed=True
        class Stop(Response):
            async def __aenter__(self):
                nonlocal allowed
                allowed=False
                return self
        c=Client(Session([Stop(b'')]),fixtures.FakeStore(),'test')
        try:
            results=await c.fetch_batch([('vector',(13,4350+i,2840)) for i in range(3)],{},remaining=9.,allow_network=lambda:allowed)
            self.assertEqual(results[0][3],'downloaded')
            self.assertEqual(len(c.session.calls),1)
            self.assertEqual(c.used['vector'],1)
        finally:
            if c._purge_handle: c._purge_handle.cancel()

    async def test_route_batch_matches_serial_and_honors_run_cap(self):
        args,a,b,fs=two_tiles();initial,bounds=solve_profiles(**args)
        tiles={('vector',a):(fs[0],),('vector',b):(fs[1],)}
        class BatchClient(FakeClient):
            async def fetch_batch(self,items,settings,**kw):
                self.batch=list(items)
                result=[]
                for kind,tile in items:
                    entry,status=await self.fetch(kind,tile,settings)
                    result.append((kind,tile,entry,status,.1))
                return result
        async def execute(fn,*args): return fn(*args)
        async def run(client,search):
            return await route(client,{'traffic_strategy':'vector'},search,Matcher(args['profiles']['car']),execute,args,initial,bounds,{0})
        c=BatchClient(tiles);search=Run.start()
        r,_,m,_=await run(c,search)
        rr,_,mm,_=await run(FakeClient(tiles),Run.start())
        self.assertEqual(set(c.batch),set(tiles))
        self.assertEqual(search.requests,2)
        self.assertAlmostEqual(search.remaining,14.8)
        self.assertAlmostEqual(r['travel_seconds'],rr['travel_seconds'])
        self.assertEqual(m['traffic_model_local_within_tolerance'],mm['traffic_model_local_within_tolerance'])
        c=BatchClient(tiles);search=Run.start();search.max_requests=1
        await run(c,search)
        self.assertFalse(hasattr(c,'batch'));self.assertEqual(search.requests,1)
