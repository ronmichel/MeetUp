"""Regression coverage for v0.1.10. No live HA or network required."""
import asyncio
from datetime import datetime, timedelta, timezone
import tempfile
import time
import types
import unittest
from unittest.mock import AsyncMock, patch

import test_tiles as fixtures
from test_proximity import BASE, east
import test_proximity as proximity_fixtures
from tile_test.proximity import group_positions
from tile_test.routing import bbox_area
from tile_test.search import Candidate, TileCoverage, point_tile
from tile_test.tiles import merge_records, tile_bbox


class HysteresisTests(unittest.TestCase):
    def test_triple_entry_and_release(self):
        acc = [10] * 3
        g = group_positions([BASE, east(4), east(9)], acc)
        self.assertEqual(g.mode, 'co_located')
        for diameter in (10.1, 12, 14.99):
            self.assertEqual(group_positions([BASE, east(4), east(diameter)], acc, g.members).mode, 'co_located')
            self.assertNotEqual(group_positions([BASE, east(4), east(diameter)], acc).mode, 'co_located')
        self.assertEqual(group_positions([BASE, east(4), east(15.01)], acc, g.members).mode, 'grouped_network')
        self.assertNotEqual(group_positions([BASE, east(4), east(9)], [10, 10, 35], g.members).mode, 'co_located')

    def test_pair_hysteresis_prefers_existing_pair(self):
        g = group_positions([BASE, east(9), east(30)], [10]*3)
        self.assertEqual(g.members, ((0, 1), (2,)))
        # B and C are now closer, but A/B are still within the exit radius.
        g = group_positions([BASE, east(13), east(17)], [10]*3, g.members)
        self.assertEqual(g.members, ((0, 1), (2,)))
        self.assertAlmostEqual(g.accuracy[0], 16.5, places=5)
        g = group_positions([BASE, east(16), east(20)], [10]*3, g.members)
        self.assertEqual(g.members, ((1, 2), (0,)))

    def test_no_transitive_merge_and_accuracy_gate(self):
        g = group_positions([BASE, east(9), east(18)], [10]*3)
        self.assertEqual(g.mode, 'grouped_network')
        g = group_positions([BASE, east(9), east(18)], [35, 35, 10], g.members)
        self.assertEqual(g.mode, 'network')


class CoordinatorRegressions(unittest.IsolatedAsyncioTestCase):
    def make(self, td, pts, accuracy=None, raw=None):
        return proximity_fixtures.CoordinatorProximityTests().coordinator(td, pts, accuracy or [10]*3, raw)

    async def test_local_reuses_geometry_preserves_real_budget(self):
        with tempfile.TemporaryDirectory() as td:
            pts = [BASE, east(4), east(9)]
            c = self.make(td, pts)
            c.budget_store.data = {'endpoint':'endpoint', 'fetch_times':[time.time()]*5, 'downloads':[[time.time(),1024]]}
            c.load_cache = AsyncMock(side_effect=AssertionError('map must not load'))
            c.search_tiles = AsyncMock(side_effect=AssertionError('no routing'))
            r = await c._calculate()
            self.assertEqual(r['overpass_budget_remaining_requests'], 19)
            self.assertEqual(r['overpass_budget_remaining_bytes'], 10*1024*1024-1024)
            self.assertEqual(r['tile_cache_total'], 0)
            self.assertEqual(r['osm_data_status'], 'not_required')
            pts[2] = east(9.3)
            # A second call must preserve the geometry and the reference
            # points; sub-threshold changes accumulate rather than drift.
            mod = fixtures.get_coordinator()
            with patch.object(mod, 'local_result', side_effect=AssertionError('unexpected recompute')):
                q = await c._calculate()
            self.assertEqual((q['latitude'],q['longitude']), (r['latitude'],r['longitude']))
            self.assertEqual(q['overpass_budget_remaining_requests'],19)
            self.assertEqual(c.last_points[2], east(9))
            self.assertEqual(c.calls, [])
            c.load_cache.assert_not_awaited()
            # Crossing 15 m bypasses the movement threshold, even from a
            # reference position already retained inside the hysteresis band.
            pts[2] = east(14.5)
            q = await c._calculate()
            self.assertEqual(q['status'], 'co_located')
            pts[2] = east(15.1)
            c.search_tiles = AsyncMock(return_value=(None, False, 'no map'))
            c.load_cache = AsyncMock()
            q = await c._calculate()
            self.assertEqual(q['calculation_mode'], 'grouped_network')
            c.search_tiles.assert_awaited_once()

    async def test_local_budget_storage_error_does_not_remove_location(self):
        with tempfile.TemporaryDirectory() as td:
            c = self.make(td, [BASE,east(4),east(9)])
            c.bookkeeping_loaded = False
            c.budget_store.async_load = AsyncMock(side_effect=OSError('test storage unavailable'))
            r = await c._calculate()
            self.assertEqual(r['status'], 'co_located')
            self.assertIsNone(r['overpass_budget_remaining_requests'])

    async def test_local_keeps_active_map_diagnostics(self):
        with tempfile.TemporaryDirectory() as td:
            pts = [BASE,east(4),east(9)]
            c = self.make(td, pts)
            c.cache = {'timestamp':time.time()-10, 'bbox':[-1,-1,1,1], 'osm3s':{'timestamp_osm_base':'2020-01-01T00:00:00Z'}, 'tile_count':3}
            c.tile_progress={'search_pending':True, 'search_exhausted':True, 'search_strategy':'ellipse_frontier_best_first'}
            r=await c._calculate()
            self.assertEqual(r['tile_count'],3)
            self.assertIn('map_fetched_at',r)
            self.assertEqual(r['osm_data_status'],'not_required')
            self.assertFalse(r['search_pending']);self.assertFalse(r['search_exhausted'])

    async def test_expired_cache_http_blocked_and_budget_release(self):
        pts=[BASE,east(80),east(200)]
        raw=fixtures.CoordinatorTests.road(pts,[(1,2),(2,3)])
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,pts,raw=raw)
            result=await c._calculate()
            self.assertTrue(result['within_tolerance'])
            # Maintenance now ages individual records, not the merged minimum.
            c.cache['timestamp']=time.time()-8*86400
            for record in c.active_records.values(): record['timestamp']=c.cache['timestamp']
            c.next_fetch=time.time()+3600
            actual=c.search_tiles
            c.search_tiles=AsyncMock(side_effect=AssertionError('blocked, unchanged'))
            out=await c._calculate()
            self.assertTrue(out['map_cache_expired']);self.assertTrue(out['search_pending'])
            self.assertEqual(out['status'],'optimal_model')
            c.next_fetch=0
            c.fetch_times=[time.time()]*24
            out=await c._calculate()
            self.assertEqual(out['overpass_budget_remaining_requests'],0)
            c.search_tiles.assert_not_awaited()
            # As soon as the rolling quota opens again, permit maintenance.
            c.fetch_times=[time.time()-86401]*24
            c.search_tiles=AsyncMock(wraps=actual)
            await c._calculate()
            c.search_tiles.assert_awaited_once()

    async def test_nonexpired_provisional_budget_and_local_step_exception(self):
        pts=[BASE,east(80),east(200)]
        raw=fixtures.CoordinatorTests.road(pts,[(1,2),(2,3)])
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,pts,raw=raw)
            await c._calculate()
            c.last_result.update(status='provisional',within_tolerance=False,search_pending=True,reason='Daily Overpass safety budget reached')
            c.tile_progress['search_pending']=True
            c.downloads=[[time.time(),10*1024*1024]]
            c.search_tiles=AsyncMock(return_value=(None,False,'Daily Overpass safety budget reached'))
            await c._calculate()
            c.search_tiles.assert_not_awaited()
            c.last_result['reason']='Local search step limit reached; continuing next refresh'
            await c._calculate()
            c.search_tiles.assert_awaited_once()

    async def test_expired_maintenance_not_exhausted_after_seed_download(self):
        pts=[(47.940,56.36),(47.967,56.36),(47.965,56.36)]
        keys=sorted({point_tile(p) for p in pts})
        self.assertEqual(len(keys),2)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=TileCoverage(frozenset(keys)).area)
            c.tile_disk.write(keys[0], fixtures.record(keys[0], when=time.time()-8*86400))
            await c.search_tiles(pts)
            self.assertEqual(len(c.calls),1)
            self.assertTrue(c.tile_progress['search_pending'])
            self.assertFalse(c.tile_progress['search_exhausted'])
            self.assertEqual(c.tile_progress['tiles_expired'],1)

    async def test_cancellation_keeps_budget_charge_but_not_330_second_lock(self):
        c,mod=fixtures.DownloadTests().make(200,b'{}')
        started=asyncio.Event()
        class Response:
            async def __aenter__(self):
                started.set()
                await asyncio.Event().wait()
            async def __aexit__(self,*args): return False
        c.session.post=lambda *args,**kwargs:Response()
        task=asyncio.create_task(c.download_tile(tile_bbox(point_tile(BASE))))
        await started.wait()
        task.cancel()
        with self.assertRaises(asyncio.CancelledError): await task
        self.assertEqual(c.fetch_failures,0)
        self.assertEqual(len(c.budget_store.data['fetch_times']),1)
        self.assertGreater(c.next_fetch-time.time(),13)
        self.assertLessEqual(c.next_fetch-time.time(),15)
        self.assertEqual(c.budget_store.data['next_fetch'],c.next_fetch)

    async def test_last_reported_preferred_to_last_updated(self):
        c=object.__new__(fixtures.get_coordinator().MeetingCoordinator)
        c.settings={'max_gps_age_seconds':60};c.trackers=['a','b','c'];c.log=lambda *args:None
        now=datetime.now(timezone.utc)
        state=types.SimpleNamespace(state='home',attributes={'latitude':48.,'longitude':11.,'gps_accuracy':5},last_updated=now-timedelta(hours=2),last_reported=now)
        c.hass=types.SimpleNamespace(states={k:state for k in c.trackers})
        self.assertEqual(len(c.positions()),3)
        self.assertEqual(c.gps_metadata()['gps_age_status'],'fresh')
        state.last_reported=now-timedelta(seconds=61)
        with self.assertRaisesRegex(ValueError,'older'):c.positions()

    async def test_event_filter_reads_all_current_positions(self):
        c=object.__new__(fixtures.get_coordinator().MeetingCoordinator)
        c.settings={'person_count':3,'movement':5};c.trackers=['a','b','c'];c.log=lambda *args:None
        c.last_points=[BASE,east(15),east(100)]
        c.last_accuracy=[10]*3
        c.last_result={'within_tolerance':True,'search_pending':False,'routing_groups':[[1],[2],[3]],'speeds_kmh':[5.,5.,5.],'calculation_mode':'network'}
        requests=[]
        def schedule(hass,coro,name):requests.append(name);coro.close()
        c.config_entry=types.SimpleNamespace(async_create_background_task=schedule)
        async def refresh():pass
        c.async_request_refresh=refresh
        def state(p):return types.SimpleNamespace(state='home',attributes={'latitude':p[0],'longitude':p[1],'gps_accuracy':10})
        c.hass=types.SimpleNamespace(states={'a':state(east(3)),'b':state(east(15)),'c':state(east(100))})
        def event(key,old,new):return types.SimpleNamespace(data={'entity_id':key,'old_state':state(old),'new_state':state(new)})
        c._changed(event('a',BASE,east(3)))
        self.assertEqual(requests,[])
        c._changed(event('b',east(15),east(12)))
        self.assertEqual(len(requests),1) # both moves 3 m, together change membership
        c.last_result.update(calculation_mode='co_located',routing_groups=[[1,2,3]],within_tolerance=None)
        c.last_points=[BASE,east(4),east(9)]
        c.hass.states={'a':state(BASE),'b':state(east(4)),'c':state(east(9))}
        c._changed(event('c',east(9),east(9.3)))
        self.assertEqual(len(requests),1)
        c._changed(event('c',east(9), (True,11.)))
        self.assertEqual(len(requests),2)

    async def test_conflict_failure_reason_survives_area_limit(self):
        pts=[(47.940,56.36),(47.967,56.36),(47.965,56.36)]
        keys=sorted({point_tile(p) for p in pts})
        raw=fixtures.CoordinatorTests.road(pts,[(1,3),(3,2)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,raw,limit=TileCoverage(frozenset(keys)).area)
            older=[dict(e) for e in raw['elements']]
            older[0]['lat']+=.00001
            c.tile_disk.write(keys[0],fixtures.record(keys[0],older,when=time.time()-100))
            c.tile_disk.write(keys[1],fixtures.record(keys[1],raw['elements'],when=time.time()-1))
            c.download_tile=AsyncMock(side_effect=mod.FetchDeferred('specific quota reason'))
            orig=c.run_solver
            async def unverified(points,candidates=None):
                result,checked=await orig(points,candidates)
                if result:
                    result['within_tolerance']=False
                return result,checked
            c.run_solver=unverified
            _,_,reason=await c.search_tiles(pts)
            self.assertEqual(reason,'specific quota reason')
            self.assertTrue(c.tile_progress['search_pending'])
            self.assertFalse(c.tile_progress['search_exhausted'])



class CacheRegressions(unittest.TestCase):
    def test_batch_reserves_most_important_missing_cell(self):
        mod=fixtures.get_coordinator();k=point_tile(BASE)
        pool=[Candidate((k[0],k[1]+i),d,(2000,2000,2000)) for i,d in enumerate([500,900,950],1)]
        areas=[bbox_area(tile_bbox(c.key)) for c in pool]
        self.assertAlmostEqual(areas[0],areas[1],places=5)
        found={c.key:object() for c in pool[1:]}
        selected=list(mod.cached_expansions(pool,found,32,64))
        self.assertEqual(selected,pool[1:2])
        self.assertEqual(list(mod.cached_expansions(pool,found,32,32+areas[0]+.001)),[])
        # Higher-priority existing tile is allowed to use the last slot.
        self.assertEqual(list(mod.cached_expansions(pool,{pool[0].key:object()},32,32+areas[0]+.001)),pool[:1])

    def test_budget_sanitizer(self):
        mod=fixtures.get_coordinator();now=time.time()
        v=mod.sanitize_budget({'fetch_times':[now,None,'x',True,float('nan'),10**1000], 'downloads':[[now,1024],[now,None],None,[1,2,3],[True,1],[now,-1]],'fetch_failures':'bad','next_fetch':float('inf')})
        self.assertEqual(v['fetch_times'],[now]);self.assertEqual(v['downloads'],[[now,1024]])
        self.assertEqual(v['fetch_failures'],0);self.assertEqual(v['next_fetch'],0)
        self.assertEqual(mod.sanitize_budget(None)['downloads'],[])

    def test_walkable_and_obstacle_referenced_nodes_create_conflicts(self):
        k=point_tile(BASE);l=(k[0],k[1]+1)
        a={'type':'node','id':1,'lat':48.,'lon':11.};b={**a,'lat':48.001}
        n={'type':'node','id':2,'lat':48.02,'lon':11.}
        motorway={'type':'way','id':3,'nodes':[1,2],'tags':{'highway':'motorway'}}
        records={k:fixtures.record(k,[a,n,motorway]),l:fixtures.record(l,[b,n,motorway],when=2000)}
        self.assertEqual(merge_records(records,tile_bbox(k),'endpoint')['tile_conflicts'],1)
        foot={**motorway,'id':4,'tags':{'highway':'footway'}}
        records[k]['raw']['elements'].append(foot)
        out=merge_records(records,tile_bbox(k),'endpoint')
        self.assertEqual(out['tile_conflicts'],1)
        self.assertEqual({tuple(key) for key in out['tile_conflict_keys']},{k,l})

    def test_expert_null_and_unrecorded_diameter(self):
        from test_second_audit import load_ui
        flow,sensor,_=load_ui()
        self.assertEqual(flow.flatten({'name':'  Test  '}),{'name':'Test','pbf_path':'','pbf_index_dir':'','traffic_api_key':'','overpass_fallbacks':'auto'})
        self.assertIn('*',sensor.MeetingStatus._unrecorded_attributes)

    def test_prune_does_not_count_external_deletion(self):
        from tile_test.tiles import TileDisk
        from pathlib import Path
        k=point_tile(BASE)
        with tempfile.TemporaryDirectory() as td:
            disk=TileDisk(td,'endpoint')
            disk.write(k,fixtures.record(k))
            original=Path.unlink
            def externally_deleted(path,*args,**kwargs):
                original(path,*args,**kwargs)
                raise FileNotFoundError(path)
            with patch.object(Path,'unlink',externally_deleted):
                self.assertEqual(disk.prune(1,set()),0)
            self.assertEqual(disk.stats(),{'tile_cache_total':0,'tile_cache_size_bytes':0})


if __name__=='__main__':
    unittest.main()
