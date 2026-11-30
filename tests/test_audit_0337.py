"""Reproduce the v0.3.36 post-release audit failures."""
import asyncio
from collections import OrderedDict
import os
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import test_tiles as fixtures
from test_local_snap_recovery import KEY,CENTER,COVER,xy,s,w,n,e
from test_car_profile import raw, CAR_CAP_KMH
from test_mode_switches import init_modes
from test_traffic import Client,Session,Response,Run,Matcher,route,xyz,BASE
from test_traffic_refresh import ClockClient,two_tiles
from tile_test.routing import from_osm,solve,solve_zone,SnapError
from tile_test.driving import driving_profile,walking_profile,solve_profiles
from tile_test.snap_recovery import recover_local_snap,car_stop_reachability
from tile_test.search import Candidate,TileCoverage,prioritized,point_tile
from tile_test.graph_bounds import OpenNodeIndex
from tile_test.tiles import tile_bbox
from tile_test.bounds import select_time_result
from tile_test.uncertainty import offset_point


class SnapAudit(unittest.IsolatedAsyncioTestCase):
    async def test_two_closed_nearest_snaps_open_alternatives_are_not_sealed(self):
        a,b=xy(-300),xy(300)
        coords=[xy(-305),xy(-295),xy(295),xy(305),xy(-300,20),(xy(0,20)[0],w-.001),
                xy(300,20),(xy(0,20)[0],e+.001)]
        data=raw(coords,[((1,2),{}),((3,4),{}),((5,6),{}),((7,8),{})])
        g=from_osm(data)
        candidates=COVER.candidates([a,b],[1.,1.])
        recovery=recover_local_snap(g,COVER,[a,b],[1.,1.],100,candidates=candidates)
        self.assertTrue(recovery.pending)
        self.assertFalse(recovery.exhausted)
        self.assertEqual(recovery.isolated,(0,1))
        self.assertTrue({(KEY[0],KEY[1]-1),(KEY[0],KEY[1]+1)}<=set(recovery.frontier))
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=1000)
            init_modes(c,2)
            await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
            result,checked=await c.run_solver([a,b],candidates)
            self.assertIsNone(result)
            self.assertFalse(checked)
            self.assertTrue(c._fixed_progress['walking_snap_network_pending'])
            self.assertFalse(c.boundary_details['graph_no_route'])

    def test_failed_source_uses_own_radius(self):
        a=Candidate((1,1),1.,(200.,200.))
        b=Candidate((1,2),2.,(80.,80.))
        domains={'snap_m':(100.,500.)}
        self.assertEqual(prioritized([a,b],None,100,1,fixed_progress=domains),[b,a])
        self.assertEqual(prioritized([a,b],None,600,0,fixed_progress=domains),[b])

    async def test_walking_zone_expands_beyond_normal_radius(self):
        lat=CENTER[0];zone=(lat,e-.0027)
        a=(lat+.008,e-.008);outside=(a[0],e+.0005);end=(lat,e+.0005)
        data=raw([a,outside,end],[((1,2),{}),((2,3),{})])
        from test_tiles import subset_raw
        neighbor=(KEY[0],KEY[1]+1)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,data,limit=1000)
            init_modes(c,2);c.trackers=['person.a','zone.target'];c.stationary_modes=[False,True]
            c.settings['optimization_tolerance']=0
            for k in (KEY,neighbor):
                c.tile_disk.write(k,fixtures.record(k,subset_raw(data,tile_bbox(k))['elements'],when=time.time()))
            result,checked,reason=await c.search_tiles([a,zone])
            self.assertTrue(checked,reason)
            self.assertTrue(result['within_tolerance'])
            self.assertIn(neighbor,c.coverage().keys)
            self.assertGreater(result['zone_target_walk_seconds'][0],100.)
            self.assertEqual((result['latitude'],result['longitude']),zone)
            self.assertEqual(c.calls,[])
            self.assertIn('walking_snap_recovered',c.tile_progress)
            self.assertIn('gps_snap_network_pending',c.tile_progress)
            self.assertIn('local_tile_reads',c.tile_progress)

    async def test_mixed_recovery_excludes_unreachable_car_stop_island(self):
        pts=[xy(-300),xy(0),xy(300),xy(-8,25),xy(8,25)]
        data=raw(pts,[((1,2,3),{}),((4,5),{})])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.driver','person.walker'];c.car_modes=[True,False]
            c.settings['optimization_tolerance']=0
            await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
            self.assertTrue({4,5}<=set(c._profiles_cache[1]['car'].stops))
            result,checked=await c.run_solver([pts[0],xy(0,25)])
            self.assertIsNotNone(result)
            self.assertTrue(checked)
            self.assertTrue(result['walking_snap_recovered'])
            self.assertAlmostEqual(result['snap_m'][1],25.,places=3)

    def test_car_open_components_remain_possible_not_actual(self):
        lat=CENTER[0]
        pts=[(lat,w+.002),(lat,w-.001),(lat,e-.002),(lat,e+.001),xy(-8),xy(8)]
        g=driving_profile(raw(pts,[((1,2),{}),((3,4),{}),((5,6),{})])).graph
        idx=OpenNodeIndex.build(g,COVER)
        reachable,possible,frontier=car_stop_reachability(g,COVER,set(g.nodes),[{1:(0.,None),2:(1.,None)}],
                        idx.nodes,COVER.candidates([pts[0],pts[2]],[1.,1.]))
        self.assertEqual(reachable,{1,2})
        self.assertEqual(possible,{1,2,3,4})
        self.assertTrue(frontier)

    async def test_static_hysteresis_coherent_metadata(self):
        pts=[xy(-300),xy(0),xy(300)]
        data=raw(pts,[((1,2,3),{'maxspeed':'36'})])
        pp={'car':driving_profile(data),'walking':walking_profile(from_osm(data))}
        points=[pts[0],pts[2]];speeds=[CAR_CAP_KMH/3.6,1.]
        kw=dict(profiles=pp,points=points,modes=['car','walking'],speeds=speeds,max_snap=100,
                optimize_car_snaps=True,car_start_walk=(False,False))
        exact,_=solve_profiles(**kw)
        prior=offset_point((exact['latitude'],exact['longitude']),2.,90)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.driver','person.walker'];c.car_modes=[True,False]
            c.settings.update(speed_2=3.6,optimization_tolerance=5.)
            await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
            c.last_result={'latitude':prior[0],'longitude':prior[1],'travel_modes':['car','walking'],'calculation_mode':'network'}
            selected,checked=await c.run_solver(points)
            self.assertTrue(checked)
            self.assertTrue(selected['held_previous_point'])
            self.assertLessEqual(selected['optimality_gap_seconds'],5.)
            self.assertAlmostEqual(selected['car_drive_seconds'][0]+selected['car_start_walk_seconds'][0]+selected['car_start_snap_correction_seconds'][0],selected['individual_seconds'][0],places=7)
            self.assertAlmostEqual(selected['optimal_travel_seconds'],exact['travel_seconds'],places=6)

    async def test_poor_gps_does_not_overwrite_area_exhaustion(self):
        from test_variable_people import CoordinatorTests
        from unittest.mock import AsyncMock
        pts=[xy(-300),xy(300)]
        data=raw(pts,[((1,2),{})])
        for accuracy,failed,pending,expected in ((60.,False,False,'search_area_exhausted'),
                (None,False,False,'search_area_exhausted'),(60.,True,False,'snap_unresolved'),
                (5.,False,True,'snap_unresolved')):
            with self.subTest(accuracy=accuracy,failed=failed,pending=pending):
                with tempfile.TemporaryDirectory() as td:
                    c=CoordinatorTests().make(td,pts,[accuracy,5.],data)
                    init_modes(c,2);c.trackers=['person.driver','zone.target']
                    c.car_modes=[True,False];c.stationary_modes=[False,True]
                    await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
                    async def exhausted(*args,**kwargs):
                        c.tile_progress={'search_exhausted':True,'search_pending':False,
                                         'snap_failed_sources':[1] if failed else [],
                                         'gps_snap_network_pending':pending}
                        c.boundary_details={'graph_no_route':False}
                        return None,False,'Search area limit reached'
                    c.search_tiles=exhausted
                    result=await c._calculate()
                    self.assertEqual(result['status'],expected)

    async def test_missing_corridor_defers_expanded_zone_then_allows_it(self):
        a=xy(-200);zone=xy(250)
        data=raw([a,xy(-100),zone,xy(350)],[((1,2),{}),((3,4),{})])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.a','zone.target'];c.stationary_modes=[False,True]
            await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
            c._defer_wide_snap=True
            result,checked=await c.run_solver([a,zone])
            self.assertIsNone(result)
            self.assertTrue(c._fixed_progress['wide_snap_deferred'])
            self.assertFalse(c.boundary_details['graph_no_route'])
            self.assertEqual(c._fixed_progress['snap_m'],(100.,100.))
            c._defer_wide_snap=False
            await c.run_solver([a,zone])
            self.assertFalse(c._fixed_progress.get('wide_snap_deferred',False))
            self.assertEqual(c._fixed_progress['snap_m'],(100.,500.))


class TrafficAudit(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args):return fn(*args)

    async def test_witness_errors_survive_attempted_tile_filter(self):
        args,a,b,_=two_tiles();initial,bounds=solve_profiles(**args)
        for status in ('auth_disabled','http_401','http_403','budget_exhausted','ledger_error','backoff','fetch_error'):
            with self.subTest(status=status):
                client=ClockClient()
                async def fail(kind,tile,settings,**kwargs):
                    client.calls.append((kind,tile))
                    return None,status
                client.fetch=fail
                run=Run.for_refresh(client,{})
                _,_,meta,_=await route(client,{'traffic_strategy':'vector'},run,Matcher(args['profiles']['car']),
                    self.execute,args,initial,bounds,{0},full_snap_coverage=True,previous_witness=(('vector',a),('vector',b)))
                self.assertEqual(meta['traffic_reason'],status)

    async def test_cancelled_owner_does_not_cancel_shared_download(self):
        for owner_batch,join_batch in ((False,False),(True,False),(False,True),(True,True)):
            with self.subTest(owner_batch=owner_batch,join_batch=join_batch):
                began=asyncio.Event();release=asyncio.Event()
                class Slow(Response):
                    async def __aenter__(self):
                        began.set();await release.wait();return self
                client=Client(Session([Slow(b'')]),fixtures.FakeStore(),'test-key')
                tile=xyz(BASE);item=('vector',tile)
                async def fetch(batch):
                    if batch:
                        rows=await client.fetch_batch([item],{},remaining=10.)
                        return rows[0][2:4]
                    return await client.fetch(*item,{})
                a=asyncio.create_task(fetch(owner_batch));b=None
                try:
                    await asyncio.wait_for(began.wait(),3.)
                    b=asyncio.create_task(fetch(join_batch))
                    async with asyncio.timeout(3.):
                        while sum(client._waiters.values())!=2:await asyncio.sleep(.001)
                    a.cancel()
                    with self.assertRaises(asyncio.CancelledError):await a
                    self.assertEqual(sum(client._waiters.values()),1)
                    self.assertFalse(client._inflight[item].done())
                    release.set()
                    entry,status=await asyncio.wait_for(b,3.)
                    self.assertIsNotNone(entry)
                    self.assertEqual(status,'cache_hit')
                    self.assertEqual(client.used['vector'],1)
                    self.assertEqual(len(client.session.calls),1)
                    self.assertFalse(client._waiters)
                finally:
                    release.set()
                    for task in (a,b):
                        if task is not None and not task.done():task.cancel()
                    await asyncio.gather(*(t for t in (a,b) if t is not None),return_exceptions=True)
                    if client._purge_handle:client._purge_handle.cancel()

    async def test_cancel_last_waiter_drains_task(self):
        began=asyncio.Event();stopped=asyncio.Event()
        class Slow(Response):
            async def __aenter__(self):
                began.set()
                try:await asyncio.Event().wait()
                finally:stopped.set()
        c=Client(Session([Slow(b'')]),fixtures.FakeStore(),'test-key')
        task=asyncio.create_task(c.fetch('vector',xyz(BASE),{}))
        await asyncio.wait_for(began.wait(),3.)
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):await task
        self.assertTrue(stopped.is_set())
        self.assertFalse(c._waiters)
        self.assertFalse(c._inflight)
        if c._purge_handle:c._purge_handle.cancel()


class CacheAudit(unittest.IsolatedAsyncioTestCase):
    def test_access_touch_does_not_invalidate_decoded_memo(self):
        with tempfile.TemporaryDirectory() as td:
            disk=fixtures.TileDisk(td,'endpoint',touch_on_read=True)
            disk.write(KEY,fixtures.record(KEY,when=time.time()))
            os.utime(disk.path(KEY),(time.time()-7200,)*2)
            memo=OrderedDict()
            first=disk.read_many_cached([KEY],memo)[KEY]
            self.assertIn(KEY,memo)
            self.assertLess(time.time()-disk.path(KEY).stat().st_mtime,60.)
            with patch.object(disk,'read',wraps=disk.read) as read:
                self.assertIs(disk.read_many_cached([KEY],memo)[KEY],first)
                read.assert_not_called()
            disk.write(KEY,fixtures.record(KEY,when=time.time()+1))
            self.assertIsNot(disk.read_many_cached([KEY],memo)[KEY],first)

    async def test_local_batch_reconsiders_after_unavailable_cell(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=1000)
            keys=[(KEY[0],KEY[1]+i) for i in range(3)]
            for k in keys[1:]:
                c.tile_disk.write(k,{**fixtures.record(k,when=time.time()),'source':'pbf','pbf_version':'v'})
            c._pbf_version='v';c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:[False]*len(boxes))
            limit=TileCoverage(frozenset(keys[1:])).area+1e-6
            records={}
            self.assertEqual(await c.local_batch(records,keys,limit,8),2)
            self.assertEqual(set(records),set(keys[1:]))

    async def test_local_batch_reads_only_cells_that_fit(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=1000)
            keys=[(KEY[0],KEY[1]+i) for i in range(8)]
            for k in keys:c.tile_disk.write(k,{**fixtures.record(k,when=time.time()),'source':'pbf','pbf_version':'v'})
            c._pbf_version='v';c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:[True]*len(boxes))
            limit=TileCoverage(frozenset(keys[:2])).area+1e-6
            records={}
            with patch.object(c,'read_tiles',wraps=c.read_tiles) as read:
                self.assertEqual(await c.local_batch(records,keys,limit,8),2)
                self.assertEqual(sum(len(call.args[0]) for call in read.call_args_list),2)

    async def test_restore_traffic_for_walking_does_not_trigger_refresh(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            init_modes(c,2)
            c.traffic_client=SimpleNamespace(clock=lambda:123.)
            self.assertEqual(c.traffic_clock(),123.)
            generation=c._mode_generation
            c.set_traffic(0,True,restore=True)
            self.assertTrue(c.traffic_modes[0])
            self.assertEqual(c._mode_generation,generation)
            c.set_mode(0,'car',True)
            self.assertTrue(c.requested_traffic()[0])

    async def test_diagnostics_fields_and_unresolved_provisional_guard(self):
        from tile_test.const import DETAILS
        from tile_test.diagnostics import SAFE_FIELDS
        fields={'walking_snap_network_pending','gps_snap_network_pending','walking_snap_recovered','local_tile_reads'}
        self.assertTrue(fields<=set(DETAILS))
        self.assertTrue(fields<=set(SAFE_FIELDS))
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            # Check before any route formatting or listener access.
            for field in ('gps_snap_network_pending','walking_snap_network_pending'):
                self.assertFalse(c.publish_local_progress({field:True},[],{},1000.,1000.))
