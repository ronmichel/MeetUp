"""v0.3.11: exact append-only graph, batched PBF and safe recovery proofs."""
import asyncio
from datetime import datetime, timezone
import random
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import test_tiles as fixtures
from test_compact_pbf_review import write_fixture
from test_local_snap_recovery import island, xy, COVER, KEY, CENTER
import test_tenth_audit as movement_fixtures
from tile_test import pbf
from tile_test.routing import from_osm, nearest, radius_snaps, solve, distance
from tile_test.snap_recovery import recover_local_snap
from tile_test.search import TileCoverage, point_tile
from tile_test.tiles import tile_bbox, merge_records


class GraphPerformanceTests(unittest.TestCase):
    def test_incremental_matches_cold_graph_with_barriers_and_direction_changes(self):
        points=[xy(i*20) for i in range(7)]
        first=fixtures.CoordinatorTests.road(points[:4],[(1,2,3),(3,4)])
        first['elements'][2]['tags']={'barrier':'gate','access':'no'}
        first['elements'][-1]['tags']['oneway:foot']='yes'
        g=from_osm(first,incremental=True)
        nearest(g,xy(10),max_distance=100);old_index=g.spatial_index
        more=fixtures.CoordinatorTests.road(points,[(1,2,3),(3,4),(4,5,6,7),(3,4)])
        more['elements'][2]['tags']={'barrier':'gate','access':'no'}
        more['elements'][8]['tags']['oneway:foot']='yes'
        cold=from_osm(more);delta=from_osm(more,g,True)
        self.assertIs(delta._osm_parent_token,g._osm_token)
        self.assertEqual(delta.nodes,cold.nodes);self.assertEqual(delta.edges,cold.edges)
        self.assertIs(delta.spatial_index[3],old_index)
        for i in range(7):
            p=xy(i*20+3,2)
            self.assertEqual(nearest(delta,p),nearest(cold,p))
            self.assertEqual(nearest(delta,p),nearest(delta,p,indexed=False))
            self.assertEqual(radius_snaps(delta,p,100,directed_endpoints=True),radius_snaps(cold,p,100,directed_endpoints=True))
        self.assertEqual(solve(delta,[points[3],points[6]],speeds=(1,1)),solve(cold,[points[3],points[6]],speeds=(1,1)))
        # A changed barrier tag invalidates the exact append-only proof.
        changed={'elements':[dict(e) for e in more['elements']]}
        changed['elements'][2]['tags']={'barrier':'gate','access':'yes'}
        rebuilt=from_osm(changed,delta,True)
        self.assertFalse(hasattr(rebuilt,'_osm_parent_token'))
        self.assertEqual(rebuilt.edges,from_osm(changed).edges)

    def test_spatial_index_matches_exhaustive_across_many_cells(self):
        rng=random.Random(311)
        points=[(47.8+rng.random()*.5,11.1+rng.random()*.5) for _ in range(220)]
        raw=fixtures.CoordinatorTests.road(points,[(i,i+1) for i in range(1,len(points))])
        graph=from_osm(raw)
        for _ in range(30):
            p=(47.8+rng.random()*.5,11.1+rng.random()*.5)
            self.assertEqual(nearest(graph,p),nearest(graph,p,indexed=False))

    def test_recovery_stable_and_competing_open_alternative_not_stable(self):
        raw,points=island();g=from_osm(raw)
        stable=recover_local_snap(g,COVER,points,(1,1,1),100,prove_stable=True)
        self.assertTrue(stable.stable);self.assertIsNotNone(stable.choices)
        # Main road and a closer competing alternative are open on opposite
        # sides; future tiles could join them. The closer alternative must
        # remain unresolved until we examine the relevant open boundaries.
        a,b,c,d,e=raw['elements'][:5]
        s,w,n,x=tile_bbox(KEY)
        main_out={'type':'node','id':6,'lat':CENTER[0],'lon':w-.0005}
        other_near={'type':'node','id':7,'lat':xy(0,20)[0],'lon':xy(0,20)[1]}
        other_out={'type':'node','id':8,'lat':xy(0,20)[0],'lon':x+.0005}
        extra=[main_out,other_near,other_out,
               {'type':'way','id':901,'nodes':[6,1],'tags':{'highway':'footway'}},
               {'type':'way','id':902,'nodes':[7,8],'tags':{'highway':'footway'}}]
        open_graph=from_osm({'elements':raw['elements']+extra})
        pending=recover_local_snap(open_graph,COVER,[points[0],points[2]],(1,1),100,prove_stable=True)
        self.assertIsNone(pending.choices)
        self.assertTrue(pending.pending)
        self.assertFalse(pending.stable)

    def test_side_bounds_cache_exact(self):
        p=[xy(-300),xy(300)];speeds=(1.,1.)
        cache={}
        a=COVER.candidates(p,speeds,side_cache=cache)
        self.assertEqual(a,COVER.candidates(p,speeds))
        cover=TileCoverage(COVER.keys|{(KEY[0],KEY[1]+1)})
        self.assertEqual(cover.candidates(p,speeds,side_cache=cache),cover.candidates(p,speeds))


class LocalPerformanceTests(unittest.IsolatedAsyncioTestCase):
    async def test_corridor_batches_and_gps_retry_allow_local_only(self):
        start=(47.9675,56.36);end=(48.15,56.46)
        pts=[(start[0]+(end[0]-start[0])*i/100,start[1]+(end[1]-start[1])*i/100) for i in range(101)]
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf'
            write_fixture(path,[(i+1,*point,{}) for i,point in enumerate(pts)],[(1000+i,[i,i+1],{'highway':'footway'}) for i in range(1,len(pts))])
            c,mod=fixtures.CoordinatorTests().make(td,limit=64)
            c.settings.update(person_count=2,pbf_max_area=1024,endpoint='https://example.invalid/api')
            c.pbf_provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            self.assertTrue(c.pbf_provider.prepare());c._pbf_ready=True
            c._pbf_version=c.pbf_provider.probe();c.download_tile=type(c).download_tile.__get__(c)
            c._recheck_cache_only=True
            r,_,reason=await c.search_tiles([start,end])
            self.assertIsNotNone(r,reason);self.assertTrue(r['within_tolerance'],reason)
            self.assertLessEqual(c.tile_progress['search_evaluations'],4)
            self.assertGreater(c.tile_progress['local_search_batches'],0)
            self.assertGreater(c.coverage().area,64);self.assertEqual(c.fetch_times,[])
            self.assertLess(abs(r['travel_seconds']-distance(start,end)/(5/3.6)/2),5)
            with self.assertRaisesRegex(mod.FetchDeferred,'GPS changed during refresh'):
                await c.download_tile(tile_bbox(point_tile((46.,9.))))

    async def test_local_batch_does_not_fetch_http_and_obeys_combined_area(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,limit=64)
            keys=[KEY,(KEY[0],KEY[1]+1),(KEY[0],KEY[1]+2)]
            records={};calls=[]
            def tile(box,max_bytes,build):
                key=next(k for k in keys if tile_bbox(k)==box);calls.append(key)
                return {**fixtures.record(key,when=time.time()),'source':'pbf','pbf_version':'test'}
            c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:[b!=tile_bbox(keys[0]) for b in boxes],tile=tile)
            c._pbf_version='test'
            limit=TileCoverage(frozenset({keys[1]})).area+.000001
            self.assertEqual(await c.local_batch(records,keys,limit,8),1)
            self.assertEqual(calls,[keys[1]]);self.assertEqual(set(records),{keys[1]});self.assertEqual(c.calls,[])

    async def test_recovery_memo_skips_repeated_failed_solver_on_expansion(self):
        raw,points=island()
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,limit=1024)
            rec={**fixtures.record(KEY,raw['elements'],when=time.time()),'source':'pbf','pbf_version':'v'}
            await c.activate({KEY:rec})
            result,checked=await c.run_solver(points)
            self.assertTrue(result['within_tolerance']);self.assertTrue(c._local_recovery_memo[3].stable)
            k=(KEY[0],KEY[1]+1);extra={**fixtures.record(k,when=time.time()+1),'source':'pbf','pbf_version':'v'}
            await c.activate({KEY:rec,k:extra})
            with patch.object(mod,'recover_local_snap',side_effect=AssertionError('stable alternatives must be reused')):
                with patch.object(mod,'solve',wraps=mod.solve) as solver:
                    new,checked=await c.run_solver(points)
                    self.assertEqual(solver.call_count,1)
            self.assertEqual(new['snap_m'],result['snap_m']);self.assertAlmostEqual(new['travel_seconds'],result['travel_seconds'])
            self.assertTrue(c.boundary_details['graph_checked'])

    async def test_accuracy_only_no_retry(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=movement_fixtures.MovementRegressionTests().make(td);c._pbf_ready=True
            orig=c._calculate;calls=[]
            async def calculate():
                data=await orig();calls.append(1)
                data['uncertainty_status']='graph_too_large'
                c.hass.states[c.trackers[-1]].attributes['gps_accuracy']=12
                return data
            c._calculate=calculate
            result=await c._refresh_locked()
            self.assertEqual(len(calls),1);self.assertEqual(result['input_gps_accuracy_m'][-1],12)
            self.assertTrue(result['route_available'])

    async def test_accuracy_change_that_changes_groups_still_retries(self):
        import test_ninth_audit as gps_fixtures
        from test_proximity import east
        with tempfile.TemporaryDirectory() as td:
            points=[east(100),east(103),east(600)]
            c=gps_fixtures.GPSTests().make(td,points,[5,100,5]);c._pbf_ready=True
            now=datetime.now(timezone.utc)
            c.hass.states={t:SimpleNamespace(state='home',attributes={'latitude':p[0],'longitude':p[1],'gps_accuracy':a},last_updated=now) for t,p,a in zip(c.trackers,points,[5,100,5])}
            c.positions=type(c).positions.__get__(c)
            orig=c._calculate;calls=[]
            async def calculate():
                data=await orig();calls.append(1)
                data['uncertainty_status']='graph_too_large'
                c.hass.states[c.trackers[1]].attributes['gps_accuracy']=5
                return data
            c._calculate=calculate
            result=await c._refresh_locked()
            self.assertEqual(len(calls),2);self.assertEqual(result['routing_groups'],[[1,2],[3]])
            self.assertTrue(result['route_available'])

    async def test_provisional_publication_checks_gps_and_modes(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=movement_fixtures.MovementRegressionTests().make(td)
            points=c.positions();acc=list(c.gps_accuracy)
            c._refresh_input=(tuple(points),tuple(acc));c.last_points=points
            _,groups=c.make_groups(points,acc,c.model_speeds())
            c._routing_context=(groups,tuple(v/3.6 for v in c.model_speeds()))
            c._mode_snapshot=c.requested_modes();c._traffic_snapshot=c.requested_traffic();c._mode_generation=0;c._mode_generation_snapshot=0
            result,_,_=await c.search_tiles(list(groups.points))
            self.assertIsNotNone(result)
            result={**result,'within_tolerance':False,'optimality_gap_seconds':1.}
            seen=[];c.async_update_listeners=lambda:seen.append(c.data)
            self.assertTrue(c.publish_local_progress(result,list(groups.points),c.active_records,1024,64))
            self.assertTrue(seen[-1]['route_available']);self.assertFalse(seen[-1]['within_tolerance'])
            self.assertNotIn('departure_timestamps',seen[-1]);self.assertTrue(seen[-1]['search_pending'])
            c._mode_generation+=1
            self.assertFalse(c.publish_local_progress(result,list(groups.points),c.active_records,1024,64));self.assertEqual(len(seen),1)
