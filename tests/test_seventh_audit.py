"""Regression checks for the 0.1.17 audit changes."""
import json
import math
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, patch

import test_tiles as fixtures
import test_proximity as proximity
from test_second_audit import CountingStore
from tile_test import uncertainty
from tile_test.bounds import select_time_result
from tile_test.search import Candidate, TileCoverage, point_tile, relevant_candidates
from tile_test.tiles import tile_bbox


class DiagnosticsTests(unittest.TestCase):
    def test_fixed_uncertainty_labels_all_early_returns(self):
        points = [proximity.BASE, proximity.east(100)]
        for speeds, method in (((0., 1.), 'gps_fixed_target_scenarios'),
                               ((1., 1.), 'gps_network_scenarios_v2')):
            for count, accuracy, status in ((0, [None, 10], 'missing_gps_accuracy'),
                    (100001, [10, 10], 'graph_too_large'),
                    (0, [100000, 10], 'gps_accuracy_too_large')):
                with self.subTest(method=method, status=status):
                    graph = types.SimpleNamespace(edges=range(count))
                    out = uncertainty.estimate(graph, None, points, accuracy, {}, speeds, 100)
                    self.assertEqual(out['uncertainty_method'], method)
                    self.assertEqual(out['uncertainty_status'], status)
                    self.assertEqual(out['uncertainty_scenarios'], 0)

    def test_ranked_bounds_do_not_mutate_certificate_inputs(self):
        a = Candidate((1, 1), 50., (100.,)*3, (math.inf, 91., 50.))
        b = Candidate((1, 2), 65., (100.,)*3, (math.inf, 65., 80.))
        result = {'optimal_travel_seconds':100., 'individual_seconds':[0.,100.,95.], 'snap_m':[0.]*3}
        ranked = relevant_candidates([a,b], result, (0.,1.,1.), 10.)
        self.assertEqual([c.lower_cost for c in ranked], [65.,91.])
        self.assertEqual(a.lower_cost, 50.)
        self.assertEqual(a.source_lower_seconds, (math.inf,91.,50.))

    def test_exact_certificate_not_relaxed_by_display_epsilon(self):
        points = [proximity.BASE, proximity.east(50)]
        speeds = (0.,1.)
        exact = {'latitude':points[0][0], 'longitude':points[0][1],
                 'travel_seconds':100., 'individual_seconds':[0.,100.],
                 'distance_m':100., 'snap_m':[0.,0.]}
        c = Candidate((1,1),102.-5e-9, (100.,)*2, (math.inf,102.-5e-9))
        coverage = TileCoverage(frozenset(map(point_tile, points)))
        detail = coverage.certificate(points,exact,[c],speeds=speeds)
        self.assertFalse(detail['checked'])
        selected = select_time_result(exact,points,detail,0.,speeds)
        self.assertTrue(selected['within_tolerance'])
        self.assertGreater(selected['optimality_gap_seconds'],0.)
        self.assertLess(selected['lower_bound_seconds'],100.)

    def test_translation_structure_and_brand(self):
        root = Path(__file__).resolve().parents[1]/'custom_components'/'meetup'
        def keys(obj, prefix=()):
            if isinstance(obj,dict):
                for k,v in obj.items(): yield from keys(v, prefix+(k,))
            else: yield prefix
        base = json.loads((root/'strings.json').read_text())
        for path in ('translations/de.json','translations/en.json'):
            translated = json.loads((root/path).read_text())
            self.assertEqual(set(keys(base)),set(keys(translated)))
            self.assertEqual(translated['config']['step']['user']['title'],'MeetUp')
            self.assertIn('invalid_speed',translated['config']['error'])
            self.assertIn('invalid_speed',translated['options']['error'])


class CoordinatorAuditTests(unittest.IsolatedAsyncioTestCase):
    def setup_road(self):
        pts=[(47.951,56.366),(47.951,56.367),(47.951,56.368)]
        return pts, fixtures.CoordinatorTests.road(pts,[(1,2),(2,3)])

    async def test_no_expansion_diagnostic_after_tolerance_or_exhaustion(self):
        pts,raw=self.setup_road()
        key=point_tile(pts[0]); neighbor=(key[0],key[1]+1)
        candidate=Candidate(neighbor,50.,(100.,)*3,(math.inf,91.,50.))
        for within,limit,expected in ((True,100,None),(False,4,None),(False,100,91.)):
            with self.subTest(within=within,limit=limit), tempfile.TemporaryDirectory() as td:
                c,_=fixtures.CoordinatorTests().make(td,raw,limit=limit)
                c.stationary_modes=[True,False,False]
                c.settings.update(speed_1=5,speed_2=3.6,speed_3=3.6)
                # Isolate the search orchestration from the independently tested solver.
                r={'within_tolerance':within,'optimal_travel_seconds':100.,
                   'individual_seconds':[0.,100.,95.],'snap_m':[0.]*3}
                c.run_solver=AsyncMock(return_value=(r,False))
                with patch.object(TileCoverage,'candidates',return_value=[candidate]):
                    await c.search_tiles(pts)
                self.assertEqual(c.tile_progress['search_next_lower_seconds'],50.)
                self.assertEqual(c.tile_progress['search_next_relevant_lower_seconds'],expected)
                self.assertEqual(c.tile_progress['search_pending'],not within and limit==100)

    async def test_same_index_refresh_writes_only_once_and_retries_failure(self):
        pts,raw=self.setup_road()
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw)
            c.store=CountingStore()
            await c.search_tiles(pts)
            self.assertEqual(c.store.saves,1)
            key=point_tile(pts[0]); old=c.graph
            record=fixtures.record(key,raw['elements'],when=time.time()-8*86400)
            await c.persist_tile(key,record); await c.activate({key:record})
            self.assertIsNot(c.graph,old)
            await c.search_tiles(pts) # real expiry refresh of the same key
            self.assertEqual(c.store.saves,1)
            self.assertEqual(len(c.calls),2)
            # A failed save must not be mistaken for a committed index.
            c._saved_active_index=None
            with patch.object(c.store,'async_save',AsyncMock(side_effect=OSError('disk busy'))):
                await c.save_active()
            self.assertIsNone(c._saved_active_index)
            await c.save_active(); await c.save_active()
            self.assertEqual(c.store.saves,2)

    async def test_stable_reuse_retries_unsaved_index(self):
        pts,raw=self.setup_road()
        with tempfile.TemporaryDirectory() as td:
            c=proximity.CoordinatorProximityTests().coordinator(td,pts,[4]*3,raw)
            c.store=CountingStore()
            with patch.object(c.store,'async_save',AsyncMock(side_effect=OSError('disk busy'))):
                result=await c._calculate()
            self.assertTrue(result['within_tolerance'])
            self.assertIsNone(c._saved_active_index)
            graph=c.graph
            await c._calculate()
            self.assertEqual(c.store.saves,1)
            self.assertIs(c.graph,graph)
            self.assertEqual(len(c.calls),1)

    async def test_distant_restart_skips_old_graph_and_retains_disk(self):
        pts,raw=self.setup_road()
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw)
            await c.search_tiles(pts)
            old_key=point_tile(pts[0]); index=c.store.data
            new=[(52.,13.),(52.,13.001),(52.,13.002)]
            new_raw=fixtures.CoordinatorTests.road(new,[(1,2),(2,3)])
            restart,_=fixtures.CoordinatorTests().make(td,new_raw)
            restart.loaded=False;restart.store=CountingStore();restart.store.data=index
            with patch.object(restart,'read_tiles',AsyncMock(side_effect=AssertionError('old tiles read'))), \
                 patch.object(restart,'activate',AsyncMock(side_effect=AssertionError('old graph rebuilt'))):
                await restart.load_cache(new)
            self.assertIsNone(restart.graph)
            self.assertTrue(restart.tile_disk.path(old_key).is_file())
            result,_,_=await restart.search_tiles(new)
            self.assertIsNotNone(result)
            self.assertEqual(restart.store.saves,1)
            self.assertTrue(restart.tile_disk.path(old_key).is_file())

    async def test_near_restart_restores_graph_without_index_write(self):
        pts,raw=self.setup_road()
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw)
            await c.search_tiles(pts)
            restart,_=fixtures.CoordinatorTests().make(td,raw)
            restart.loaded=False;restart.store=CountingStore();restart.store.data=c.store.data
            await restart.load_cache(pts)
            self.assertIsNotNone(restart.graph)
            await restart.search_tiles(pts)
            self.assertEqual(restart.calls,[])
            self.assertEqual(restart.store.saves,0)

    async def test_adjacent_restart_preserves_warm_start(self):
        pts,raw=self.setup_road()
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw)
            await c.search_tiles(pts)
            key=point_tile(pts[0]); neighbor=(key[0],key[1]+1)
            south,west,north,east=tile_bbox(neighbor)
            nearby=[pts[0],pts[1],((south+north)/2,(west+east)/2)]
            restart,_=fixtures.CoordinatorTests().make(td,raw)
            restart.loaded=False;restart.store=CountingStore();restart.store.data=c.store.data
            await restart.load_cache(nearby)
            self.assertIsNotNone(restart.graph)
            self.assertIn(key,restart.active_records)
            self.assertEqual(restart.store.saves,0)

    async def test_uncertainty_error_preserves_fixed_method_and_route(self):
        pts,raw=self.setup_road()
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,raw)
            c.stationary_modes=[True,False,False]
            c.settings.update(speed_1=5,speed_2=5,speed_3=5)
            result,_,_=await c.search_tiles(pts)
            with patch.object(mod,'estimate',side_effect=RuntimeError('simulated failure')):
                out=await c.uncertainty(pts,result,[5]*3)
            self.assertEqual(out['uncertainty_status'],'error')
            self.assertEqual(out['uncertainty_method'],'gps_fixed_target_scenarios')
            self.assertTrue(result['within_tolerance'])

    async def test_conflict_cooldown_pruned_at_access_not_early(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            now=10000.; a,b,d=(1,1),(1,2),(1,3)
            c.conflict_attempts={a:now-3601,b:now-3600,d:now-10}
            c.cache={'tile_conflict_keys':[list(b)]}
            self.assertFalse(c.repair_pending(now))
            self.assertEqual(c.conflict_attempts,{b:now-3600,d:now-10})
            self.assertTrue(c.repair_pending(now+1))
            self.assertEqual(c.conflict_attempts,{d:now-10})

    async def test_co_located_does_not_expose_old_expansion(self):
        with tempfile.TemporaryDirectory() as td:
            c=proximity.CoordinatorProximityTests().coordinator(td,[proximity.BASE]*3,[4]*3)
            c.tile_progress={'search_next_relevant_lower_seconds':50.}
            result=await c._calculate()
            self.assertEqual(result['status'],'co_located')
            self.assertIsNone(result['search_next_relevant_lower_seconds'])
