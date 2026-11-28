"""Fifth audit regressions: partial routes, batched fixed targets and HA state."""
from osm_fixtures import coverage_for_bbox
import asyncio
from datetime import datetime, timezone
from itertools import permutations
import math
import random
import tempfile
import types
import unittest
from unittest.mock import AsyncMock, patch

import test_tiles as fixtures
from test_second_audit import CountingStore, load_ui
from test_proximity import BASE, east
from test_travel_time import graph
from tile_test import routing, uncertainty
from tile_test.bounds import fixed_individual_lower, select_time_result
from tile_test.search import Candidate, TileCoverage, point_tile, prioritized, relevant_candidates, SAFETY_M, cell_sides
from tile_test.tiles import tile_bbox


class PartialFixedTests(unittest.TestCase):
    def test_partial_sources_only_and_snap_priority(self):
        points = [BASE, east(200), east(8000)]
        g = graph({0: BASE, 1: east(200), 2: east(8000), 3: east(8100)}, [(0,1),(2,3)])
        for order in permutations(range(3)):
            progress = {}
            speeds = tuple((0.,1.,2.)[i] for i in order)
            self.assertIsNone(routing.solve(g, [points[i] for i in order], speeds=speeds, fixed_progress=progress))
            self.assertEqual(progress['unreachable'], (order.index(2),))
        near = Candidate((1,1), 100., (100.,)*3, (math.inf,100.,5000.))
        bridge = Candidate((1,2), 1500., (100.,)*3, (math.inf,3000.,1500.))
        p = {'unreachable': (2,), 'snap_m': (0.,)*3}
        self.assertEqual(prioritized([near,bridge],None,100,fixed_progress=p)[0].key, bridge.key)
        # A nearer missing snap cannot be ignored just because its current
        # route is connected; the model could change when that cell is loaded.
        snap = Candidate((1,3), 10., (1.,100.,100.), (math.inf,10.,9000.))
        self.assertEqual(prioritized([near,bridge,snap],None,100,fixed_progress=p)[0].key, snap.key)

    def test_source_specific_safety(self):
        pts = [BASE,east(100),east(200)]
        speeds = (0.,.25,3.)
        costs = (0.,400.,500.)
        b = (math.inf,1000.,505.)
        result = {'optimal_travel_seconds':500.,'individual_seconds':costs,'snap_m':[0.]*3}
        c = Candidate((1,1),505.,(100.,)*3,b)
        self.assertFalse(relevant_candidates([c],result,speeds,0.))
        lower = fixed_individual_lower(pts,speeds,costs,b,tuple(SAFETY_M/v if v else 0 for v in speeds))
        self.assertEqual(max(lower),500.)


class ExpansionTests(unittest.IsolatedAsyncioTestCase):
    async def test_missing_middle_tile_selected_before_near_connected_pair(self):
        k = point_tile((47.951,56.366)); middle=(k[0]+1,k[1]); far=(k[0]+2,k[1])
        s,w,n,e=tile_bbox(k); bs,bw,bn,be=tile_bbox(middle); cs,cw,cn,ce=tile_bbox(far)
        lon=(w+e)/2
        points=[(s+.003,lon),(s+.005,lon),(cs+.01,lon)]
        roadpoints=points+[(bs+.005,lon),(bn-.005,lon)]
        raw=fixtures.CoordinatorTests.road(roadpoints,[(1,2),(2,4),(4,5),(5,3)])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=100)
            c.stationary_modes=[True,False,False]
            c.settings.update(speed_1=5,speed_2=5,speed_3=5,optimization_tolerance=0)
            for _ in range(3):
                r,checked,reason=await c.search_tiles(points)
            self.assertEqual(c.calls,[tile_bbox(k),tile_bbox(far),tile_bbox(middle)])
            self.assertIsNotNone(r,reason)
            self.assertEqual(c.tile_progress['fixed_unreachable_sources'],[])
            self.assertIsNotNone(c.tile_progress['search_next_lower_seconds'])
            # Convergence need not occur in only three tiles; but the first
            # missing connectivity tile must have been chosen immediately.
            expected=routing.solve(routing.from_osm(raw),points,speeds=(0,5/3.6,5/3.6))
            self.assertAlmostEqual(r['travel_seconds'],expected['travel_seconds'],places=6)

    async def test_manual_services_invalidate_schedule(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c._maintenance_lock=asyncio.Lock();c.store=CountingStore()
            c.async_request_refresh=AsyncMock()
            c._schedule_snapshot={'meeting_timestamp':'old'}
            await c.force_recalculate()
            self.assertIsNone(c._schedule_snapshot)
            c._schedule_snapshot={'meeting_timestamp':'old'}
            await c.clear_cached_maps()
            self.assertIsNone(c._schedule_snapshot)
            self.assertEqual(c.async_request_refresh.await_count,2)

    async def test_trim_keeps_connected_cache_and_headroom(self):
        mod=fixtures.get_coordinator()
        k=point_tile(BASE); old={(k[0],k[1]+i) for i in range(5)}
        seed=(k[0],k[1]+5); b=tile_bbox(seed); points=[((b[0]+b[2])/2,(b[1]+b[3])/2)]
        limit=TileCoverage(frozenset(old)).area
        keys=mod.trim_active_tiles(old|{seed},{seed},points,limit)
        self.assertIn(seed,keys); self.assertGreater(len(keys),1)
        self.assertLess(TileCoverage(frozenset(keys)).area,limit-15.9)
        self.assertEqual(keys,{(k[0],k[1]+i) for i in range(6-len(keys),6)})


class BatchTests(unittest.TestCase):
    def test_exact_batch_vs_individual_and_nine_searches(self):
        points=[east(100),east(400),east(800)]; speeds=(1.,0.,2.)
        g=graph({0:BASE,1:east(1000)},[(0,1)])
        cases=list(uncertainty.scenarios(points,[5.,10.,20.]))
        expected=[routing.solve_fixed(g,q,speeds,trace=False) for q in cases]
        with patch.object(routing,'reverse_distances',wraps=routing.reverse_distances) as calls:
            actual=list(routing.fixed_scenario_costs(g,cases,speeds))
        self.assertEqual(calls.call_count,9)
        self.assertEqual(len(actual),56)
        for a,b in zip(actual,expected):
            for x,y in zip(a['individual_seconds'],b['individual_seconds']): self.assertAlmostEqual(x,y,places=6)
        nominal=select_time_result(routing.solve(g,points,speeds=speeds),points,{'checked':True},0,speeds)
        with patch.object(routing,'reverse_distances',wraps=routing.reverse_distances) as calls:
            r=uncertainty.estimate(g,coverage_for_bbox((47.8,10.8,48.1,11.6)),points,[5,10,20],nominal,speeds,100)
        self.assertEqual(r['uncertainty_status'],'estimated');self.assertEqual(calls.call_count,9)
        self.assertEqual(r['uncertainty_scenarios'],56)

    def test_random_directed_batches_and_unreachable(self):
        rng=random.Random(114)
        for _ in range(30):
            nodes={i:(48+.001*(i//3),11+.001*(i%3)) for i in range(9)}
            links=[(i,j,*rng.choice([(True,True),(True,False),(False,True)])) for i in nodes for j in nodes if i<j and (j-i==3 or (j-i==1 and j//3==i//3)) and rng.random()<.85]
            g=graph(nodes,links)
            avail=sorted({n for link in links for n in link[:2]})
            if len(avail)<3:continue
            points=[nodes[i] for i in rng.sample(avail,3)]; speeds=[1.,2.,3.];speeds[rng.randrange(3)]=0
            cases=list(uncertainty.scenarios(points,[2.,3.,4.]))
            results=list(routing.fixed_scenario_costs(g,cases,speeds))
            for q,a in zip(cases,results):
                b=routing.solve_fixed(g,q,speeds,trace=False)
                if b is None:self.assertIsNone(a)
                else:
                    self.assertIsNotNone(a)
                    for x,y in zip(a['individual_seconds'],b['individual_seconds']):self.assertAlmostEqual(x,y,places=6)

    def test_snap_cache_is_lru(self):
        g=graph({0:BASE,1:east(1000)},[(0,1)])
        routing.nearest(g,BASE)
        for i in range(1,258):
            routing.nearest(g,BASE)
            routing.nearest(g,east(i))
        self.assertIn(BASE,g.snap_cache);self.assertNotIn(east(1),g.snap_cache)
        self.assertEqual(len(g.snap_cache),256)

    def test_two_barrier_segment_can_be_used_without_crossing_barriers(self):
        raw=fixtures.CoordinatorTests.road([BASE,east(100),east(200),east(300)],[(1,2),(2,3),(3,4)])
        for el in raw['elements']:
            if el['type']=='node' and el['id'] in (2,3):el['tags']={'barrier':'gate','foot':'no'}
        g=routing.from_osm(raw)
        self.assertIsNotNone(routing.solve(g,[east(130),east(170)],speeds=(1.,1.)))
        self.assertIsNone(routing.solve(g,[east(130),east(250)],speeds=(1.,1.)))


class PublicationTests(unittest.TestCase):
    def test_numerical_noise_and_display_only_distances(self):
        mod=fixtures.get_coordinator()
        data={'optimality_gap_seconds':10.000000000000002,'lower_bound_seconds':20.000000000000004,'upper_bound_seconds':30.000000000000004,'individual_m':[10.12345,2.,0.], 'snap_m':[.12345,0.,0.], 'snap_clearance_m':[math.inf,20.12345,5.], 'distance_m':10.12345}
        out=mod.publication_data(data)
        self.assertEqual(out['optimality_gap_seconds'],10.)
        self.assertEqual(out['upper_bound_seconds'],30.)
        self.assertEqual(out['lower_bound_seconds'],20.)
        self.assertEqual(out['individual_m'],[10.12,2.,0.]);self.assertEqual(out['snap_m'][0],.12)
        self.assertEqual(out['snap_clearance_m'],[None,20.12,5.])
        self.assertEqual(data['distance_m'],10.12345)
        self.assertEqual(mod.publication_data({'optimality_gap_seconds':1.4e-14})['optimality_gap_seconds'],0.)
        self.assertEqual(mod.publication_data({'optimality_gap_seconds':10.00001})['optimality_gap_seconds'],10.001)

    def test_stationary_unknown_invalid_timestamps_and_marker_flag(self):
        mod=fixtures.get_coordinator();_,sensor,tracker=load_ui()
        now=datetime(2026,11,25,tzinfo=timezone.utc)
        c=types.SimpleNamespace(trackers=['a','b','c'],data=mod.add_schedule({'speeds_kmh':[0,5,5],'individual_seconds':[0.,5.,10.]},now))
        e=types.SimpleNamespace(entry_id='e',title='meeting')
        stationary=sensor.DepartureTimestamp(c,e,0)
        self.assertFalse(stationary.available);self.assertIsNone(stationary.native_value)
        for val in (None,123,'broken','2026-11-25T00:00:00'):
            self.assertIsNone(sensor.ScheduleTimestamp.parse(val))
        c.data={'latitude':BASE[0],'longitude':BASE[1],'status':'no_common_path','fixed_target':True}
        marker=tracker.MeetingTracker(c,e)
        self.assertTrue(marker.available)
        self.assertFalse(marker.extra_state_attributes['route_available'])
        self.assertFalse(stationary.available)
        self.assertIn('*',marker._unrecorded_attributes)

    def test_top_level_numeric_errors(self):
        flow,_,_=load_ui()
        data={'person_count':3,'tracker_1':'person.a','tracker_2':'person.b','tracker_3':'person.c','endpoint':'https://example.org/api'}
        for k,v in [('interval',0),('movement',-1),('optimization_tolerance',301)]:
            self.assertEqual(flow.validate({**data,k:v}),{k:'invalid_number'})
