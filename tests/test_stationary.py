"""Fixed-target shortest paths, stationary grouping and native timestamps."""
from osm_fixtures import coverage_for_bbox
from datetime import datetime, timezone, timedelta
from heapq import heappop, heappush
import math
import random
import tempfile
import unittest
from unittest.mock import AsyncMock, patch
import types

import test_tiles as fixtures
from test_proximity import BASE, east
import test_proximity as proximity_fixtures
from test_travel_time import graph
from test_second_audit import load_ui
from tile_test.routing import solve, snap, distance
from tile_test.proximity import group_positions, anchor_groups
from tile_test.bounds import geometric_lower_seconds, weighted_side_bounds, select_time_result
from tile_test.uncertainty import offset_point, estimate
from tile_test.search import TileCoverage, point_tile


def reference_fixed(g, points, speeds):
    """Independent forward Dijkstra per mobile source on split graph."""
    g, starts, offsets = snap(g, points, 100)
    target = speeds.index(0)
    result = []
    for i, v in enumerate(speeds):
        if not v:
            result.append(0.)
            continue
        best = {starts[i]: offsets[i]}
        heap = [(offsets[i], starts[i])]
        while heap:
            d, u = heappop(heap)
            if d != best[u]:
                continue
            for w, length in g.adjacency.get(u, ()):
                if d+length < best.get(w, math.inf):
                    best[w] = d+length
                    heappush(heap, (d+length, w))
        result.append((best.get(starts[target], math.inf)+offsets[target])/v)
    return result


class FixedRoutingTests(unittest.TestCase):
    def test_exact_offroad_target_with_both_connectors(self):
        g = graph({0:BASE, 1:east(1000)}, [(0,1)])
        anchor = offset_point(east(400), 12, 0)
        points = [BASE, anchor, east(1000)]
        r = solve(g, points, speeds=(1.,0.,2.), preferred=east(500))
        self.assertEqual((r['latitude'],r['longitude']),anchor)
        self.assertEqual(r['individual_seconds'][1],0)
        self.assertAlmostEqual(r['individual_seconds'][0],412,delta=.002)
        self.assertAlmostEqual(r['individual_seconds'][2],306,delta=.002)
        self.assertNotIn('preferred',r)

    def test_equal_offroad_source_has_zero_trip(self):
        g=graph({0:BASE,1:east(1000)},[(0,1)])
        anchor=offset_point(east(400),12,0)
        r=solve(g,[anchor,anchor,east(800)],speeds=(0.,1.,2.))
        self.assertEqual(r['individual_seconds'][:2],[0.,0.])
        self.assertAlmostEqual(r['travel_seconds'],206,delta=.002)

    def test_oneway_is_not_reversed_for_actual_routes(self):
        g = graph({0:BASE,1:east(100)},[(0,1,True,False)])
        self.assertIsNone(solve(g,[BASE,east(100)],speeds=(0.,1.)))
        self.assertAlmostEqual(solve(g,[BASE,east(100)],speeds=(1.,0.))['travel_seconds'],100,places=5)

    def test_random_directed_graphs_against_forward_reference(self):
        rng=random.Random(85)
        nodes={i:offset_point(BASE,100+(i//5)*130, (i%5)*72) for i in range(10)}
        for _ in range(100):
            links=[(i,j,*rng.choice([(True,True),(False,True),(True,False)])) for i in nodes for j in nodes if i<j and rng.random()<.35]
            if not links: continue
            g=graph(nodes,links)
            available=list({i for e in g.edges for i in (e.u,e.v)})
            if len(available)<3: continue
            pts=[nodes[i] for i in rng.sample(available,3)]
            speeds=[rng.uniform(.3,3.3) for i in range(3)];speeds[rng.randrange(3)]=0
            expected=reference_fixed(g,pts,speeds)
            r=solve(g,pts,speeds=speeds,trace=False)
            if math.isinf(max(expected)):
                self.assertIsNone(r)
            else:
                self.assertIsNotNone(r)
                for a,b in zip(r['individual_seconds'],expected): self.assertAlmostEqual(a,b,places=6)
                self.assertLessEqual(geometric_lower_seconds(pts,speeds),r['travel_seconds']+1e-6)

    def test_fixed_frontier_bound(self):
        points=[BASE,east(250),east(800)]; speeds=(1.,0.,2.)
        samples=[offset_point(east(400),300,i*90) for i in range(4)]
        lower, clearances=weighted_side_bounds(samples,0,points,speeds)
        actual=min((distance(points[i],x)+distance(x,points[1]))/speeds[i] for i in (0,2) for x in samples)
        self.assertLessEqual(lower,actual)
        self.assertAlmostEqual(lower,actual-.02/2,delta=.02)
        self.assertEqual(len(clearances),3)

    def test_fixed_gps_uncertainty(self):
        pts=[east(100),east(300),east(600)]; speeds=(1.,0.,2.)
        g=graph({0:BASE,1:east(1000)},[(0,1)])
        r=select_time_result(solve(g,pts,speeds=speeds),pts,{'checked':True},10,speeds)
        result=estimate(g,coverage_for_bbox((47.8,10.8,48.1,11.6)),pts,[5,10,5],r,speeds,100)
        self.assertEqual(result['uncertainty_status'],'estimated')
        self.assertEqual(result['uncertainty_scenarios'],56)
        self.assertGreaterEqual(result['meeting_accuracy_m'],10)
        self.assertGreater(result['time_uncertainty_seconds'],0)


class StationaryGroupingTests(unittest.TestCase):
    def test_keep_single_stationary_exact_in_local_group(self):
        pts=[BASE,east(4),east(8)];a=[10,20,30]
        g=anchor_groups(pts,a,group_positions(pts,a),(5,0,5))
        self.assertEqual(g.points,(pts[1],));self.assertEqual(g.accuracy,(20,))

    def test_distinct_stationary_groups_conflict(self):
        pts=[BASE,east(6),east(80)];a=[10]*3
        self.assertIsNone(anchor_groups(pts,a,group_positions(pts,a),(0,5,0)))

    def test_stationary_pair_can_share_target(self):
        pts=[BASE,east(8),east(300)];a=[10]*3
        g=anchor_groups(pts,a,group_positions(pts,a),(0,0,5))
        self.assertEqual(g.members,((0,1),(2,)))
        self.assertAlmostEqual(distance(BASE,g.points[0]),4,places=5)

    def test_stationary_pair_takes_priority_over_closer_mobile(self):
        # The closer pair includes the mobile person. The stationary pair is also eligible.
        pts=[BASE,east(-4),east(9)];a=[10]*3
        g=group_positions(pts,a)
        self.assertEqual(g.members,((0,1),(2,)))
        a_group=anchor_groups(pts,a,g,(0,5,0))
        self.assertEqual(a_group.members,((0,2),(1,)))
        self.assertAlmostEqual(a_group.accuracy[0],14.5,places=5)

    def test_identical_stationary_without_accuracy(self):
        pts=[BASE,BASE,east(300)]; a=[None,None,10]
        g=anchor_groups(pts,a,group_positions(pts,a),(0,0,5))
        self.assertEqual(g.members,((0,1),(2,)))
        self.assertEqual(g.points[0],BASE);self.assertIsNone(g.accuracy[0])

    def test_mobile_near_stationary_still_routes(self):
        pts=[BASE,east(8),east(300)];a=[10]*3
        g=anchor_groups(pts,a,group_positions(pts,a),(0,5,5))
        self.assertEqual(g.members,((0,),(1,),(2,)))


class StationaryCoordinatorTests(unittest.IsolatedAsyncioTestCase):
    def make(self,td,points,speeds,accuracy=None,raw=None):
        c=proximity_fixtures.CoordinatorProximityTests().coordinator(td,points,accuracy if accuracy is not None else [5]*3,raw)
        c.stationary_modes=[v==0 for v in speeds]
        c.settings.update(dict(zip(('speed_1','speed_2','speed_3'),(v or 5 for v in speeds))),optimization_tolerance=0)
        return c

    async def test_conflict_avoids_map(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE,east(100),east(200)],(0,0,5))
            c.load_cache=AsyncMock(side_effect=AssertionError('map not needed'))
            r=await c._calculate()
            self.assertEqual(r['status'],'stationary_conflict');self.assertNotIn('latitude',r)
            self.assertNotIn('individual_seconds',r);self.assertFalse(r['search_pending'])
            c.load_cache.assert_not_awaited()

    async def test_fixed_network_and_small_stationary_move(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[east(100),east(400),east(700)]
            raw=fixtures.CoordinatorTests.road([BASE,east(1000)],[(1,2)])
            c=self.make(td,pts,(3.6,0,7.2),raw=raw)
            r=await c._calculate()
            self.assertEqual(r['status'],'optimal_model'); self.assertTrue(r['fixed_target'])
            self.assertEqual((r['latitude'],r['longitude']),pts[1])
            self.assertAlmostEqual(r['travel_seconds'],300,places=5)
            self.assertEqual(r['individual_seconds'][1],0)
            pts[1]=east(401)
            r=await c._calculate()
            self.assertEqual((r['latitude'],r['longitude']),east(400))
            self.assertAlmostEqual(r['travel_seconds'],300,places=5)
            pts[1]=east(406)
            r=await c._calculate()
            self.assertEqual((r['latitude'],r['longitude']),pts[1])
            self.assertAlmostEqual(r['travel_seconds'],306,places=5)

    async def test_all_stationary_same_place_without_accuracy(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE]*3,(0,0,0),[None]*3)
            c.load_cache=AsyncMock(side_effect=AssertionError('map not needed'))
            r=await c._calculate()
            self.assertEqual(r['status'],'co_located');self.assertEqual(r['individual_seconds'],[0.,0.,0.])
            self.assertIsNone(r['meeting_accuracy_m'])
            c.load_cache.assert_not_awaited()

    async def test_two_stationary_grouped_with_mobile(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[east(100),east(108),east(700)]
            raw=fixtures.CoordinatorTests.road([BASE,east(1000)],[(1,2)])
            c=self.make(td,pts,(0,0,3.6),raw=raw)
            r=await c._calculate()
            self.assertEqual(r['status'],'optimal_model')
            self.assertEqual(r['individual_seconds'][:2],[0.,0.])
            self.assertAlmostEqual(r['travel_seconds'],596,places=5)
            self.assertEqual(r['effective_person_count'],2)

    async def test_identical_mobile_and_stationary_nominal_position_no_map(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE]*3,(0,5,5),[None]*3)
            c.load_cache=AsyncMock(side_effect=AssertionError('map not needed'))
            r=await c._calculate()
            self.assertEqual(r['status'],'co_located');self.assertEqual(r['individual_seconds'],[0.,0.,0.])
            c.load_cache.assert_not_awaited()

    async def test_refresh_keeps_short_plan_static_on_reused_result(self):
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,[BASE,east(4),east(9)],(0,5,5))
            c.run_number=0
            a=await c._refresh_locked(); b=await c._refresh_locked()
            self.assertEqual(a['individual_seconds'],b['individual_seconds'])
            self.assertNotIn('meeting_timestamp',a)
            self.assertNotIn('meeting_timestamp',b)
            self.assertEqual(b['departure_statuses'],['stationary','already_together','already_together'])
            self.assertEqual(a['departure_delays_seconds'],b['departure_delays_seconds'])
            self.assertNotIn('meeting_timestamp',c.last_result)

    async def test_close_low_accuracy_mode_switch_consistent_departure_advice(self):
        # Synthetic positions, not a replay of any private GPS coordinates.
        with tempfile.TemporaryDirectory() as td:
            pts=[BASE,east(4),east(9)]
            road=fixtures.CoordinatorTests.road([BASE,east(100)],[(1,2)])
            c=self.make(td,pts,(5,5,5),[100,100,100],road)
            c.run_number=0
            before=await c._refresh_locked()
            self.assertEqual(before['calculation_mode'],'network')
            self.assertLessEqual(before['travel_seconds'],60)
            self.assertEqual(before['departure_statuses'],['leave_now']*3)
            self.assertNotIn('meeting_timestamp',before)
            c.stationary_modes=[True,True,True]
            conflict=await c._refresh_locked()
            self.assertEqual(conflict['status'],'stationary_conflict')
            self.assertFalse(conflict['route_available'])
            self.assertEqual(conflict['departure_statuses'],[None]*3)
            self.assertNotIn('meeting_timestamp',conflict)
            c.gps_accuracy=[18,18,18]
            together=await c._refresh_locked()
            self.assertEqual(together['status'],'co_located')
            self.assertEqual(together['departure_statuses'],['stationary']*3)
            c.stationary_modes=[False,False,False]
            mobile=await c._refresh_locked()
            self.assertEqual(mobile['status'],'co_located')
            self.assertEqual(mobile['departure_statuses'],['already_together']*3)

    async def test_fixed_target_detour_search(self):
        from tile_test.tiles import tile_bbox
        from tile_test.routing import from_osm
        k=point_tile((47.95,56.36)); s,w,n,e=tile_bbox(k)
        mid=(s+n)/2; width,height=e-w,n-s
        pts=[(mid,w+.2*width),(mid,w+1.8*width),(mid+.002,w+.2*width)]
        roadpts=pts+[(n+.2*height,w+.2*width),(n+.2*height,w+1.8*width)]
        raw=fixtures.CoordinatorTests.road(roadpts,[(1,3),(3,4),(4,5),(5,2)])
        speeds=(0.,2.,.7); expected=reference_fixed(from_osm(raw),pts,speeds)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.stationary_modes=[True,False,False]
            c.settings.update(speed_1=5,speed_2=7.2,speed_3=2.52,optimization_tolerance=0)
            for _ in range(45):
                before=len(c.calls)
                r,checked,reason=await c.search_tiles(pts)
                self.assertLessEqual(len(c.calls)-before,1)
                if r and r['within_tolerance']:
                    break
            self.assertIsNotNone(r)
            self.assertTrue(r['within_tolerance'],reason)
            self.assertAlmostEqual(r['travel_seconds'],max(expected),places=6)
            self.assertEqual((r['latitude'],r['longitude']),pts[0])

    async def test_fixed_target_without_map_still_known_no_schedule(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[BASE,east(300),east(600)]
            c=self.make(td,pts,(0,5,5))
            c.search_tiles=AsyncMock(return_value=(None,False,'blocked'))
            r=await c._calculate()
            self.assertEqual(r['status'],'not_available');self.assertEqual((r['latitude'],r['longitude']),BASE)
            self.assertNotIn('individual_seconds',r)


class TimestampTests(unittest.TestCase):
    def test_same_utc_reference_and_departure_math(self):
        now=datetime(2026,11,24,18,0,tzinfo=timezone.utc)
        mod=fixtures.get_coordinator()
        r=mod.add_schedule({'individual_seconds':[600.,900.,0.],'speeds_kmh':[5.,5.,0.]},now)
        self.assertEqual(datetime.fromisoformat(r['meeting_timestamp']),now+timedelta(minutes=15))
        starts=[datetime.fromisoformat(t) if t else None for t in r['departure_timestamps']]
        self.assertEqual(starts,[now+timedelta(minutes=5),None,None])
        self.assertNotIn('meeting_timestamp',mod.add_schedule({'status':'stationary_conflict'},now))
        self.assertNotIn('meeting_timestamp',mod.add_schedule({'individual_seconds':[1.,float('inf'),2.]},now))
        r2=mod.add_schedule({'individual_seconds':[600.,900.,0.],'speeds_kmh':[5.,5.,0.]},now+timedelta(seconds=20))
        self.assertEqual(datetime.fromisoformat(r2['departure_timestamps'][0]),now+timedelta(minutes=5,seconds=20))

    def test_native_timestamp_entities_and_config(self):
        flow,sensor,_=load_ui()
        base={'person_count':3,'tracker_1':'person.a','tracker_2':'person.b','tracker_3':'person.c','endpoint':'https://example.org/api','speed_1':0}
        self.assertEqual(flow.validate(base),{'speed_1':'invalid_speed'})
        self.assertEqual(flow.validate({**base,'speed_1':0.5}),{'speed_1':'invalid_speed'})
        now=datetime(2026,11,24,18,0,tzinfo=timezone.utc)
        c=types.SimpleNamespace(data=fixtures.get_coordinator().add_schedule({'individual_seconds':[100.,200.,0.],'speeds_kmh':[5.,5.,0.]},now),trackers=['a','b','c'])
        e=types.SimpleNamespace(entry_id='e',title='meeting')
        meeting=sensor.MeetingTimestamp(c,e); departure=sensor.DepartureTimestamp(c,e,1)
        self.assertEqual(meeting.native_value,now+timedelta(seconds=200))
        self.assertIsNone(departure.native_value)
        self.assertEqual(meeting._attr_device_class,'timestamp')
        c.data={};self.assertIsNone(meeting.native_value);self.assertFalse(departure.available)
