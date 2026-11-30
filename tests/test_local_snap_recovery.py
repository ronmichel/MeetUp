"""Closed islands, radius fallbacks and the real tile-search orchestration."""
import itertools
import tempfile
import time
import unittest

import test_tiles as fixtures
from tile_test.routing import from_osm, solve, radius_snaps, nearest, distance
from tile_test.snap_recovery import recover_local_snap
from tile_test.search import TileCoverage, point_tile
from tile_test.tiles import tile_bbox
from tile_test.uncertainty import offset_point, estimate, scenarios

KEY = point_tile((48.,11.))
s,w,n,e = tile_bbox(KEY)
CENTER = ((s+n)/2,(w+e)/2)
COVER = TileCoverage(frozenset({KEY}))

def xy(x,y=0):
    return offset_point(offset_point(CENTER,x,90),y,0)


def island(gap=25, directed=False):
    # Main road crosses the centre, with a little disconnected parallel road.
    p=[xy(-300),xy(0),xy(300),xy(-8,gap),xy(8,gap)]
    raw=fixtures.CoordinatorTests.road(p,[(1,2,3),(4,5)])
    if directed:
        raw['elements'][-2]['tags']['oneway:foot']='yes'
    return raw, [p[0],p[2],xy(0,gap)]


class RecoveryTests(unittest.TestCase):
    def test_radius_bvh_matches_exhaustive_projection(self):
        from tile_test.routing import Graph, unit_vector, project_arc, R
        from math import asin,sqrt
        raw, pts=island()
        g=from_osm(raw)
        for p in pts+[xy(30,5),xy(-75,22)]:
            for radius in (0,12,25,50,100,400):
                got=radius_snaps(g,p,radius)
                expected=[]
                for j in range(len(g.edges)):
                    chord,t,tie=project_arc(g,j,unit_vector(p))
                    d=2*R*asin(min(1.,sqrt(chord)/2))
                    if d<=radius: expected.append((d,tie,j,t))
                self.assertEqual(got,tuple((j,t,d) for d,_,j,t in sorted(expected)))

    def test_island_recovery_permutations_and_real_connector_cost(self):
        raw, pts=island();g=from_osm(raw)
        for perm in itertools.permutations(range(3)):
            p=[pts[i] for i in perm]
            self.assertIsNone(solve(g,p,speeds=(1,1,1)))
            r=recover_local_snap(g,COVER,p,(1,1,1),100)
            self.assertIsNotNone(r.choices)
            changed=[perm[i] for i,(a,b) in enumerate(zip(r.original,r.choices)) if a!=b]
            self.assertEqual(changed,[2])
            i=perm.index(2)
            self.assertAlmostEqual(r.choices[i][2],25,places=4)
            exact=solve(g,p,speeds=(1,1,1),snap_choices=r.choices)
            self.assertIsNotNone(exact)
            self.assertGreaterEqual(exact['individual_seconds'][i],25-1e-6)
            self.assertAlmostEqual(exact['travel_seconds'],300,places=3)

    def test_uncertainty_recovers_disconnected_sample_without_moving_it(self):
        raw,_=island();g=from_osm(raw)
        pts=[xy(-200),xy(0)]
        speeds=(1.,1.)
        selected=solve(g,pts,speeds=speeds)
        selected.update(optimal_latitude=selected['latitude'],optimal_longitude=selected['longitude'],
                        optimal_travel_seconds=selected['travel_seconds'])
        accuracy=[1.,25.]
        cases=list(scenarios(pts,accuracy))
        q=cases[8]  # second source north onto the isolated road
        self.assertIsNone(solve(g,q,speeds=speeds))
        recovery=recover_local_snap(g,COVER,q,speeds,100)
        self.assertIsNotNone(recovery.choices)
        self.assertAlmostEqual(recovery.choices[1][2],25.,places=4)
        r=estimate(g,COVER,pts,accuracy,selected,speeds,100)
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['uncertainty_scenarios'],32)
        self.assertGreater(r['uncertainty_recovered_scenarios'],0)
        self.assertGreaterEqual(r['time_uncertainty_seconds'],13)
        # Too small a radius for recovery: report every failed sample,
        # but never present the successful subset as a complete estimate.
        bad=estimate(g,COVER,pts,accuracy,selected,speeds,15)
        self.assertEqual(bad['uncertainty_status'],'incomplete_scenarios')
        self.assertIsNone(bad['time_uncertainty_seconds'])
        self.assertEqual(bad['uncertainty_scenarios_planned'],32)
        self.assertLess(bad['uncertainty_scenarios']+bad['uncertainty_failed_scenarios'],32)

    def test_recovered_scenario_requires_complete_radius_and_stops_early(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        from tile_test import uncertainty
        raw,_=island();g=from_osm(raw)
        pts=[xy(-200),xy(0)];speeds=(1.,1.)
        selected=solve(g,pts,speeds=speeds)
        selected.update(optimal_latitude=selected['latitude'],optimal_longitude=selected['longitude'],
                        optimal_travel_seconds=selected['travel_seconds'])
        # Nearest and recovered projections are inside coverage, but other
        # admissible alternatives may exist outside the covered 50 m.
        coverage=SimpleNamespace(keys=COVER.keys,contains=COVER.contains,clearance=lambda p:50.)
        with patch.object(uncertainty,'solve',wraps=solve) as solves:
            out=estimate(g,coverage,pts,[1.,25.],selected,speeds,100)
        self.assertEqual(out['uncertainty_status'],'incomplete_scenarios')
        self.assertEqual(out['uncertainty_recovered_scenarios'],0)
        self.assertEqual(out['uncertainty_failed_scenarios'],1)
        self.assertEqual(out['uncertainty_scenarios'],8)
        self.assertEqual(solves.call_count,10)
        self.assertIsNone(out['time_uncertainty_seconds'])

    def test_uncertainty_fixed_target_uses_same_recovery(self):
        raw,_=island();g=from_osm(raw)
        pts=[xy(-200),xy(0)]
        speeds=(0.,1.)
        selected=solve(g,pts,speeds=speeds)
        selected.update(optimal_latitude=selected['latitude'],optimal_longitude=selected['longitude'],
                        optimal_travel_seconds=selected['travel_seconds'])
        r=estimate(g,COVER,pts,[0.,25.],selected,speeds,100)
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['uncertainty_scenarios'],32)
        self.assertGreater(r['uncertainty_recovered_scenarios'],0)
        self.assertGreaterEqual(r['time_uncertainty_seconds'],25)

    def test_no_alternative_inside_radius(self):
        raw,pts=island(150);g=from_osm(raw)
        r=recover_local_snap(g,COVER,pts,(1,1,1),100)
        self.assertTrue(r.exhausted);self.assertIsNone(r.choices)

    def test_open_component_not_declared_closed(self):
        # Both primary components contain vertices beyond the active tile.
        nodes=[(CENTER[0],w+.002),(CENTER[0],w-.002),
               (CENTER[0],e-.002),(CENTER[0],e+.002)]
        g=from_osm(fixtures.CoordinatorTests.road(nodes,[(1,2),(3,4)]))
        r=recover_local_snap(g,COVER,[nodes[0],nodes[2]],(1,1),100)
        self.assertFalse(r.isolated);self.assertFalse(r.exhausted)

    def test_fixed_target_recovery_keeps_gps_anchor_and_costs_connectors(self):
        raw,pts=island();g=from_osm(raw)
        for speeds in ((1,1,0),(0,1,1)):
            r=recover_local_snap(g,COVER,pts,speeds,100)
            self.assertIsNotNone(r.choices)
            exact=solve(g,pts,speeds=speeds,snap_choices=r.choices)
            self.assertEqual((exact['latitude'],exact['longitude']),pts[speeds.index(0)])
            self.assertEqual(exact['individual_seconds'][speeds.index(0)],0)
            self.assertGreater(exact['travel_seconds'],300)

    def test_directed_alternative_respects_one_way(self):
        raw,pts=island(directed=True);g=from_osm(raw)
        r=recover_local_snap(g,COVER,pts,(1,1,1),100)
        self.assertIsNotNone(r.choices)
        exact=solve(g,pts,speeds=(1,1,1),snap_choices=r.choices)
        self.assertGreater(exact['travel_seconds'],590)
        # Stationary target upstream of the two other sources cannot be reached.
        r=recover_local_snap(g,COVER,pts,(0,1,1),100)
        self.assertIsNone(r.choices);self.assertTrue(r.exhausted)


class SearchRecoveryTests(unittest.IsolatedAsyncioTestCase):
    async def test_local_recovery_no_http_and_visible_diagnostics(self):
        raw,pts=island()
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            result,checked,reason=await c.search_tiles(pts)
            self.assertIsNotNone(result);self.assertTrue(checked)
            self.assertEqual(c.calls,[])
            self.assertEqual(result['snap_strategy'],'alternative_local')
            self.assertEqual(c.tile_progress['snap_recovery_sources'],[3])
            self.assertFalse(c.tile_progress['search_pending'])
            c.gps_accuracy=[10]*3
            estimate=await c.uncertainty(pts,result)
            self.assertEqual(estimate['uncertainty_status'],'estimated')
            self.assertGreater(estimate['uncertainty_recovered_scenarios'],0)

    async def test_closed_island_no_alternative_stops_downloads(self):
        raw,pts=island(150)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            result,checked,reason=await c.search_tiles(pts)
            self.assertIsNone(result);self.assertFalse(checked)
            self.assertIn('closed local snap components',reason)
            self.assertEqual(c.calls,[])
            self.assertTrue(c.tile_progress['snap_recovery_exhausted'])
            self.assertEqual(c.tile_progress['snap_strategy'],'alternative_local_unresolved')
            self.assertEqual(len(c.tile_progress['snap_original_m']),3)
            self.assertFalse(c.tile_progress['search_pending'])
            self.assertTrue(c.tile_progress['search_exhausted'])

    async def test_connected_nearest_unchanged(self):
        raw,pts=island();pts[-1]=xy(0,1)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            result,checked,_=await c.search_tiles(pts)
            self.assertTrue(checked);self.assertIsNotNone(result)
            self.assertNotIn('snap_strategy',result)
            self.assertEqual(c.calls,[])

    async def test_status_and_reuse_after_recovery(self):
        raw,pts=island()
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            c.settings.update(interval=20,movement=5)
            c.trackers=['a','b','c'];c.last_points=None;c.last_accuracy=None;c.last_compute=0.
            c.gps_accuracy=[4,4,4];c.positions=lambda:pts
            async def load(points=None): pass
            c.load_cache=load
            data=await c._calculate()
            self.assertEqual(data['status'],'optimal_model')
            self.assertTrue(data['bound_scope'].endswith('_selected_snaps'))
            self.assertIn('Nearest snap disconnected',data['reason'])
            self.assertEqual(data['snap_recovery_sources'],[3])
            self.assertEqual(data['uncertainty_status'],'estimated')
            self.assertGreater(data['uncertainty_recovered_scenarios'],0)
            self.assertEqual(c.calls,[])
            data2=await c._calculate()
            self.assertEqual(data2['snap_recovery_sources'],[3]);self.assertEqual(c.calls,[])

    async def test_no_expansion_for_closed_island_when_other_radius_crosses_boundary(self):
        # Full ways include out-of-bbox nodes. The large component is open
        # and one source is close to the frontier. The island has no other
        # candidate and is fully covered, so that frontier cannot help.
        main=[(CENTER[0],w+.0001),(CENTER[0],w-.001),(CENTER[0],e-.002)]
        pts=[main[0],main[2],xy(0,200)]
        raw=fixtures.CoordinatorTests.road(main+[xy(-5,200),xy(5,200)],[(2,1,3),(4,5)])
        g=from_osm(raw)
        self.assertLess(COVER.clearance(pts[0]),100)
        r=recover_local_snap(g,COVER,pts,(1,1,1),100)
        self.assertEqual(r.isolated,(2,));self.assertTrue(r.exhausted)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            result,_,_=await c.search_tiles(pts)
            self.assertIsNone(result);self.assertEqual(c.calls,[])
            self.assertTrue(c.tile_progress['search_exhausted'])

    async def test_island_near_frontier_does_not_preclude_new_snap(self):
        # An isolated edge lies inside the tile, but its GPS snap radius
        # crosses the boundary. A new candidate may exist in the next tile.
        main=[xy(-300),xy(300)]
        near=(CENTER[0],e-.0001)
        raw=fixtures.CoordinatorTests.road(main+[offset_point(near,2,0),offset_point(near,2,180)],[(1,2),(3,4)])
        g=from_osm(raw)
        # Main component also closed and its radius covered; that does not
        # prove impossibility if the island source could reach its component
        # via a new snap only if its edges were not already present. Here
        # the entire main component is known, so no new snap can join it.
        r=recover_local_snap(g,COVER,[main[0],main[1],near],(1,1,1),100)
        self.assertTrue(r.exhausted)
        # Make the main component open: then a missing tile could supply a
        # different connecting edge for the near-frontier source.
        raw=fixtures.CoordinatorTests.road(main+[(CENTER[0],w-.001),offset_point(near,2,0),offset_point(near,2,180)],[(3,1,2),(4,5)])
        g=from_osm(raw)
        r=recover_local_snap(g,COVER,[main[0],main[1],near],(1,1,1),100)
        self.assertEqual(r.isolated,(2,));self.assertFalse(r.exhausted)
