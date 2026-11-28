"""Regression tests for the pre-traffic hardening release."""
import math
import unittest
from test_car_profile import raw, profiles, east, BASE
from tile_test.driving import choices, solve_profiles, CAR_CAP_KMH
from tile_test.routing import nearest, distance, interpolate, SnapError
CAP=CAR_CAP_KMH/3.6
class MotorwaySnapTests(unittest.TestCase):
    def test_convex_and_straight_motorway_support_node(self):
        for bend in (0., .00001):
            pts=[(-.0001,.0001+bend),(0.,.0001),(.0001,.0001+bend)]
            p=profiles(raw(pts,[((1,2,3),{'highway':'motorway'})]))['car']
            j,t,d=nearest(p.graph,(0.,0.),max_distance=30)
            self.assertAlmostEqual(d,distance((0.,0.),pts[1]),places=5)
            self.assertTrue(t<1e-7 or t>1-1e-7)
    def test_motorway_shared_node_does_not_allow_crossing_other_road(self):
        pts=[(-.001,.0001),(0.,.0001),(.001,.0001),(-.001,.00005),(.001,.00005)]
        p=profiles(raw(pts,[((1,2,3),{'highway':'motorway'}),((4,5),{'highway':'motorway'})]))['car']
        j,t,d=nearest(p.graph,(0.,0.),max_distance=30)
        self.assertEqual({p.graph.edges[j].u,p.graph.edges[j].v},{4,5})

class FixedAndClosureTests(unittest.TestCase):
    def test_mixed_fixed_progress_missing_source_only(self):
        pts=[(0.,0.),(0.,.001),(0.,.01),(0.,.011)]
        p=profiles(raw(pts,[((1,2),{}),((3,4),{})]))
        progress={}
        r,_=solve_profiles(p,[pts[0],pts[2],pts[1]],['car','walking','stationary'],[CAP,1.,0.],30,fixed_progress=progress)
        self.assertIsNone(r); self.assertEqual(progress['unreachable'],(1,)); self.assertEqual(progress['anchor'],2)
        self.assertEqual(len(progress['snap_m']),3)
    def test_closed_start_and_target_snap_choose_open_parallel(self):
        pts=[(0.,0.),(0.,.001),(.0001,0.),(.0001,.001)]
        p=profiles(raw(pts,[((1,2),{}),((3,4),{})]))
        closed={(0,True):math.inf,(0,False):math.inf}
        r,_=solve_profiles(p,pts[:2],['car','stationary'],[CAP,0.],30,car_times=closed)
        self.assertIsNotNone(r); self.assertTrue(all(j==1 for j,_,_,_ in r['route_paths'][0])); self.assertGreater(r['snap_m'][0],10)
    def test_one_direction_open_still_eligible(self):
        pts=[(0.,0.),(0.,.001)]
        p=profiles(raw(pts,[((1,2),{})]))
        r,_=solve_profiles(p,pts,['car','stationary'],[CAP,0.],20,car_times={(0,False):math.inf})
        self.assertIsNotNone(r)
        r,_=solve_profiles(p,pts[::-1],['car','stationary'],[CAP,0.],20,car_times={(0,False):math.inf})
        self.assertIsNone(r)
    def test_colocated_mobile_fixed_target_needs_no_road(self):
        p=profiles(raw([],[])); progress={}
        r,_=solve_profiles(p,[(0.,0.)]*2,['car','stationary'],[CAP,0.],20,fixed_progress=progress)
        self.assertEqual(r['travel_seconds'],0); self.assertEqual(progress['unreachable'],())

class SeamAndQueryTests(unittest.TestCase):
    def test_four_tile_corner_requires_all_quadrants(self):
        from tile_test.search import point_tile, TileCoverage
        from tile_test.tiles import tile_bbox
        from tile_test.graph_bounds import OpenNodeIndex
        from tile_test.routing import Graph
        y,x=point_tile(BASE); s,w,n,e=tile_bbox((y,x)); corner=(n,e)
        g=Graph({1:corner},[])
        cells={(y,x),(y-1,x),(y,x+1),(y-1,x+1)}
        self.assertFalse(OpenNodeIndex.build(g,TileCoverage(frozenset(cells))).nodes)
        for cell in cells:
            self.assertEqual(len(OpenNodeIndex.build(g,TileCoverage(frozenset(cells-{cell}))).nodes),1)
    def test_query_filters_only_irrelevant_barrier_types(self):
        from test_tiles import get_coordinator
        from tile_test.connector import LINE_BARRIERS
        q=get_coordinator().query_for((47.,11.,47.02,11.02))
        self.assertIn('way["barrier"]["barrier"~"^('+'|'.join(sorted(LINE_BARRIERS))+')$"]',q)
        self.assertIn('node["barrier"]["barrier"!~"^(kerb|entrance)$"]',q)
        self.assertIn('node["barrier"~"^(kerb|entrance)$"][~"^(access|foot|motorcar|motor_vehicle|vehicle)(:conditional)?$"~".*"]',q)
        self.assertIn('node(w.ways)',q)

class PreferenceTests(unittest.TestCase):
    def test_mixed_preferred_interior_and_paths(self):
        from tile_test.bounds import select_time_result
        pts=[BASE,east(BASE,1000)]; p=profiles(raw(pts,[((1,2),{'maxspeed':'36'})]))
        modes=['car','walking']; speeds=[CAP,1.]
        pref=interpolate(*pts,.91)
        result,_=solve_profiles(p,pts,modes,speeds,20,preferred=pref,preference_extra_seconds=10.)
        self.assertIn('preferred',result)
        r=select_time_result(result,pts,{'checked':True,'snap_covered':True},10.,speeds)
        self.assertTrue(r['held_previous_point']);self.assertAlmostEqual(distance(pref,(r['latitude'],r['longitude'])),0,places=4)
        self.assertAlmostEqual(r['route_paths'][0][-1][-1],.91,places=6)
        self.assertAlmostEqual(r['route_paths'][1][-1][-1],.91,places=6)
    def test_preferred_outside_tolerance_or_domain(self):
        from tile_test.bounds import select_time_result
        pts=[BASE,east(BASE,1000)]; p=profiles(raw(pts,[((1,2),{'maxspeed':'36'})]))
        modes=['car','walking'];speeds=[CAP,1.]
        for pref in (interpolate(*pts,.7),(BASE[0]+.001,BASE[1])):
            r,_=solve_profiles(p,pts,modes,speeds,20,preferred=pref,preference_extra_seconds=10.)
            r=select_time_result(r,pts,{'checked':True,'snap_covered':True},10.,speeds)
            self.assertFalse(r['held_previous_point'])
    def test_preferred_vertex_evaluated_beyond_optimal_cutoff(self):
        from tile_test.bounds import select_time_result
        pts=[BASE,east(BASE,50),east(BASE,100)]; p=profiles(raw(pts,[((1,2,3),{'maxspeed':'36'})]))
        speeds=[CAP,CAP]; r,_=solve_profiles(p,[pts[0],pts[2]],['car','car'],speeds,20,preferred=pts[0],preference_extra_seconds=10.)
        self.assertIn('preferred',r)
        selected=select_time_result(r,[pts[0],pts[2]],{'checked':True,'snap_covered':True},10.,speeds)
        self.assertTrue(selected['held_previous_point']);self.assertAlmostEqual(selected['travel_seconds'],distance(pts[0],pts[2])/10,places=5)

class MixedCoordinatorHardeningTests(unittest.IsolatedAsyncioTestCase):
    async def test_activate_merges_only_once_with_car(self):
        import tempfile
        from unittest.mock import patch
        from test_tiles import CoordinatorTests, record
        from tile_test.search import point_tile
        from tile_test.tiles import tile_bbox
        k=point_tile(BASE);s,w,n,e=tile_bbox(k);p=((s+n)/2,(w+e)/2)
        pts=[p,east(p,100),east(p,200)];d=raw(pts,[((1,2,3),{})])
        with tempfile.TemporaryDirectory() as td:
            c,mod=CoordinatorTests().make(td,d);c.car_modes=[True,False,False]
            with patch.object(mod,'merge_records',wraps=mod.merge_records) as merge:
                await c.activate({k:record(k,d['elements'])})
                result,_=await c.run_mixed_solver(pts)
                self.assertIsNotNone(result);self.assertEqual(merge.call_count,1)
    async def test_fixed_unreachable_sealed_no_speculative_expansion(self):
        import tempfile
        from test_tiles import CoordinatorTests
        from tile_test.search import point_tile
        from tile_test.tiles import tile_bbox
        k=point_tile(BASE);s,w,n,e=tile_bbox(k);p=((s+n)/2,(w+e)/2)
        # The disconnected walking source is sealed; another car can reach
        # the target. A connected source may reach an open node outside K.
        pts=[p,east(p,150),east((p[0]+.003,p[1]),600),east((p[0]+.003,p[1]),700),(p[0],e+.0001)]
        d=raw(pts,[((1,2,5),{}),((3,4),{})])
        with tempfile.TemporaryDirectory() as td:
            c,mod=CoordinatorTests().make(td,d,limit=300);c.car_modes=[True,False,False];c.stationary_modes=[False,False,True]
            result,checked,reason=await c.search_tiles([pts[0],pts[2],pts[1]])
            self.assertIsNone(result);self.assertEqual(len(c.calls),1)
            self.assertEqual(c.tile_progress['fixed_unreachable_sources'],[2]);self.assertTrue(c.tile_progress['search_exhausted'])

class OverlayEdgeCaseTests(unittest.TestCase):
    def test_dynamic_oneway_recovery_includes_endpoints(self):
        pts=[BASE,east(BASE,100)]; p=profiles(raw(pts,[((1,2),{})]))
        start=interpolate(*pts,.6); target=interpolate(*pts,.4)
        modes=['car','stationary']; speeds=[CAP,0.]
        overlay={(0,False):math.inf}
        r,_=solve_profiles(p,[start,target],modes,speeds,65,car_times=overlay)
        self.assertIsNone(r)
        r,_=solve_profiles(p,[start,target],modes,speeds,65,car_times=overlay,alternative=True)
        self.assertIsNotNone(r);self.assertTrue(all(f for _,f,_,_ in r['route_paths'][0]))
        self.assertLessEqual(max(r['snap_m']),65)
    def test_completely_closed_street_no_snap_within_radius(self):
        pts=[BASE,east(BASE,500)]; p=profiles(raw(pts,[((1,2),{})]))
        modes=['car','stationary'];speeds=[CAP,0.]
        with self.assertRaises(SnapError) as e:
            solve_profiles(p,pts,modes,speeds,10,car_times={(0,True):math.inf,(0,False):math.inf})
        self.assertEqual(e.exception.index,0)
        # Closure filtering must not pollute the immutable base snap cache.
        r,_=solve_profiles(p,pts,modes,speeds,10);self.assertIsNotNone(r)
    def test_closed_stopping_road_no_motorway_meeting(self):
        pts=[BASE,east(BASE,500),east(BASE,1000)];p=profiles(raw(pts,[((1,2),{'highway':'motorway','oneway':'no'}),((2,3),{})]))
        r,_=solve_profiles(p,pts[:2],['car','car'],[CAP,CAP],30,car_times={(1,True):math.inf,(1,False):math.inf},preferred=pts[1],preference_extra_seconds=10)
        self.assertIsNone(r)
    def test_invalid_overlay_costs_rejected(self):
        pts=[BASE,east(BASE,100)];p=profiles(raw(pts,[((1,2),{})]))
        for overlay in ({(0,True):float('nan')},{(0,True):-1},{(0,True):True},{(8,False):50}):
            with self.assertRaises(ValueError):solve_profiles(p,pts,['car','car'],[CAP,CAP],30,car_times=overlay)

class SharedInteriorTests(unittest.TestCase):
    def test_snap_recovery_component_on_internal_seam(self):
        from tile_test.search import point_tile, TileCoverage
        from tile_test.tiles import tile_bbox
        from tile_test.snap_recovery import Components
        from tile_test.routing import Graph, Edge
        y,x=point_tile(BASE);s,w,n,e=tile_bbox((y,x));mid=(s+n)/2
        pts={1:(mid,e-.001),2:(mid,e),3:(mid,e+.001)}
        g=Graph(pts,[Edge(1,2,distance(pts[1],pts[2])),Edge(2,3,distance(pts[2],pts[3]))])
        for keys,expected in (({(y,x),(y,x+1)},True),({(y,x)},False)):
            c=Components(g,TileCoverage(frozenset(keys)))
            label=c.label((0,0.,0.));self.assertEqual(c.closed[label],expected)
