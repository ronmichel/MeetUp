from osm_fixtures import coverage_for_bbox
import sys
import types
import unittest
from pathlib import Path
from math import isclose

root=Path(__file__).parents[1]/'custom_components/meetup'
if 'meeting_test' not in sys.modules:
    pkg=types.ModuleType('meeting_test'); pkg.__path__=[str(root)]; sys.modules[pkg.__name__]=pkg
from meeting_test.routing import Graph,Edge,distance,solve
from meeting_test.bounds import select_time_result
from meeting_test.uncertainty import accuracy_value,estimate,offset_point,scenarios


def make_graph(nodes, pairs):
    return Graph(nodes,[Edge(u,v,distance(nodes[u],nodes[v]),*flags) for u,v,*flags in pairs])


class ToleranceTests(unittest.TestCase):
    def setUp(self):
        self.g=make_graph({1:(0,0),2:(0,.002)},[(1,2)])
        self.points=[(0,0),(0,.002),(0,.001)]
        self.boundary={'checked':True}

    def test_previous_point_kept_within_budget(self):
        prev=(0,.00108)
        r=solve(self.g,self.points,preferred=prev,preference_extra_seconds=10, speeds=(1.,)*len(self.points))
        out=select_time_result(r,self.points,self.boundary,10, speeds=(1.,)*len(self.points))
        self.assertTrue(out['held_previous_point'])
        self.assertTrue(out['within_tolerance'])
        self.assertLess(distance(prev,(out['latitude'],out['longitude'])),.001)
        self.assertAlmostEqual(out['optimality_gap_seconds'],distance((0,.001),prev),places=6)
        self.assertAlmostEqual(out['lower_bound_seconds'],distance((0,0),(0,.001)),places=6)
        self.assertGreater(out['distance_m'],out['optimal_distance_m'])
        self.assertAlmostEqual(out['distance_m'],max(out['individual_m']))

    def test_previous_point_rejected_outside_budget(self):
        r=solve(self.g,self.points,preferred=(0,.0013),preference_extra_seconds=10, speeds=(1.,)*len(self.points))
        out=select_time_result(r,self.points,self.boundary,10, speeds=(1.,)*len(self.points))
        self.assertFalse(out['held_previous_point'])
        self.assertAlmostEqual(out['longitude'],.001)
        self.assertAlmostEqual(out['optimality_gap_seconds'],0)

    def test_zero_tolerance(self):
        r=solve(self.g,self.points,preferred=(0,.00108),evaluate_preferred=True, speeds=(1.,)*len(self.points))
        out=select_time_result(r,self.points,self.boundary,0, speeds=(1.,)*len(self.points))
        self.assertFalse(out['held_previous_point'])
        self.assertAlmostEqual(out['longitude'],.001)

    def test_global_gap_combined_not_double_budget(self):
        pts=[(0,0)]*3
        r={'distance_m':100,'travel_seconds':100,'latitude':0,'longitude':0,'individual_m':[100]*3,'preferred':{'latitude':0,'longitude':.0001,'distance_m':106,'travel_seconds':106,'individual_m':[106]*3}}
        b={'checked':False,'snap_covered':True,'escape_lower_seconds':98,'safety_seconds':2}
        out=select_time_result(r,pts,b,9, speeds=(1.,)*len(pts))
        self.assertEqual(out['lower_bound_seconds'],96)
        self.assertFalse(out['held_previous_point'])
        self.assertTrue(out['within_tolerance'])
        self.assertEqual(out['optimality_gap_seconds'],4)
        self.assertFalse(select_time_result(r,pts,b,3, speeds=(1.,)*len(pts))['within_tolerance'])

    def test_previous_point_must_be_on_graph(self):
        r=solve(self.g,self.points,preferred=(.0001,.001),preference_extra_seconds=100, speeds=(1.,)*len(self.points))
        self.assertNotIn('preferred',r)

    def test_evaluate_fixed_point_even_beyond_optimum(self):
        r=solve(self.g,self.points,preferred=(0,.0019),evaluate_preferred=True, speeds=(1.,)*len(self.points))
        self.assertAlmostEqual(r['distance_m'],distance((0,0),(0,.001)),places=6)
        self.assertAlmostEqual(r['preferred']['distance_m'],distance((0,0),(0,.0019)),places=6)

    def test_equally_good_distant_alternatives(self):
        g=make_graph({1:(0,0),2:(0,.002),3:(.001,.001),4:(-.001,.001)},[(1,3),(3,2),(1,4),(4,2)])
        pts=[(0,0),(0,.002),(0,0)]
        for prev in [(.001,.001),(-.001,.001)]:
            r=solve(g,pts,preferred=prev,preference_extra_seconds=1, speeds=(1.,)*len(pts))
            out=select_time_result(r,pts,{'checked':True},1, speeds=(1.,)*len(pts))
            self.assertTrue(out['held_previous_point'])
            self.assertLess(distance(prev,(out['latitude'],out['longitude'])),.001)
            self.assertAlmostEqual(out['optimality_gap_seconds'],0,places=6)

    def test_previous_point_on_disconnected_edge(self):
        g=make_graph({1:(0,0),2:(0,.002),3:(.001,0),4:(.001,.002)},[(1,2),(3,4)])
        r=solve(g,self.points,preferred=(.001,.001),evaluate_preferred=True, speeds=(1.,)*len(self.points))
        self.assertIsNotNone(r)
        self.assertNotIn('preferred',r)


class UncertaintyTests(unittest.TestCase):
    def setUp(self):
        self.g=make_graph({1:(0,-.01),2:(0,.01)},[(1,2)])
        self.points=[(0,-.002),(0,.002),(0,0)]
        self.bbox=(-.02,-.02,.02,.02)
        self.r=select_time_result(solve(self.g,self.points,speeds=(5/3.6,)*3),self.points,{'checked':True},10,(5/3.6,)*3)

    def test_scenario_count_and_distance(self):
        a=[4,100,8]
        qs=list(scenarios(self.points,a))
        self.assertEqual(len(qs),56)
        for q in qs:
            for p,x,r in zip(self.points,q,a):
                d=distance(p,x)
                self.assertTrue(d<1e-5 or isclose(d,r,abs_tol=1e-5))

    def test_straight_line_uncertainty(self):
        r=estimate(self.g,coverage_for_bbox(self.bbox),self.points,[4,100,8],self.r,(5/3.6,)*len(self.points),150)
        print('Straight line GPS example:',r)
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['uncertainty_scenarios'],56)
        self.assertGreaterEqual(r['meeting_accuracy_m'],50)
        self.assertLessEqual(r['meeting_accuracy_m'],100)
        self.assertGreaterEqual(r["time_uncertainty_seconds"],101)
        self.assertLessEqual(r["time_uncertainty_seconds"],110)

    def test_unknown_accuracy(self):
        for v in [0,None,-1,float('nan'),float('inf'),'unknown',True]:
            self.assertIsNone(accuracy_value(v))
        self.assertEqual(accuracy_value('7.48'),7.48)
        r=estimate(self.g,coverage_for_bbox(self.bbox),self.points,[4,None,8],self.r,(5/3.6,)*len(self.points),100)
        self.assertEqual(r['uncertainty_status'],'missing_gps_accuracy')
        self.assertIsNone(r['time_uncertainty_seconds'])

    def test_failed_scenarios_do_not_claim_accuracy(self):
        r=estimate(self.g,coverage_for_bbox(self.bbox),self.points,[4,100,8],self.r,(5/3.6,)*len(self.points),10)
        self.assertEqual(r['uncertainty_status'],'incomplete_scenarios')
        self.assertGreater(r['uncertainty_failed_scenarios'],0)
        self.assertIsNone(r['meeting_accuracy_m'])

    def test_held_point_spatial_difference_is_included(self):
        prev=(0,.00008)
        r=select_time_result(solve(self.g,self.points,preferred=prev,preference_extra_seconds=15, speeds=(1.,)*len(self.points)),self.points,{'checked':True},15, speeds=(1.,)*len(self.points))
        self.assertTrue(r['held_previous_point'])
        u=estimate(self.g,coverage_for_bbox(self.bbox),self.points,[.01,.01,.01],r,(1.,)*3,100)
        self.assertGreaterEqual(u['meeting_accuracy_m'],distance(prev,(0,0)))

if __name__=='__main__': unittest.main()
