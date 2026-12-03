"""Regression tests for sparse coverage and conservative ellipse priority."""
import sys
import types
import unittest
import random
from pathlib import Path

root=Path(__file__).parents[1]/'custom_components/meetup'
if 'search_test' not in sys.modules:
    pkg=types.ModuleType('search_test');pkg.__path__=[str(root)];sys.modules[pkg.__name__]=pkg
from search_test.search import (TileCoverage, point_tile, cell_sides, side_bounds, prioritized,
                                Candidate, rank_graph_frontier, relevant_candidates, result_snap_needed, SAFETY_M)
from search_test.tiles import tile_bbox, merge_records
from search_test.routing import distance
from search_test.bounds import select_time_result


class SearchTests(unittest.TestCase):
    def setUp(self):
        self.key=point_tile((47.95,56.36))

    def center(self,key):
        s,w,n,e=tile_bbox(key)
        return ((s+n)/2,(w+e)/2)

    def test_joint_attachment_scores_rank_only_within_route_tier(self):
        from search_test.search import joint_frontier_plan,JOINT_COMPONENT,JOINT_SNAP,JOINT_ROUTE,JOINT_EXPLORATORY
        from math import inf
        component=Candidate((1,1),90.,(1000.,1000.))
        snap=Candidate((1,2),80.,(1.,1000.))
        unknown=Candidate((1,3),20.,(1000.,1000.))
        known=Candidate((1,4),30.,(1000.,1000.))
        expensive=Candidate((1,5),40.,(1000.,1000.))
        exploratory=Candidate((1,6),200.,(1000.,1000.))
        candidates=(unknown,expensive,known,exploratory,snap,component)
        result=dict(upper_bound_seconds=100.,travel_seconds=100.,snap_m=(5.,5.),
                    gps_snap_frontier_keys=(component.key,))
        original=joint_frontier_plan(candidates,result,(10.,10.),0.)
        ranked=joint_frontier_plan(candidates,result,(10.,10.),0.,
                    attachment_scores={known.key:(35.,inf),expensive.key:(500.,inf),
                                       exploratory.key:(1.,1.)})
        self.assertEqual(ranked.ordered,(component,snap,known,unknown,expensive,exploratory))
        self.assertEqual(ranked.tiers,original.tiers)
        self.assertEqual(set(ranked.ordered),set(candidates))
        self.assertEqual([ranked.tier(c) for c in ranked.ordered],
                         [JOINT_COMPONENT,JOINT_SNAP,JOINT_ROUTE,JOINT_ROUTE,JOINT_ROUTE,JOINT_EXPLORATORY])
        self.assertEqual(ranked.batch([known,unknown,expensive,exploratory]),[known,unknown,expensive])
        result['multimodal_route_verified']=False
        unverified=joint_frontier_plan(candidates,result,(10.,10.),0.,
                                     attachment_scores={known.key:(35.,inf)})
        self.assertEqual(unverified.tier(exploratory),JOINT_ROUTE)
        self.assertEqual(set(unverified.ordered),set(candidates))

    def test_joint_fixed_attachment_priority_respects_critical_source(self):
        from search_test.search import joint_frontier_plan
        from math import inf
        # Fixed source 1 is the bottleneck, not source 0. A promising
        # score on source 0 alone must not outrank a critical attachment.
        a=Candidate((1,1),10.,(1000.,1000.,1000.),(10.,20.,0.))
        b=Candidate((1,2),20.,(1000.,1000.,1000.),(20.,30.,0.))
        result=dict(upper_bound_seconds=100.,travel_seconds=100.,
                    individual_seconds=(10.,100.,0.),snap_m=(5.,5.,5.))
        ranked=joint_frontier_plan((a,b),result,(10.,10.,0.),0.,
                                    attachment_scores={a.key:(1.,inf,inf),b.key:(inf,40.,inf)})
        self.assertEqual(ranked.ordered,(b,a))
        self.assertEqual(ranked.tiers,joint_frontier_plan((a,b),result,(10.,10.,0.),0.).tiers)

    def test_sparse_hole_is_not_covered(self):
        row,col=self.key
        keys={(row+i,col+j) for i in range(-1,2) for j in range(-1,2)}-{self.key}
        c=TileCoverage(frozenset(keys))
        self.assertFalse(c.contains(self.center(self.key)))
        self.assertEqual(c.clearance(self.center(self.key)),0)
        self.assertIn(self.key,{s.neighbor for s in c.frontier})
        pts=[self.center((row,col-1)),self.center((row,col+1)),self.center((row-1,col))]
        candidates=c.candidates(pts, speeds=(1.,)*len(pts))
        self.assertIn(self.key,{q.key for q in candidates})
        self.assertFalse(c.certificate(pts,{'travel_seconds':10000,'snap_m':[0]*3},candidates, speeds=(1.,)*len(pts))['checked'])

    def test_internal_edge_not_frontier(self):
        r,c=self.key; other=(r,c+1)
        coverage=TileCoverage(frozenset({self.key,other}))
        self.assertNotIn(other,{s.neighbor for s in coverage.frontier})
        self.assertNotIn(self.key,{s.neighbor for s in coverage.frontier})

    def test_conservative_pair_bound_random(self):
        rng=random.Random(41)
        points=[self.center(self.key), (47.94,56.38),(47.96,56.37)]
        for side in cell_sides(self.key):
            lower,clearance=side_bounds(side,points, speeds=(1.,)*len(points))
            for _ in range(200):
                f=rng.random();x=tuple(a+(b-a)*f for a,b in zip(side.a,side.b))
                ds=[distance(p,x) for p in points]
                true=min(max(ds[i]+ds[j] for j in range(3) if i!=j) for i in range(3))/2
                self.assertLessEqual(lower,true+1e-7)
                for low,d in zip(clearance,ds):self.assertLessEqual(low,d+1e-7)

    def test_snap_not_certified_even_zero_gap(self):
        pts=[(0,0)]*3
        result={'distance_m':0,'travel_seconds':0,'latitude':0,'longitude':0,'individual_m':[0]*3}
        self.assertFalse(select_time_result(result,pts,{'snap_covered':False},10,(1.,)*3)['within_tolerance'])

    def test_sparse_merge_preserves_exact_keys(self):
        row,col=self.key; keys={self.key,(row,col+2)}
        coverage=TileCoverage(frozenset(keys))
        records={k:{'bbox':list(tile_bbox(k)),'timestamp':1.,'raw':{'elements':[]}} for k in keys}
        merged=merge_records(records,coverage.bbox,'test')
        self.assertEqual(merged['tile_count'],2)
        self.assertEqual({tuple(k) for k in merged['tile_keys']},keys)

    def test_latitude_band_boundary_neighbors(self):
        # Widths differ across a 5-degree boundary. Exposed intervals must
        # partition the edge with no gaps (point contacts are harmless).
        for lat in (44.99,45.01,49.99,50.01,-50.01,-49.99):
            k=point_tile((lat,56.36));s,w,n,e=tile_bbox(k)
            for y in (s,n):
                intervals=[(side.a[1],side.b[1]) for side in cell_sides(k) if side.a[0]==side.b[0]==y]
                self.assertAlmostEqual(sum(b-a for a,b in intervals),e-w,places=9)

    def test_prioritize_snap_repair(self):
        from search_test.search import Candidate
        a=Candidate((1,1),100,(1000,1000,1000));b=Candidate((1,2),200,(10,1000,1000))
        self.assertEqual(prioritized([a,b],{'snap_m':[20,1,1]},100)[0],b)
        self.assertEqual(prioritized([a,b],None,100,0),[b])


    def test_expanded_snap_domain_keeps_priority_across_all_rankers(self):
        # The chosen GPS projection is 20 m away, but recovery searched 500 m.
        # A nearby unqueried cell must win over a promising route-only cell.
        near=Candidate((1,1),2000.,(350.,1000.),(2000.,float('inf')))
        far=Candidate((1,2),20.,(900.,1000.),(20.,float('inf')))
        result=dict(snap_m=[20.,0.],snap_domain_m=[500.,100.],
                    travel_seconds=100.,optimal_travel_seconds=100.,
                    individual_seconds=[100.,0.])
        scores={far.key:[1.,float('inf')]}
        speeds=(40.,0.)
        self.assertEqual(prioritized([far,near],result,100.)[0],near)
        ranked=relevant_candidates([far,near],result,speeds,0.)
        self.assertEqual(ranked[0].key,near.key)
        self.assertEqual(rank_graph_frontier(ranked,scores,result,speeds,0.)[0].key,near.key)
        # The coordinator's cache-hit pool uses exactly the same predicate.
        self.assertEqual([c for c in [far,near] if result_snap_needed(c,result)],[near])

    def test_snap_domain_fallback_and_safety_margin(self):
        c=Candidate((1,1),10.,(100.+SAFETY_M,900.))
        self.assertTrue(result_snap_needed(c,{'snap_m':[100.,0.]}))
        self.assertFalse(result_snap_needed(c,{'snap_m':[99.,0.]}))
        self.assertTrue(result_snap_needed(c,{'snap_m':[0.,0.],'snap_domain_m':[100.,0.]}))
        self.assertFalse(result_snap_needed(c,{}))
