"""AP13.3c: source-scoped geography; long edges and incomplete snapshots."""
import unittest
from types import SimpleNamespace as NS
from math import inf
from unittest.mock import patch

import test_tiles
from test_local_snap_recovery import KEY,xy
from tile_test.search import TileCoverage,Side
from tile_test.multimodal_snapshot_bounds import snapshot_lower_bound
from tile_test.multimodal_domain_bounds import _via
from tile_test.routing import distance,interpolate


class SnapshotBoundsTests(unittest.TestCase):
    def setUp(self):
        self.coverage=TileCoverage(frozenset({KEY}))
        self.points=(xy(-100),xy(100))
        self.continuous=NS(global_seconds=1.,full_radius_loaded_seconds=10.,
                           loaded_seconds=1000.)
        self.kw=dict(caps=(10.,10.),radii=(5.,5.),free=(0.,0.),
                     continuous=self.continuous,geometry_limit=(100.,'segment_span'),
                     clean=True)

    def test_source_bound_uses_all_roots_not_selected_hypothesis(self):
        r=snapshot_lower_bound(self.coverage,self.points,**self.kw)
        self.assertTrue(r.root_edges_covered)
        self.assertEqual(r.reason,'segment_span')
        self.assertGreater(r.escape_seconds,10.)
        self.assertEqual(r.lower_seconds,10.)
        self.assertLess(r.lower_seconds,self.continuous.loaded_seconds)

    def test_unseen_overhang_prevents_snap_certificate(self):
        for limit in ((100000.,'segment_span'),None):
            r=snapshot_lower_bound(self.coverage,self.points,**dict(self.kw,geometry_limit=limit))
            self.assertEqual(r.lower_seconds,1.)
            self.assertFalse(r.root_edges_covered)
        r=snapshot_lower_bound(self.coverage,self.points,**dict(self.kw,clean=False))
        self.assertEqual(r.reason,'source_unsealed')
        self.assertEqual(r.lower_seconds,1.)

    def test_incomplete_frontier_scan_never_claims_minimum(self):
        r=snapshot_lower_bound(self.coverage,self.points,**dict(self.kw,max_samples=0))
        self.assertEqual(r.reason,'frontier_work_limit')
        self.assertFalse(r.root_edges_covered)
        self.assertEqual(r.escape_seconds,0.)
        self.assertEqual(r.lower_seconds,1.)

    def test_fixed_target_with_free_gps_and_terminal_ball(self):
        p,q=self.points
        kw=dict(self.kw,caps=(10.,),radii=(10.,10.),free=(10.,),target=q)
        r=snapshot_lower_bound(self.coverage,(p,),**kw)
        self.assertEqual(r.lower_seconds,10.)
        r=snapshot_lower_bound(self.coverage,(p,),**dict(kw,radii=(10.,100000.)))
        self.assertEqual(r.reason,'padded_snap_unsealed')
        self.assertFalse(r.root_edges_covered)

    def test_hole_and_long_edge_midpoint_are_included(self):
        # A hole can be much closer than an outer boundary; never replace
        # the union by its bounding rectangle.
        p,q=self.points
        s=Side((1,2),xy(0,-10),xy(0,10))
        c=NS(contains=lambda p:True,frontier=(s,))
        r=snapshot_lower_bound(c,self.points,**dict(self.kw,geometry_limit=(0.,'segment_span')))
        self.assertLess(r.lower_seconds,10.1)
        # Entire long overhang midpoint can be very close even though both
        # endpoints are far. Enclosing by H must weaken the escape proof.
        a,b=xy(-1000,1000),xy(1000,1000)
        c.frontier=(Side(None,a,b),)
        unpadded=snapshot_lower_bound(c,self.points,**dict(self.kw,geometry_limit=(0.,'segment_span')))
        padded=snapshot_lower_bound(c,self.points,**dict(self.kw,geometry_limit=(900.,'segment_span')))
        self.assertLessEqual(padded.escape_seconds,unpadded.escape_seconds)
        self.assertLessEqual(padded.lower_seconds,unpadded.lower_seconds)
