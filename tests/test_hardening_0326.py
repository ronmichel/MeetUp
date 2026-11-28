"""Regression tests for v0.3.25 audit findings."""
import math
import unittest
import test_optimistic_boundary_and_closures as closure_fixture
from tile_test.driving import choices, position_allowed


class ClosureSnapTests(unittest.TestCase):
    def test_nearest_open_boundary_within_radius(self):
        case=closure_fixture.PartialClosures();case.setUp()
        profile=case.pp['car']
        found=choices(profile,case.p(.41),100,position_filter=position_allowed(profile,case.costs,case.pieces),endpoint_edges={0})
        self.assertEqual(len(found),1)
        self.assertAlmostEqual(found[0][1],.4)
        self.assertAlmostEqual(found[0][2],10,places=3)
        from test_traffic import solve_profiles,CAP
        result,_=solve_profiles(case.pp,[case.p(.1),case.p(.41)],['car','stationary'],[CAP,0],100,car_times=case.costs,car_pieces=case.pieces)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['travel_seconds'],.3*case.base+10/(5/3.6),places=3)
