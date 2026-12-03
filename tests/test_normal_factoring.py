"""Proof-gated factoring: exact local comparison against the full ledger."""
import unittest
from dataclasses import replace
from unittest.mock import patch
from test_car_profile import raw,profiles
from test_local_snap_recovery import KEY,xy
from tile_test.search import TileCoverage
from tile_test.multimodal_global import plan_joint_domains
from tile_test.multimodal_joint_recovery import normal_domain_dominance


class NormalFactoringTests(unittest.TestCase):
    def fixture(self,n=4,fixed=False):
        points=[xy(50*x,50*y) for y in range(3) for x in range(3)]
        ways=[((3*y+x+1,3*y+x+2),{'maxspeed':'30'})
              for y in range(3) for x in range(2)]
        ways += [((3*y+x+1,3*y+x+4),{'maxspeed':'30'})
                 for y in range(2) for x in range(3)]
        pp=profiles(raw(points,ways))
        starts=tuple(points[i] for i in (0,2,6,8)[:n])
        r=(5.,)*(n+int(fixed))
        return (pp,TileCoverage(frozenset({KEY})),starts,('taxi',)*n,(1.4,)*n,r,r),dict(
            car_expanded_radii=(505.,)*n,target_point=points[4] if fixed else None,
            traffic_sources=tuple(range(n)),physical_geometry=True,tolerance=0.)

    def test_free_and_fixed_normal_match_exhaustive(self):
        for n,fixed in ((2,False),(3,False),(4,False),(2,True),(3,True)):
            with self.subTest(n=n,fixed=fixed):
                args,kw=self.fixture(n,fixed)
                reference=plan_joint_domains(*args,**kw,max_branches=3**n)
                fast=plan_joint_domains(*args,**kw,max_branches=5,factor_normal=True)
                self.assertEqual(len(fast.branches),3)
                self.assertEqual(len(fast.normal_subsumed),3**n-3)
                self.assertEqual(set(fast.pruned),set(fast.normal_subsumed))
                self.assertFalse(fast.deferred)
                self.assertEqual(fast.floors,reference.floors)
                self.assertAlmostEqual(fast.best.lifted.result.travel_seconds,
                                       reference.best.lifted.result.travel_seconds,places=6)
                self.assertLess(fast.solves,reference.solves)
                self.assertTrue(all(b.reference.stage==1 for b in reference.branches))

    def test_recovery_or_timeout_does_not_authorize_omission(self):
        args,kw=self.fixture(3)
        p=plan_joint_domains(*args,**kw,max_branches=3)
        bad=replace(p.branches[1],reference=replace(p.branches[1].reference,stage=5))
        self.assertFalse(normal_domain_dominance(args[0],(p.branches[0],bad,p.branches[2]),args[3],args[5]))
        self.assertFalse(normal_domain_dominance(args[0],p.branches,args[3],args[5],time_budget=0.))
        with patch('tile_test.multimodal_global.normal_domain_dominance',return_value=False):
            fallback=plan_joint_domains(*args,**kw,max_branches=5,factor_normal=True)
        self.assertFalse(fallback.normal_subsumed)
        self.assertEqual(len(fallback.branches),5)
        self.assertEqual(len(fallback.deferred),22)

    def test_generation_and_unsealed_map_keep_fallback(self):
        args,kw=self.fixture(3)
        p=plan_joint_domains(*args,**kw,max_branches=5,factor_normal=True,clean=False)
        self.assertFalse(p.normal_subsumed)
        self.assertTrue(p.deferred)
        token=object()
        p=plan_joint_domains(*args,**kw,max_branches=5,resume_token=token)
        with self.assertRaises(ValueError):
            plan_joint_domains(*args,**kw,max_branches=5,resume_token=token,
                               previous=p,factor_normal=True)
