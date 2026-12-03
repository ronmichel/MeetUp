"""AP14b1: a joint ledger makes bounded, lossless progress on a frozen model."""
import unittest

from test_car_profile import raw,profiles
from test_local_snap_recovery import KEY,xy
from tile_test.search import TileCoverage
from tile_test.multimodal_global import plan_joint_domains


class JointContinuationTests(unittest.TestCase):
    def setUp(self):
        points=[xy(x*50,y*50) for y in range(3) for x in range(3)]
        ways=[]
        for y in range(3):
            for x in range(3):
                n=3*y+x+1
                for other in ([n+1] if x<2 else [])+([n+3] if y<2 else []):
                    ways.append(((n,other),{'maxspeed':'30'}))
        self.args=(profiles(raw(points,ways)),TileCoverage(frozenset({KEY})),
                   (points[0],points[2],points[8]),('taxi',)*3,(1.4,)*3,(.1,)*3,(.1,)*3)
        self.kw=dict(car_expanded_radii=(.1,)*3,tolerance=0.,physical_geometry=False)

    def test_bounded_resume_matches_exhaustive(self):
        token=object()
        p=plan_joint_domains(*self.args,**self.kw,max_branches=5,resume_token=token)
        self.assertEqual(len(p.branches),5)
        self.assertEqual(len(p.deferred),22)
        self.assertIsNotNone(p.best)
        for _ in range(6):
            if not p.deferred:break
            old=p
            p=plan_joint_domains(*self.args,**self.kw,max_branches=5,previous=old,resume_token=token)
            self.assertLess(len(p.deferred),len(old.deferred))
            self.assertLessEqual(len(p.branches)-len(old.branches),5)
            self.assertTrue(all(a is b for a,b in zip(old.branches,p.branches)))
            self.assertLessEqual(p.best.lifted.result.travel_seconds,old.best.lifted.result.travel_seconds)
            self.assertGreaterEqual(p.solves,old.solves)
            self.assertEqual(len(p.branches)+len(p.pruned)+len(p.deferred),27)
            self.assertEqual(p.floors,old.floors)
        self.assertFalse(p.deferred)
        full=plan_joint_domains(*self.args,**self.kw,max_branches=27)
        self.assertEqual(set(b.reference_modes for b in p.branches),set(b.reference_modes for b in full.branches))
        self.assertAlmostEqual(p.best.lifted.result.travel_seconds,full.best.lifted.result.travel_seconds)
        self.assertIsNone(p.continuous_bounds)
        self.assertIsNone(p.static_refinement)

    def test_rejects_changed_generation_and_inputs(self):
        token=object()
        p=plan_joint_domains(*self.args,**self.kw,max_branches=5,resume_token=token)
        with self.assertRaises(ValueError):
            plan_joint_domains(*self.args,**self.kw,previous=p,resume_token=object())
        with self.assertRaises(ValueError):
            plan_joint_domains(*self.args,**self.kw,previous=p)
        with self.assertRaises(ValueError):
            plan_joint_domains(*self.args,**{**self.kw,'tolerance':1.},previous=p,resume_token=token)
        with self.assertRaises(ValueError):
            plan_joint_domains(dict(self.args[0]),*self.args[1:],**self.kw,previous=p,resume_token=token)
