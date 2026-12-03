"""AP12 residual continuous branch-and-bound contracts."""
import unittest
from fractions import Fraction as F
import random

import test_tiles
from tile_test.multimodal_continuous_search import Cell,Template,search_cells


def affine(cell,x,z):
    return tuple(t.cost(x,row) for t,row in zip(cell.templates,z)), (x,z)


class ContinuousSearchTests(unittest.TestCase):
    def test_exact_moving_cell_closes_without_splitting(self):
        c=Cell((Template(0,(-90,),((0,1),),100,((0,1),)),Template(5,(),(),-5)))
        r=search_cells((c,),affine,classify=lambda c:'exact')
        self.assertEqual(r.upper_seconds,F(10,3))
        self.assertEqual(r.best.terminal,F(1,3))
        self.assertEqual(r.lower_seconds,r.upper_seconds)
        self.assertEqual((r.processed,r.exact,len(r.pending)),(1,1,0))

    def test_forbidden_zero_ride_never_becomes_upper(self):
        c=Cell((Template(0,(-1,1),((0,1),(0,1)),orders=((0,1),)),),(0,0))
        def verify(c,x,z):return affine(c,x,z) if z[0][0]<z[0][1] else None
        # Positive ride exists; infimum is zero, unattained.
        r=search_cells((c,),verify,tolerance=F(1,32),max_cells=512)
        self.assertIsNotNone(r.best)
        self.assertGreater(r.upper_seconds,0)
        self.assertEqual(r.lower_seconds,0)
        self.assertTrue(r.within_tolerance)
        self.assertLess(r.best.transfers[0][0],r.best.transfers[0][1])

    def test_rejected_atomic_cell_is_not_infeasibility(self):
        c=Cell((Template(4,(),()),),(0,0))
        r=search_cells((c,),lambda *a:None)
        self.assertEqual(r.lower_seconds,4)
        self.assertIsNone(r.best)
        self.assertEqual(len(r.pending),1)
        self.assertFalse(r.proven_infeasible)
        r=search_cells((c,),lambda *a:None,classify=lambda c:'empty')
        self.assertTrue(r.proven_infeasible)

    def test_work_budget_keeps_unexamined_roots(self):
        roots=(Cell((Template(5,(),()),),(0,0)),Cell((Template(2,(),()),),(0,0)))
        r=search_cells(roots,affine,max_cells=1)
        self.assertEqual(r.upper_seconds,5)
        self.assertEqual(r.lower_seconds,0)
        self.assertFalse(r.within_tolerance)
        self.assertEqual(len(r.pending),1)
        r=search_cells(roots,affine,max_cells=0)
        self.assertEqual(len(r.pending),2)
        self.assertIsNone(r.best)
        self.assertEqual(r.lower_seconds,0)

    def test_initial_incumbent_is_revalidated_even_without_budget(self):
        c=Cell((Template(2,(1,),((0,1),)),),(0,0))
        r=search_cells((c,),affine,initial=(c,0,((F(1,2),),)),max_cells=0)
        self.assertEqual(r.upper_seconds,F(5,2))
        self.assertEqual(r.lower_seconds,0)
        with self.assertRaises(ValueError):search_cells((c,),affine,initial=(c,0,((2,),)))
        with self.assertRaises(ValueError):search_cells((c,),lambda *a:None,initial=(c,0,((0,),)))

    def test_bad_exact_or_lower_contract_fails_loudly(self):
        c=Cell((Template(4,(),()),),(0,0))
        with self.assertRaises(ValueError):search_cells((c,),lambda *a:None,classify=lambda c:'exact')
        with self.assertRaises(ValueError):search_cells((c,),lambda *a:((3,),None))
        with self.assertRaises(ValueError):search_cells((c,),lambda *a:((5,),None),classify=lambda c:'exact')
        with self.assertRaises(ValueError):search_cells((c,),affine,max_cells=-1)
        with self.assertRaises(ValueError):search_cells((c,Cell(c.templates*2)),affine)

    def test_random_closed_cells_against_independent_affine_intersection(self):
        rng=random.Random(1212)
        for _ in range(250):
            rows=tuple((rng.randrange(10,40),rng.randrange(-10,11)) for _ in range(rng.randrange(2,5)))
            cuts={F(0),F(1)}
            for i,(b,m) in enumerate(rows):
                for d,n in rows[i+1:]:
                    if m!=n and 0<=(x:=F(d-b,m-n))<=1:cuts.add(x)
            truth=min(max(b+m*x for b,m in rows) for x in cuts)
            c=Cell(tuple(Template(b,(),(),m) for b,m in rows))
            r=search_cells((c,),affine,max_cells=1)
            self.assertEqual(r.lower_seconds,truth)
            self.assertEqual(r.upper_seconds,truth)
            self.assertTrue(r.within_tolerance)

    def test_cancellation(self):
        c=Cell((Template(4,(),()),))
        class Cancel(Exception):pass
        def stop():raise Cancel()
        with self.assertRaises(Cancel):search_cells((c,),affine,check=stop)
