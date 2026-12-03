"""AP11 exact continuous cell oracle: independent rational grid and LP cases."""
import random
import unittest
from fractions import Fraction as F
from itertools import product

import test_tiles  # standalone package bootstrap
from tile_test.multimodal_continuous import arrival_lines, exact_minimax


class ContinuousTransferTheoremTests(unittest.TestCase):
    def test_fixed_target_order_couples_boarding_and_alighting(self):
        # z0 <= z1; independently preferred endpoints conflict.
        lines=arrival_lines(20,(-10,10),((0,F(3,4)),(F(1,4),1)),orders=((0,1),))
        result=exact_minimax((lines,))
        self.assertEqual(result[0],20)
        a,b=result[2][0].witness(0)
        self.assertEqual(a,b)
        self.assertTrue(F(1,4)<=a<=F(3,4))

    def test_moving_terminal_requires_a_variable_alighting_position(self):
        # Travel from opposite ends of a road at 10 and 5 s per full
        # edge. First source alights exactly at the interior rendezvous.
        taxi=arrival_lines(0,(-90,),((0,1),),terminal=(0,1),
                           terminal_slope=100,orders=((0,1),))
        other=arrival_lines(5,(),(),terminal=(0,1),terminal_slope=-5)
        time,x,selected=exact_minimax((taxi,other))
        self.assertEqual(x,F(1,3))
        self.assertEqual(time,F(10,3))
        self.assertEqual(selected[0].witness(x),(x,))

    def test_reverse_direction_and_isolated_meeting_point(self):
        x=F(2,7)
        lines=arrival_lines(4,(3,-3),((x,1),(0,x)),terminal=(0,1),
                            orders=((0,2),(2,0),(1,2),(2,1)))
        time,point,selected=exact_minimax((lines,))
        self.assertEqual((time,point),(4,x))
        self.assertEqual(selected[0].witness(point),(x,x))

    def test_nonoverlapping_closed_domains_and_tiny_slope_crossing(self):
        a=arrival_lines(1,(),(),terminal=(0,F(1,3)))
        b=arrival_lines(1,(),(),terminal=(F(2,3),1))
        self.assertIsNone(exact_minimax((a,b)))
        tiny=F(1,10**18)
        a=arrival_lines(1,(),(),terminal=(0,1),terminal_slope=tiny)
        b=arrival_lines(1+tiny/2,(),(),terminal=(0,1),terminal_slope=-tiny)
        self.assertEqual(exact_minimax((a,b))[:2],(1+tiny/4,F(1,4)))

    def test_against_independent_exhaustive_grid_on_aligned_cells(self):
        rng=random.Random(27111)
        grid=tuple(F(i,8) for i in range(9))
        # All interval bounds and fixed x are aligned to the grid. The
        # order-polytope vertices lie on it; enumerate independently.
        for _ in range(200):
            n=rng.randrange(3)
            domains=tuple(tuple(sorted(rng.sample(grid,2))) for _ in range(n))
            slopes=tuple(rng.randrange(-20,21) for _ in range(n))
            orders=tuple((i,j) for i in range(n+1) for j in range(n+1)
                         if i!=j and rng.random()<.25)
            lines=arrival_lines(50,slopes,domains,terminal=(0,1),
                                terminal_slope=-3,orders=orders)
            for x in grid:
                feasible=[]
                for z in product(grid,repeat=n):
                    if any(not l<=v<=r for v,(l,r) in zip(z,domains)):continue
                    coords=z+(x,)
                    if any(coords[i]>coords[j] for i,j in orders):continue
                    feasible.append(50+sum(c*v for c,v in zip(slopes,z))-3*x)
                active=[l for l in lines if l.lo<=x<=l.hi]
                self.assertEqual(bool(active),bool(feasible))
                if active:
                    line=min(active,key=lambda l:l.value(x))
                    self.assertEqual(line.value(x),min(feasible))
                    z=line.witness(x)+(x,)
                    self.assertTrue(all(z[i]<=z[j] for i,j in orders))
                    self.assertTrue(all(l<=v<=r for v,(l,r) in zip(z,domains)))

    def test_validation(self):
        for domains,slopes,orders in [(((0,2),),(1,),()),(((0,1),),(1,),((0,2),)),
                                     (((0,1),)*3,(1,1,1),())]:
            with self.assertRaises(ValueError):arrival_lines(0,slopes,domains,orders=orders)
