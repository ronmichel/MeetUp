"""AP13.3a: separate loaded and additive-extension proof scopes."""
import unittest
from types import SimpleNamespace as NS
from math import inf
from unittest.mock import patch

import test_tiles
from test_car_profile import raw,profiles,east
from tile_test.search import TileCoverage,point_tile
from tile_test.multimodal_global import plan_joint_domains
from tile_test.multimodal_domain_bounds import continuous_domain_bounds,_outside
from tile_test.driving import CAR_CAP_KMH


class ContinuousDomainBoundsTests(unittest.TestCase):
    def fixture(self):
        p=(48.,11.);q=east(p,600.)
        pp=profiles(raw([p,q],[((1,2),{'maxspeed':'36'})]))
        coverage=TileCoverage(frozenset(point_tile(x) for x in (p,q)))
        plan=plan_joint_domains(pp,coverage,(p,q),('taxi','car'),(1.,1.),
                     (5.,5.),(5.,505.),car_expanded_radii=(505.,505.),
                     physical_geometry=True,max_branches=3)
        return p,q,pp,plan

    def test_loaded_speed_and_normal_gps_tighten_bound_without_claiming_global(self):
        p,q,pp,plan=self.fixture()
        b=continuous_domain_bounds(pp,plan,(p,q),('taxi','car'),(1.,1.),(5.,5.),(5.,505.),(505.,505.),
                      physical_geometry=True,clean=True,open_nodes=())
        self.assertAlmostEqual(b.road_cap_mps,10.,places=5)
        self.assertGreater(b.loaded_seconds,29.)
        self.assertLessEqual(b.loaded_seconds,plan.best.lifted.result.travel_seconds)
        self.assertEqual(b.global_seconds,plan.global_lower_seconds)
        self.assertLess(b.global_seconds,b.loaded_seconds)
        self.assertLess(b.conditional_seconds,b.loaded_seconds)
        self.assertEqual(b.outside_seconds,inf)

    def test_zero_graph_budget_and_unsealed_map_keep_geometric_floors(self):
        p,q,pp,plan=self.fixture()
        b=continuous_domain_bounds(pp,plan,(p,q),('taxi','car'),(1.,1.),(5.,5.),(5.,505.),(505.,505.),
                      physical_geometry=True,clean=False,open_nodes=(),max_settled=0,max_arcs=0)
        self.assertEqual(b.graph_seconds,0.)
        self.assertEqual(b.settled,0)
        self.assertEqual(b.graph_reason,'work_limit')
        self.assertEqual(b.outside_seconds,0.)
        self.assertEqual(b.conditional_seconds,b.global_seconds)
        self.assertGreaterEqual(b.road_cap_mps,CAR_CAP_KMH/3.6)

    def test_inconsistent_graph_bound_cannot_override_real_witness(self):
        p,q,pp,plan=self.fixture()
        with patch('tile_test.multimodal_domain_bounds._union_graph',return_value=(inf,1,'complete')):
            b=continuous_domain_bounds(pp,plan,(p,q),('taxi','car'),(1.,1.),(5.,5.),(5.,505.),(505.,505.),
                         physical_geometry=True,clean=True,open_nodes=())
        self.assertEqual(b.graph_seconds,0.)
        self.assertEqual(b.graph_reason,'inconsistent_with_witness')
        self.assertLessEqual(b.loaded_seconds,plan.best.lifted.result.travel_seconds)

    def test_open_segment_interior_is_not_excluded_by_distant_endpoints(self):
        a=(48.,11.);b=east(a,1000.);mid=east(a,500.)
        g=NS(nodes={1:a,2:b},edges=(NS(u=1,v=2),))
        pp={'walking':NS(graph=g),'car':NS(graph=g)}
        v,reason=_outside(pp,(mid,),(10.,),(0.,),mid,((1,a),(2,b)),
                         clean=True,max_open=2,max_edges=2,cancel=None)
        self.assertEqual(v,0.)
        self.assertEqual(reason,'complete')
        v,reason=_outside(pp,(mid,),(10.,),(0.,),mid,((1,a),(2,b)),
                         clean=True,max_open=2,max_edges=1,cancel=None)
        self.assertEqual((v,reason),(0.,'open_edge_budget'))

    def test_all_domain_graph_uses_deferred_hypotheses_not_winning_roots(self):
        from tile_test.multimodal_domain_bounds import _union_graph
        points=((48.,11.),(48.,11.01))
        g=NS(nodes={1:points[0],2:points[1],3:east(points[0],100.),4:east(points[0],600.)},
             edges=(NS(u=1,v=3,length=100.),NS(u=3,v=4,length=500.),NS(u=4,v=2,length=100.)),
             incidence={1:[0],3:[0,1],4:[1,2],2:[2]},spatial_index=object())
        pp={'walking':NS(graph=g),'car':NS(graph=g)}
        def snaps(graph,point,radius,**kw):
            return ((0,0.,0.),(1,0.,100.)) if point==points[0] and radius>50. else ((0,0.,0.),) if point==points[0] else ((2,1.,0.),)
        with patch('tile_test.multimodal_domain_bounds.radius_snaps',snaps):
            normal,_,reason=_union_graph(pp,points,(5.,5.),None,None,(10.,10.),
                                         budget=100,max_roots=10,cancel=None)
            lower,_,_=_union_graph(pp,points,(100.,5.),None,None,(10.,10.),
                                    budget=100,max_roots=10,cancel=None)
            limited,n,_=_union_graph(pp,points,(5.,5.),None,None,(10.,10.),
                                     budget=1,max_roots=10,cancel=None)
            fixed,_,_=_union_graph(pp,points[:1],(5.,),points[1],5.,(10.,),
                                    budget=100,max_roots=10,cancel=None)
        self.assertEqual(reason,'complete')
        self.assertAlmostEqual(normal,25.)
        self.assertEqual(lower,0.)
        self.assertEqual(n,1)
        self.assertLessEqual(limited,normal)
        self.assertAlmostEqual(fixed,50.)
