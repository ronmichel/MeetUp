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

    def test_large_graph_scan_limit_does_not_disable_bounded_index_search(self):
        p,q,pp,plan=self.fixture()
        with patch('tile_test.multimodal_domain_bounds._union_graph',return_value=(10.,7,'work_limit')) as graph:
            b=continuous_domain_bounds(pp,plan,(p,q),('taxi','car'),(1.,1.),(5.,5.),(5.,505.),(505.,505.),
                         physical_geometry=True,clean=True,open_nodes=(),max_edges=0,max_settled=7,max_gps_settled=0)
        graph.assert_called_once()
        self.assertEqual(graph.call_args.kwargs['budget'],7)
        self.assertEqual((b.graph_seconds,b.settled,b.graph_reason),(10.,7,'work_limit'))
        self.assertEqual(b.outside_reason,'complete')
        self.assertEqual(b.outside_seconds,inf)
        self.assertGreaterEqual(b.conditional_seconds,b.global_seconds)

    def test_fixed_target_one_reverse_search_bounds_all_sources(self):
        from tile_test.multimodal_domain_bounds import _union_graph
        p,q,pp,plan=self.fixture()
        # Real index prerequisites may depend on the caller's prior
        # snapping; explicitly initialize them for this regression.
        for profile in pp.values():
            _=profile.graph.spatial_index,profile.graph.incidence
        with patch('tile_test.multimodal_domain_bounds._distances',return_value=((300.,600.),5,False)) as solve:
            lower,used,reason=_union_graph(pp,(p,p),(5.,5.),q,5.,(10.,5.),
                                           budget=8,max_roots=100,cancel=None)
        solve.assert_called_once()
        self.assertEqual(len(solve.call_args.args[2]),2)
        self.assertEqual(used,5)
        self.assertEqual(reason,'work_limit')
        self.assertAlmostEqual(lower,120.)

    def test_weighted_union_uses_slow_corridor_not_distant_max_speed(self):
        from tile_test.multimodal_domain_bounds import _union_graph
        from test_local_snap_recovery import xy
        points=[xy(100*i) for i in range(7)]+[xy(0,500),xy(100,500)]
        ways=[((i,i+1),{'maxspeed':'18'}) for i in range(1,7)]
        ways.append(((8,9),{'maxspeed':'144'}))
        pp=profiles(raw(points,ways))
        for p in pp.values():_=p.graph.spatial_index,p.graph.incidence,p.by_edge
        # Root sets deliberately include both endpoints of the first/last
        # edges. The remaining four 100m edges cost 80 seconds at 18km/h.
        opts=dict(budget=100,max_roots=100,cancel=None)
        a,b=points[0],points[6]
        old,_,_=_union_graph(pp,(a,b),(1.,1.),None,None,(40.,40.),**opts)
        weighted,n,reason=_union_graph(pp,(a,b),(1.,1.),None,None,(40.,40.),
                                    weighted_budget=100,foot=(1.,1.),**opts)
        fixed,_,_=_union_graph(pp,(a,),(1.,),b,1.,(40.,),
                                    weighted_budget=100,foot=(1.,),**opts)
        traffic,_,_=_union_graph(pp,(a,),(1.,),b,1.,(40.,),
                                    weighted_budget=100,foot=(1.,),traffic=True,**opts)
        self.assertAlmostEqual(old,5.,places=3)
        self.assertAlmostEqual(weighted,40.,places=3)
        self.assertAlmostEqual(fixed,80.,places=3)
        self.assertLess(traffic,fixed)
        self.assertGreater(n,0)
        self.assertEqual(reason,'complete')
        for budget in (1,2,3,4):
            value,used,_=_union_graph(pp,(a,b),(1.,1.),None,None,(40.,40.),
                    budget=budget,weighted_budget=budget,foot=(1.,1.),max_roots=100,cancel=None)
            self.assertLessEqual(value,weighted+1e-7)
            self.assertLessEqual(used,2*budget)

    def test_weighted_bound_below_real_mixed_mode_interior_witness(self):
        from test_local_snap_recovery import xy
        points=[xy(100*i) for i in range(7)]
        pp=profiles(raw(points,[((i,i+1),{'maxspeed':str(18 if i%2 else 36)})
                                  for i in range(1,7)]))
        a,b=xy(20),xy(580)
        cov=TileCoverage(frozenset(point_tile(x) for x in (a,b)))
        for modes in (('taxi','taxi'),('walking','taxi'),('car','taxi')):
            plan=plan_joint_domains(pp,cov,(a,b),modes,(1.,1.5),(5.,5.),(5.,5.),
                       car_expanded_radii=(5.,5.),physical_geometry=True,max_branches=9)
            bound=continuous_domain_bounds(pp,plan,(a,b),modes,(1.,1.5),(5.,5.),(5.,5.),(5.,5.),
                         physical_geometry=True,clean=True,open_nodes=())
            self.assertIsNotNone(plan.best)
            self.assertLessEqual(bound.graph_seconds,plan.best.lifted.result.travel_seconds+1e-7)
            self.assertLessEqual(bound.loaded_seconds,plan.best.lifted.result.travel_seconds+1e-7)
            self.assertEqual(bound.global_seconds,plan.global_lower_seconds)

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

    def test_regional_outside_uses_only_existing_complete_incidence(self):
        from test_local_snap_recovery import xy
        a,b=xy(-500),xy(500)
        e=NS(u=1,v=2)
        class RegionalEdges:
            def __len__(self):return 150000
            def __iter__(self):raise AssertionError('must not scan regional edges')
            def __getitem__(self,j):
                if j!=90000:raise AssertionError('unexpected edge access')
                return e
        g=NS(nodes={1:a,2:b},edges=RegionalEdges(),incidence={1:[90000],2:[90000]})
        pp={'walking':NS(graph=g),'car':NS(graph=g)}
        points=(xy(0,500),xy(0,600));caps=(10.,10.);free=(0.,0.)
        kwargs=dict(clean=True,max_open=10,cancel=None)
        opens=((1,a),(2,b))
        indexed=_outside(pp,points,caps,free,None,opens,max_edges=4,**kwargs)
        small=NS(nodes=g.nodes,edges=(e,))
        brute=_outside({'walking':NS(graph=small),'car':NS(graph=small)},
                       points,caps,free,None,opens,max_edges=4,**kwargs)
        self.assertEqual(indexed,brute)
        self.assertEqual(indexed[1],'complete')
        self.assertEqual(_outside(pp,points,caps,free,None,opens,max_edges=3,**kwargs),
                         (0.,'open_edge_budget'))
        self.assertEqual(_outside(pp,points,caps,free,None,(),max_edges=0,**kwargs),
                         (inf,'complete'))

    def test_indexed_outside_checks_identity_and_includes_edges_without_arcs(self):
        from test_local_snap_recovery import xy
        a,b=xy(-500),xy(500);mid=xy(0)
        e=NS(u=1,v=2)
        g=NS(nodes={1:a,2:b},edges=(e,),incidence={1:[0],2:[0]})
        # No routing arcs at all: physical segment interior still matters.
        pp={'walking':NS(graph=g,arcs=()),'car':NS(graph=g,arcs=())}
        kwargs=dict(clean=True,max_open=10,max_edges=4,cancel=None)
        v,reason=_outside(pp,(mid,),(10.,),(0.,),mid,((1,a),(2,b)),**kwargs)
        self.assertEqual((v,reason),(0.,'complete'))
        # Same node number but distinct geometry must not mark the
        # physical segment open. Node-only candidates remain included.
        v,reason=_outside(pp,(mid,),(10.,),(0.,),mid,((1,a),(2,xy(600))),**kwargs)
        self.assertGreater(v,90.)
        self.assertEqual(reason,'complete')

    def test_segment_subdivision_strengthens_full_arc_floor(self):
        from tile_test.multimodal_domain_bounds import _segment_via
        from tile_test.routing import distance,interpolate
        from test_local_snap_recovery import xy
        a,b=xy(-500),xy(500)
        start=xy(0,500);target=xy(0,600)
        old,_=_segment_via((start,),(10.,),(0.,),target,a,b,max_splits=0)
        new,used=_segment_via((start,),(10.,),(0.,),target,a,b,max_splits=4)
        self.assertGreater(new,old+30.)
        self.assertEqual(used,4)
        for k in range(101):
            q=interpolate(a,b,k/100)
            feasible=(distance(start,q)+distance(q,target))/10.
            self.assertLessEqual(new,feasible+1e-7)
        # Work exhausted without proving the exact minimum is fine.
        for n in range(5):
            v,used=_segment_via((start,),(10.,),(0.,),target,a,b,max_splits=n)
            self.assertLessEqual(used,n)
            self.assertGreaterEqual(v,old)
            self.assertLessEqual(v,new)
        # A true zero in the middle must survive subdivision.
        self.assertEqual(_segment_via((xy(0),),(10.,),(0.,),xy(0),a,b)[0],0.)

    def test_segment_subdivision_is_conservative_for_moving_sources(self):
        from tile_test.multimodal_domain_bounds import _segment_via,_via
        from tile_test.routing import interpolate
        from test_local_snap_recovery import xy
        import random
        rng=random.Random(11202)
        for _ in range(30):
            a,b=xy(rng.uniform(-2000,-500),0),xy(rng.uniform(500,2000),0)
            points=tuple(xy(rng.uniform(-2000,2000),rng.uniform(-2000,2000)) for _ in range(3))
            caps=(1.4,10.,35.);free=(0.,20.,500.)
            old,_=_segment_via(points,caps,free,None,a,b,max_splits=0)
            floor,used=_segment_via(points,caps,free,None,a,b,max_splits=4)
            self.assertGreaterEqual(floor,old)
            self.assertLessEqual(used,4)
            for k in range(51):
                q=interpolate(a,b,k/50)
                self.assertLessEqual(floor,_via(points,caps,free,None,q,0.)+1e-7)

    def test_outside_subdivision_budget_never_discards_unvisited_segment(self):
        from test_local_snap_recovery import xy
        # The second segment contains the true zero. Even if all optional
        # splitting work was spent on the first, inspect it conservatively.
        a,b,c,d=xy(-500,1000),xy(500,1000),xy(-500),xy(500)
        g=NS(nodes={1:a,2:b,3:c,4:d},edges=(NS(u=1,v=2),NS(u=3,v=4)),
             incidence={1:[0],2:[0],3:[1],4:[1]})
        pp={'walking':NS(graph=g),'car':NS(graph=g)}
        result=_outside(pp,(xy(0),),(10.,),(0.,),xy(0),tuple(g.nodes.items()),
                        clean=True,max_open=10,max_edges=8,max_splits=1,cancel=None)
        self.assertEqual(result,(0.,'complete'))

    def test_loaded_gps_domain_keeps_unknown_and_wider_car_alternatives(self):
        from tile_test.multimodal_domain_bounds import _loaded_source_domains
        def branch(mode,radius,projections):
            h=NS(source_index=0,radius=radius,projections=projections)
            return NS(reference_modes=(mode,),reference=NS(domain=NS(strict_hypotheses=(h,))))
        normal=(5.,);expanded=(20.,);wide=(500.,)
        roots=((3,.5,2.),)
        taxi=branch('taxi',5.,roots)
        # Native Taxi cannot stand in for the deferred pure Car row.
        domains=_loaded_source_domains(NS(branches=(taxi,)),('taxi',),normal,expanded,wide)
        self.assertEqual(domains,((('walking',20.,None),('car',500.,None),('car',5.,roots)),))
        car=branch('car',5.,((8,.1,3.),))
        domains=_loaded_source_domains(NS(branches=(taxi,car)),('taxi',),normal,expanded,wide)
        self.assertEqual(domains[0][1],('car',5.,((8,.1,3.),)))
        missing=branch('car',5.,())
        recovered=branch('car',500.,((9,.2,200.),))
        domains=_loaded_source_domains(NS(branches=(taxi,missing,recovered)),('taxi',),normal,expanded,wide)
        self.assertEqual(domains[0][1],('car',500.,((9,.2,200.),)))
        self.assertEqual(_loaded_source_domains(NS(branches=()),('walking',),normal,expanded,wide),
                         ((('walking',20.,None),),))

    def test_loaded_gps_floor_does_not_strengthen_extension_scope(self):
        p,q,pp,plan=self.fixture()
        args=(pp,plan,(p,q),('taxi','car'),(1.,1.),(5.,5.),(5.,505.),(505.,505.))
        with patch('tile_test.multimodal_domain_bounds._union_graph',return_value=(0.,1,'complete')):
            baseline=continuous_domain_bounds(*args,physical_geometry=True,clean=True,open_nodes=(),
                                              max_gps_settled=0)
        with patch('tile_test.multimodal_domain_bounds._union_graph',
                   side_effect=((0.,1,'complete'),(20.,2,'complete'))) as solver:
            tight=continuous_domain_bounds(*args,physical_geometry=True,clean=True,open_nodes=())
        self.assertEqual(tight.graph_seconds,20.)
        self.assertEqual(tight.graph_reason,'gps_domain_complete')
        self.assertEqual(tight.settled,3)
        self.assertEqual(tight.conditional_seconds,baseline.conditional_seconds)
        self.assertEqual(tight.global_seconds,baseline.global_seconds)
        self.assertIn('source_domains',solver.call_args.kwargs)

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


class WeightedChordBoundsTests(unittest.TestCase):
    def test_heterogeneous_triangle_tightens_without_overstating_arrival(self):
        from tile_test.bounds import geometric_lower_seconds,joint_geometric_lower_seconds
        from tile_test.routing import distance
        from test_local_snap_recovery import xy
        # An asymmetric triangle: pairwise bounds need not share one
        # common feasible meeting point. Nonuniform free GPS radii.
        points=(xy(-100,0),xy(100,0),xy(0,170))
        speeds=(1.,1.,1.4);radii=(0.,0.,5.)
        old=geometric_lower_seconds(points,speeds,{'gps_free_snap_m':radii})
        new=joint_geometric_lower_seconds(points,speeds,radii)
        self.assertGreater(new,old)
        for x in range(-150,151,15):
            for y in range(-50,201,15):
                q=xy(x,y)
                feasible=max(max(0.,distance(p,q)-r)/v for p,v,r in zip(points,speeds,radii))
                self.assertLessEqual(new,feasible+1e-7)

    def test_fixed_target_and_pair_preserve_existing_bound(self):
        from tile_test.bounds import geometric_lower_seconds,joint_geometric_lower_seconds
        from test_local_snap_recovery import xy
        p=(xy(0),xy(100),xy(200))
        for points,speeds,radii in ((p[:2],(1.,10.),(5.,10.)),(p,(1.,10.,0.),(5.,10.,0.))):
            self.assertEqual(joint_geometric_lower_seconds(points,speeds,radii),
                             geometric_lower_seconds(points,speeds,{'gps_free_snap_m':radii}))

    def test_seeded_four_source_bound_against_feasible_geometric_witnesses(self):
        import random
        from tile_test.bounds import geometric_lower_seconds,joint_geometric_lower_seconds
        from tile_test.routing import distance
        from test_local_snap_recovery import xy
        rng=random.Random(1104)
        for _ in range(80):
            points=tuple(xy(rng.uniform(-5000,5000),rng.uniform(-5000,5000)) for _ in range(4))
            speeds=tuple(rng.uniform(.9,44.) for _ in points)
            radii=tuple(rng.uniform(0.,500.) for _ in points)
            lower=joint_geometric_lower_seconds(points,speeds,radii)
            self.assertGreaterEqual(lower,geometric_lower_seconds(points,speeds,{'gps_free_snap_m':radii}))
            for j in range(10):
                q=xy(rng.uniform(-5000,5000),rng.uniform(-5000,5000))
                upper=max(max(0.,distance(p,q)-r)/v for p,v,r in zip(points,speeds,radii))
                self.assertLessEqual(lower,upper+1e-7)
