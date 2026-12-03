"""Independent small-graph checks for the experimental local layered solver."""
import math
import random
import unittest

import test_tiles  # standalone package bootstrap
from tile_test.driving import Arc,Profile,CostOverlay
from tile_test.routing import Edge,Graph
from tile_test.multimodal import (Attachment,Source,Layer,Segment,Transfer,solve_local)
from tile_test.cancellation import SearchSuperseded


def profile(edges,*,car=False):
    # Synthetic distance units; geometry is used only for meeting positions.
    nodes={n:(48.,11.+n*.001) for row in edges for n in row[:2]}
    rows=[];arcs=[]
    for j,(u,v,length,f,b) in enumerate(edges):
        rows.append(Edge(u,v,length,f,b))
        if f:arcs.append(Arc(j,True,u,v,length,length/10 if car else length,100+j))
        if b:arcs.append(Arc(j,False,v,u,length,length/10 if car else length,100+j))
    return Profile(Graph(nodes,rows),tuple(arcs),frozenset(nodes),{},
                   target_edges=frozenset(range(len(rows))) if car else None)


def at(p,node,seconds=0.):
    for j,e in enumerate(p.graph.edges):
        if node==e.u:return Attachment(j,0.,seconds)
        if node==e.v:return Attachment(j,1.,seconds)
    raise AssertionError(node)


def fixed(profiles,source,node,**kw):
    walk=profiles['walking']
    return solve_local(profiles,(source,),target_point=walk.graph.nodes[node],
                       target_attachments=((at(walk,node),),),**kw)


def exhaustive(profiles,start,speed,boarding):
    """Bellman-Ford on an independently materialized finite transfer graph."""
    w,c=profiles['walking'],profiles['car']
    labels={(layer,n):math.inf for layer,p in ((0,w),(1,c),(2,w)) for n in p.graph.nodes}
    labels[0,start]=0.
    edges=[]
    for layer,p in ((0,w),(1,c),(2,w)):
        for a in p.arcs:edges.append(((layer,a.u),(layer,a.v),a.base_time_s if layer==1 else a.length/speed))
    for n in w.graph.nodes.keys() & c.stops:
        edges.extend((((0,n),(1,n),boarding),((1,n),(2,n),0.)))
    for _ in range(len(labels)-1):
        changed=False
        for u,v,cost in edges:
            if labels[u]+cost<labels[v]:
                labels[v]=labels[u]+cost;changed=True
        if not changed:break
    return {n:min(labels[0,n],labels[2,n]) for n in w.graph.nodes}


class LayeredTests(unittest.TestCase):
    def test_long_access_and_egress_beat_nearest_car(self):
        w=profile([(1,2,100,True,True),(2,3,2000,True,True),(3,4,50,True,True)])
        c=profile([(2,3,2000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        s=Source('taxi',1.,(at(w,1),))
        r=fixed(profiles,s,4)
        self.assertAlmostEqual(r.travel_seconds,350.)
        self.assertEqual([x.layer for x in r.routes[0].steps if isinstance(x,Segment)],
                         [Layer.WALK_ACCESS,Layer.DRIVE,Layer.WALK_EGRESS])
        self.assertEqual([x.node for x in r.routes[0].steps if isinstance(x,Transfer)],[2,3])
        self.assertAlmostEqual(fixed(profiles,Source('taxi',1.,(at(w,1),),boarding_seconds=2000.),4).travel_seconds,2150.)

    def test_pure_walking_alternative_and_traffic_closure(self):
        w=profile([(1,2,100,True,True),(2,3,100,True,True)])
        c=profile([(1,2,100,True,True),(2,3,100,True,True)],car=True)
        profiles={'walking':w,'car':c}
        s=Source('taxi',1.,(at(w,1),),traffic=True)
        overlay=CostOverlay(c,{(0,True):math.inf,(1,True):math.inf})
        result=fixed(profiles,s,3,overlay=overlay)
        self.assertEqual(result.travel_seconds,200.)
        self.assertFalse(any(isinstance(x,Transfer) for x in result.routes[0].steps))
        result=fixed(profiles,s,3,allowed_arcs=set(),stop_ranges={})
        self.assertEqual(result.travel_seconds,200.)

    def test_interior_meeting_with_direct_start(self):
        w=profile([(1,2,120,True,True)])
        c=profile([(1,2,120,True,True)],car=True)
        profiles={'walking':w,'car':c}
        r=solve_local(profiles,(Source('walking',1.,(Attachment(0,.25),)),
                                 Source('walking',2.,(Attachment(0,1.),))))
        self.assertAlmostEqual(r.travel_seconds,30.)
        self.assertAlmostEqual(r.routes[0].steps[-1].end,.5)
        self.assertAlmostEqual(r.routes[1].steps[-1].end,.5)

    def test_partial_closure_blocks_crossing_not_walk(self):
        w=profile([(1,2,100,True,True),(2,3,100,True,True)])
        c=profile([(1,2,100,True,True),(2,3,100,True,True)],car=True)
        profiles={'walking':w,'car':c}
        overlay=CostOverlay(c,{(0,True):math.inf},{(0,True):((0.,.4,10.),(.4,.6,math.inf),(.6,1.,10.))})
        r=fixed(profiles,Source('taxi',1.,(at(w,1),),traffic=True),3,overlay=overlay)
        self.assertAlmostEqual(r.travel_seconds,110.)
        self.assertEqual([x.node for x in r.routes[0].steps if isinstance(x,Transfer)],[2,3])

    def test_one_way_and_turn_restriction(self):
        w=profile([(1,2,100,True,True),(2,3,100,True,True),(3,4,100,True,True)])
        c=profile([(1,2,100,True,False),(2,3,100,True,False),(3,4,100,True,False)],car=True)
        c.rules={2:[(100,101,'no_straight_on')]}
        profiles={'walking':w,'car':c}
        # Walk to node 2, then drive; no illegal turn or second taxi ride.
        r=fixed(profiles,Source('taxi',1.,(at(w,1),)),4)
        self.assertAlmostEqual(r.travel_seconds,120.)
        self.assertEqual([x.node for x in r.routes[0].steps if isinstance(x,Transfer)],[2,4])
        self.assertAlmostEqual(fixed(profiles,Source('taxi',1.,(at(w,4),)),1).travel_seconds,300.)

    def test_random_fixed_routes_against_independent_expanded_graph(self):
        rng=random.Random(501)
        for _ in range(50):
            w=profile([(i,i+1,rng.randint(10,100),True,True) for i in range(1,7)])
            edges=[(i,i+1,rng.randint(10,100),True,rng.choice((True,False))) for i in range(1,7) if rng.random()<.8]
            if not edges:continue
            c=profile(edges,car=True)
            profiles={'walking':w,'car':c}
            start=rng.randint(1,7);boarding=rng.randint(0,25);speed=rng.choice((1.,1.5,2.))
            expect=exhaustive(profiles,start,speed,boarding)
            for target,value in expect.items():
                with self.subTest(start=start,target=target):
                    r=fixed(profiles,Source('taxi',speed,(at(w,start),),boarding_seconds=boarding),target)
                    self.assertAlmostEqual(r.travel_seconds,value,places=8)
                    self.assertLessEqual(sum(isinstance(x,Transfer) for x in r.routes[0].steps),2)

    def test_cancel_before_search(self):
        with self.assertRaises(SearchSuperseded):
            solve_local({},(),cancel=lambda:True)


    def test_verified_car_stop_interval_is_part_of_minimax_domain(self):
        w=profile([(1,2,100,True,True)])
        c=profile([(1,2,100,True,True)],car=True)
        profiles={'walking':w,'car':c}
        r=solve_local(profiles,(Source('walking',1.,(at(w,1),)),
                                 Source('car',1.,(at(c,2),),traffic=True)),
                      stop_ranges={0:((.4,.6),)})
        self.assertAlmostEqual(r.travel_seconds,40.)
        self.assertAlmostEqual(r.routes[1].car_stop[1],.4)

    def test_boundary_labels_include_nonterminal_drive_and_safe_cutoff(self):
        w=profile([(1,2,100,True,True),(2,3,2000,True,True),(3,4,50,True,True)])
        c=profile([(2,3,2000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        # Upper restriction permits boarding at node 2 only, so the drive
        # arrival at 3 cannot be used as a legal pedestrian terminal.
        r=solve_local(profiles,(Source('taxi',1.,(at(w,1),),traffic=True),),
                      target_point=w.graph.nodes[4],target_attachments=((at(w,4),),),
                      stop_ranges={0:((0.,0.),)},open_nodes=((3,w.graph.nodes[3]),))
        self.assertAlmostEqual(r.travel_seconds,2150.)
        self.assertAlmostEqual(r.boundary[0][2][0],300.)
        self.assertAlmostEqual(r.cutoff[0],2150.)


    def test_frozen_local_pair_and_route_geometry(self):
        from tile_test.multimodal_adapters import frozen_pair,route_features
        # Realistic geometry for the path witness; synthetic distances
        # are still used by the independent time oracle.
        w=profile([(1,2,100,True,True),(2,3,2000,True,True),(3,4,50,True,True)])
        c=profile([(2,3,2000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        source=Source('taxi',1.,(at(w,1),),traffic=True)
        kwargs=dict(target_point=w.graph.nodes[4],target_attachments=((at(w,4),),))
        pair=frozen_pair(profiles,(source,),upper_allowed_arcs={(0,True),(0,False)},
                         upper_overlay=CostOverlay(c,{(0,True):500.}),**kwargs)
        self.assertAlmostEqual(pair.lower.travel_seconds,350.)
        self.assertAlmostEqual(pair.upper.travel_seconds,650.)
        self.assertAlmostEqual(pair.local_gap,300.)
        features=route_features(profiles,source,pair.upper.routes[0],w.graph.nodes[1],w.graph.nodes[4])
        self.assertEqual([x['properties']['mode'] for x in features],['foot','car','foot'])
        self.assertEqual([x['properties']['purpose'] for x in features],['walking_access','driving','walking_egress'])
        no_traffic=frozen_pair(profiles,(source,),upper_allowed_arcs=set(),**kwargs)
        self.assertAlmostEqual(no_traffic.upper.travel_seconds,2150.)
        with self.assertRaises(ValueError):
            frozen_pair(profiles,(source,),lower_overlay=CostOverlay(c,{(0,True):600.}),
                        upper_overlay=CostOverlay(c,{(0,True):500.}),upper_allowed_arcs={(0,True)},**kwargs)

    def test_geographic_first_attachment_bound_is_explicitly_conditional(self):
        from tile_test.multimodal import LocalResult
        from tile_test.multimodal_adapters import first_attachment_lower
        p=(48.,11.)
        result=LocalResult(None,(),0,(10.,20.),((1,p,(10.,20.)),))
        self.assertIsNone(first_attachment_lower(result,(p,p),(1.,2.)))
        self.assertEqual(first_attachment_lower(result,(p,p),(1.,2.),sealed=True),(10.,20.))
        fixed=LocalResult(None,(),0,(10.,),((1,p,(10.,)),))
        self.assertEqual(first_attachment_lower(fixed,(p,),(1.,),sealed=True,fixed_target=p),(10.,))


    def test_interior_transfer_at_gps_projection(self):
        from tile_test.multimodal_split import SplitTopology,candidate_transfers
        from tile_test.multimodal_adapters import route_features
        from tile_test.routing import interpolate
        w=profile([(1,2,1000,True,True)])
        c=profile([(2,1,1000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        s=Source('taxi',1.,(Attachment(0,.25),))
        target=Attachment(0,.75)
        point=interpolate(w.graph.nodes[1],w.graph.nodes[2],.75)
        targets=((target,),)
        candidates=candidate_transfers(profiles,(s,),target_attachments=targets)
        self.assertEqual(candidates,{(1,2):(.25,.75)})
        split=SplitTopology(profiles,candidates)
        r=split.solve((s,),target_point=point,target_attachments=targets)
        self.assertAlmostEqual(r.travel_seconds,50.)
        transfers=[v for v in r.routes[0].steps if isinstance(v,Transfer)]
        self.assertEqual([(v.car_edge,v.fraction) for v in transfers],[(0,.75),(0,.25)])
        self.assertEqual(r.routes[0].start,s.starts[0])
        self.assertEqual(r.routes[0].target,target)
        self.assertEqual([x['properties']['mode'] for x in route_features(profiles,s,r.routes[0],
                         interpolate(w.graph.nodes[1],w.graph.nodes[2],.25),point)],['car'])

    def test_split_preserves_original_u_turn_restriction(self):
        from tile_test.multimodal_split import SplitTopology
        w=profile([(1,2,100,True,True),(2,3,100,True,True),(2,4,100,True,True)])
        c=profile([(1,2,100,True,True),(2,3,100,True,True),(2,4,100,True,True)],car=True)
        c.rules={2:[(100,101,'no_left_turn')]}
        profiles={'walking':w,'car':c}
        split=SplitTopology(profiles,{(1,2):(.5,),(2,3):(.5,)})
        source=Source('car',1.,(at(c,1),))
        r=split.solve((source,),target_point=c.graph.nodes[3],target_attachments=((at(c,3),),))
        # No direct left turn after a split; the shortest legal detour
        # turns around on the third street, then approaches from way 102.
        self.assertAlmostEqual(r.travel_seconds,40.)

    def test_split_traffic_closure_boundary_and_original_witness(self):
        from tile_test.multimodal_split import SplitTopology,candidate_transfers
        w=profile([(1,2,1000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        s=Source('taxi',1.,(at(w,1),),traffic=True)
        overlay=CostOverlay(c,{(0,True):math.inf},{(0,True):((0.,.6,100.),(.6,1.,math.inf))})
        cuts=candidate_transfers(profiles,(s,),overlays=(overlay,))
        self.assertEqual(cuts,{(1,2):(.6,)})
        split=SplitTopology(profiles,cuts)
        r=split.solve((s,),target_point=w.graph.nodes[2],target_attachments=((at(w,2),),),overlay=overlay)
        self.assertAlmostEqual(r.travel_seconds,460.)
        self.assertEqual([v.fraction for v in r.routes[0].steps if isinstance(v,Transfer)],[0.,.6])
        car=[v for v in r.routes[0].steps if isinstance(v,Segment) and v.layer==Layer.DRIVE]
        self.assertEqual([(v.edge,v.start,v.end) for v in car],[(0,0.,.6)])

    def test_no_invented_transfer_at_geometrically_adjacent_edges(self):
        from tile_test.multimodal_split import SplitTopology
        w=profile([(1,2,100,True,True)])
        c=profile([(3,4,100,True,True)],car=True)
        c.graph.nodes[3]=w.graph.nodes[1];c.graph.nodes[4]=w.graph.nodes[2]
        with self.assertRaises(ValueError):
            SplitTopology({'walking':w,'car':c},{(1,2):(.5,)})


    def test_prepare_real_osm_taxi_uses_network_and_strict_car_free_correction(self):
        from test_car_profile import raw,profiles,east
        from tile_test.multimodal_adapters import prepare_local_problem
        from tile_test.routing import distance
        origin=(48.,11.)
        points=[origin,east(origin,100),east(origin,2000),east(origin,2100)]
        p=profiles(raw(points,[((1,2),{'highway':'footway'}),((2,3),{'maxspeed':'36'}),((3,4),{'highway':'footway'})]))
        problem=prepare_local_problem(p,(origin,),('taxi',),(1.,),(5.,),
                                      target_point=points[3],target_radius=5.)
        r=problem.solve(p)
        expected=distance(points[0],points[1])+distance(points[1],points[2])/10+distance(points[2],points[3])
        self.assertAlmostEqual(r.travel_seconds,expected,places=5)
        shifted=(points[1][0]+.00001,points[1][1])
        car=prepare_local_problem(p,(shifted,),('car',),(1.,),(10.,),
                                  target_point=points[2],target_radius=5.)
        self.assertEqual(car.sources[0].starts[0].seconds,0.)
        self.assertEqual(car.sources[0].mode,'car')

    def test_split_pair_uses_union_and_pure_walking_shortcut(self):
        from tile_test.multimodal_adapters import frozen_pair
        from tile_test.routing import interpolate
        w=profile([(1,2,1000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        s=Source('taxi',1.,(Attachment(0,.1),),traffic=True)
        target=Attachment(0,.9)
        overlay=CostOverlay(c,{(0,True):math.inf},{(0,True):((0.,.5,100.),(.5,1.,math.inf))})
        kwargs=dict(target_point=interpolate(w.graph.nodes[1],w.graph.nodes[2],.9),
                    target_attachments=((target,),),interior_transfers=True)
        pair=frozen_pair(profiles,(s,),upper_overlay=overlay,upper_allowed_arcs={(0,True),(0,False)},**kwargs)
        self.assertAlmostEqual(pair.lower.travel_seconds,80.)
        self.assertAlmostEqual(pair.upper.travel_seconds,440.)
        walk=Source('taxi',1.,(Attachment(0,.1),),traffic=True,boarding_seconds=1000.)
        pair=frozen_pair(profiles,(walk,),upper_allowed_arcs=set(),**kwargs)
        self.assertIs(pair.upper,pair.lower)
        self.assertEqual(pair.local_gap,0.)


    def test_strict_car_split_start_does_not_change_parallel_way(self):
        from tile_test.multimodal_split import SplitTopology
        from tile_test.routing import interpolate
        w=profile([(1,2,1000,True,True)])
        # Both arcs have the same endpoints. The strict start belongs to
        # edge 0, not to the faster parallel edge 1.
        c=profile([(1,2,1000,True,True),(1,2,100,True,True)],car=True)
        profiles={'walking':w,'car':c}
        split=SplitTopology(profiles,{(1,2):(.5,)})
        source=Source('car',1.,(Attachment(0,.5),))
        r=split.solve((source,),target_point=c.graph.nodes[2],target_attachments=((Attachment(0,1.),),))
        self.assertAlmostEqual(r.travel_seconds,50.)
        self.assertEqual([x.edge for x in r.routes[0].steps if isinstance(x,Segment)],[0])
        # A fixed target inside the other parallel arc is not reachable
        # by a zero-cost change of road at the virtual split node.
        target=Attachment(1,.5)
        r=split.solve((source,),target_point=interpolate(c.graph.nodes[1],c.graph.nodes[2],.5),
                      target_attachments=((target,),))
        self.assertAlmostEqual(r.travel_seconds,55.)

    def test_boarding_respects_verified_parallel_edge(self):
        from tile_test.multimodal_split import SplitTopology
        w=profile([(1,2,1000,True,True)])
        c=profile([(1,2,1000,True,True),(1,2,100,True,True)],car=True)
        profiles={'walking':w,'car':c}
        split=SplitTopology(profiles,{(1,2):(.5,)})
        s=Source('taxi',1.,(Attachment(0,.5),),traffic=True)
        r=split.solve((s,),target_point=w.graph.nodes[2],target_attachments=((at(w,2),),),
                      stop_ranges={0:((.5,1.),)})
        self.assertAlmostEqual(r.travel_seconds,50.)
        self.assertTrue(all(x.edge==0 for x in r.routes[0].steps
                            if isinstance(x,Segment) and x.layer==Layer.DRIVE))

    def test_start_at_boundary_of_closed_child_uses_open_side(self):
        from tile_test.multimodal_split import SplitTopology
        w=profile([(1,2,1000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        split=SplitTopology(profiles,{(1,2):(.5,)})
        overlay=CostOverlay(c,{(0,True):math.inf,(0,False):math.inf},
                    {(0,True):((0.,.5,100.),(.5,1.,math.inf)),
                     (0,False):((0.,.5,100.),(.5,1.,math.inf))})
        s=Source('car',1.,(Attachment(0,.5),),traffic=True)
        r=split.solve((s,),target_point=c.graph.nodes[1],target_attachments=((at(c,1),),),overlay=overlay)
        self.assertAlmostEqual(r.travel_seconds,50.)


    def test_taxi_alights_at_continuous_optimal_meeting_fraction(self):
        from tile_test.multimodal_split import SplitTopology,candidate_transfers
        from tile_test.multimodal_adapters import route_features
        from tile_test.routing import interpolate
        w=profile([(1,2,1000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        taxi=Source('taxi',1.,(Attachment(0,.1),))
        walk=Source('walking',1.,(Attachment(0,.9),))
        sources=(taxi,walk)
        split=SplitTopology(profiles,candidate_transfers(profiles,sources))
        result=split.solve(sources)
        expected=(.9*1000+.1*100)/(1000+100)
        self.assertAlmostEqual(result.travel_seconds,(expected-.1)*100)
        transfers=[v for v in result.routes[0].steps if isinstance(v,Transfer)]
        self.assertAlmostEqual(transfers[-1].fraction,expected)
        self.assertIsNone(transfers[-1].node)
        features=route_features(profiles,taxi,result.routes[0],interpolate(w.graph.nodes[1],w.graph.nodes[2],.1),result.point)
        self.assertEqual([x['properties']['mode'] for x in features],['car'])

    def test_dense_extra_splits_cannot_improve_piecewise_linear_case(self):
        from tile_test.multimodal_split import SplitTopology,candidate_transfers
        from tile_test.routing import interpolate
        rng=random.Random(44)
        w=profile([(1,2,1000,True,True),(2,3,2000,True,True)])
        c=profile([(1,2,1000,True,True),(2,3,2000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        for n in range(24):
            starts=(Source('taxi',rng.choice((1.,1.5,2.)),(Attachment(0,rng.uniform(.1,.9)),),traffic=True,
                           boarding_seconds=rng.choice((0.,30.,100.))),
                    Source('walking',1.,(Attachment(1,rng.uniform(.1,.9)),)))
            overlay=CostOverlay(c,{(0,True):180.},{(0,True):((0.,.4,300.),(.4,1.,100.))})
            points=candidate_transfers(profiles,starts,overlays=(overlay,))
            exact=SplitTopology(profiles,points).solve(starts,overlay=overlay)
            dense={key:tuple(sorted(set(points.get(key,()))|{i/20 for i in range(1,20)}))
                   for key in ((1,2),(2,3))}
            comparison=SplitTopology(profiles,dense).solve(starts,overlay=overlay)
            with self.subTest(case=n):
                self.assertAlmostEqual(exact.travel_seconds,comparison.travel_seconds,places=6)


    def test_new_parallel_way_can_attach_at_old_segment_interior(self):
        from tile_test.multimodal import LocalResult
        from tile_test.multimodal_adapters import first_attachment_lower,layered_attachment_lower
        from tile_test.routing import interpolate
        w=profile([(1,2,1000,True,True)])
        # Only the walking segment is known; future coverage might add a
        # parallel eligible car way. Both original endpoints are open.
        p=interpolate(w.graph.nodes[1],w.graph.nodes[2],.5)
        boundary=tuple((node,coord,(100.,100.)) for node,coord in w.graph.nodes.items())
        r=LocalResult(None,(),0,(100.,100.),boundary)
        ordinary=first_attachment_lower(r,(p,p),(1.,10.),sealed=True)
        self.assertGreaterEqual(ordinary[1],100.)
        self.assertIsNone(layered_attachment_lower({'walking':w},r,(p,p),(1.,10.),taxi_indices=(1,)))
        corrected=layered_attachment_lower({'walking':w},r,(p,p),(1.,10.),taxi_indices=(1,),sealed=True)
        self.assertEqual(corrected[0],ordinary[0])
        self.assertLess(corrected[1],.001)
        # If either endpoint is strictly covered, an additional coincident
        # incident way is ruled out by the stated full-way query premise.
        sealed_end=LocalResult(None,(),0,(100.,100.),boundary[:1])
        self.assertEqual(layered_attachment_lower({'walking':w},sealed_end,(p,p),(1.,10.),
                          taxi_indices=(1,),sealed=True),
                         first_attachment_lower(sealed_end,(p,p),(1.,10.),sealed=True))


    def test_geographic_proof_keeps_static_lower_separate_from_traffic_upper(self):
        from tile_test.multimodal_adapters import LocalProblem,geographic_proof
        from tile_test.search import Candidate
        from types import SimpleNamespace
        w=profile([(1,2,1000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        origins=(w.graph.nodes[1],w.graph.nodes[2])
        sources=(Source('taxi',1.,(at(w,1),)),Source('taxi',1.,(at(w,2),)))
        problem=LocalProblem(sources,origins,None,None,(frozenset(),)*2)
        static=problem.solve(profiles)
        from tile_test.search import TileCoverage,point_tile
        coverage=TileCoverage(frozenset(point_tile(p) for p in origins))
        candidates=(Candidate(None,1000.,(500.,500.)),)
        proof=geographic_proof(profiles,problem,static,coverage,candidates,(10.,10.),(5.,5.),
                               clean=True,upper_seconds=static.travel_seconds+100.)
        self.assertTrue(proof.snap_covered)
        self.assertLessEqual(proof.lower_seconds,static.travel_seconds+1e-8)
        bad=geographic_proof(profiles,problem,static,coverage,candidates,(10.,10.),(5.,5.),clean=False)
        self.assertFalse(bad.snap_covered)
        self.assertEqual(bad.outside_seconds,0.)


class LayeredTrafficTests(unittest.IsolatedAsyncioTestCase):
    async def test_lazy_refinement_fetches_transfer_support_and_pins_snapshot(self):
        from types import SimpleNamespace
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.traffic.multimodal import refine
        from tile_test.traffic.lazy import Run
        from tile_test.traffic.matching import Observation
        w=profile([(1,2,100,True,True),(2,3,2000,True,True),(3,4,50,True,True)])
        c=profile([(2,3,2000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        s=Source('taxi',1.,(at(w,1),),traffic=True)
        p=LocalProblem((s,),(w.graph.nodes[1],),w.graph.nodes[4],((at(w,4),),),(frozenset(),))
        tile=(13,4346,2847)
        # Match only after fetching the vector tile.
        class Matcher:
            zoom=13
            def edge_tiles(self,j):return {tile}
            def observations(self,vector,raster,**kw):
                obs={(0,d):Observation(200.,200.,200.,'vector') for d in (True,False)} if vector else {}
                return obs,{}, {},0
            def cost_overlay(self,obs,pieces):return {},{}
        matcher=Matcher()
        from tile_test.tile_grid import xyz
        tile=xyz(w.graph.nodes[2])
        calls=[]
        entry=SimpleNamespace(size_bytes=10,expires=300.)
        class Client:
            disabled=False
            cache={}
            def purge(self):pass
            def clock(self):return 0.
            async def fetch(self,kind,tile,settings,**kw):
                calls.append((kind,tile));return entry,'downloaded'
        async def execute(fn,*a):return fn(*a)
        run=Run.start()
        result=await refine(Client(),{'traffic_strategy':'vector','optimization_tolerance':0.},
                            run,matcher,execute,p,profiles)
        self.assertEqual(calls,[('vector',tile)])
        self.assertIs(run.snapshot['vector',tile],entry)
        self.assertAlmostEqual(result.upper.travel_seconds,350.)
        self.assertEqual(result.gap,0.)
        self.assertEqual(result.reason,'local_within_tolerance')
        await refine(Client(),{'traffic_strategy':'vector','optimization_tolerance':0.},
                     run,matcher,execute,p,profiles)
        self.assertEqual(len(calls),1)

    async def test_unknown_traffic_is_not_a_verified_shortcut(self):
        from tile_test.traffic.multimodal import upper_model
        from tile_test.traffic.matching import Observation
        c=profile([(1,2,1000,True,True)],car=True)
        overlay,allowed,stops=upper_model(c,{(0,True):Observation(100.,100.,math.inf,'partial_vector')},{})
        self.assertEqual(allowed,frozenset())
        self.assertEqual(stops,{})
        self.assertEqual(dict(overlay.times),{})


    async def test_staged_recovery_preserves_strict_car_and_expands_only_after_failure(self):
        from tile_test.multimodal_recovery import recover
        from tile_test.search import TileCoverage,point_tile
        from test_car_profile import raw,profiles,east
        p=(48.,11.)
        coords=[p,east(p,100),east(p,1000),east(p,1100)]
        graph=profiles(raw(coords,[((1,2),{'highway':'footway'}),((2,3),{'maxspeed':'36'}),((3,4),{'highway':'footway'})]))
        coverage=TileCoverage(frozenset(point_tile(q) for q in coords))
        # Fixed target outside normal walking snap domain.
        target=(coords[3][0]+.0001,coords[3][1])
        result=recover(graph,coverage,(p,),('taxi',),(1.,),(5.,5.),(5.,30.),target_point=target)
        self.assertTrue(result.feasible)
        self.assertEqual(result.stage,5)
        self.assertEqual(result.radii,(5.,30.))
        # The strict car start stays on the nearest original projection
        # even though its expanded radius includes a different road.
        car=recover(graph,coverage,(coords[1],),('car',),(1.,),(5.,5.),(50.,150.),target_point=target)
        self.assertTrue(car.feasible)
        self.assertEqual(car.radii[0],5.)
        self.assertEqual(car.problem.sources[0].starts[0].seconds,0.)
        self.assertEqual(car.domain.stage,5)
        self.assertEqual(car.domain.radii,car.radii)
        self.assertEqual(car.domain.strict_hypotheses[0].radius,5.)
        self.assertEqual(car.domain.strict_hypotheses[0].origin,coords[1])
        self.assertEqual(car.domain.strict_hypotheses[0].projections[0][:2],
                         (car.problem.sources[0].starts[0].edge,car.problem.sources[0].starts[0].fraction))
        # Taxi has explicitly examined (and found no) normal vehicle snap.
        self.assertEqual(result.domain.strict_hypotheses[0].projections,())
        self.assertIn(0,result.domain.strict_choices())
        self.assertEqual(result.domain.strict_hypotheses[0].radius,5.)


    async def test_joint_recovery_includes_wider_car_when_native_taxi_is_feasible(self):
        from tile_test.multimodal_joint_recovery import iter_joint_recoveries
        from tile_test.search import TileCoverage,point_tile
        from test_car_profile import raw,profiles,east
        p=(48.,11.);coords=[p,east(p,100),east(p,1000),east(p,1100)]
        graph=profiles(raw(coords,[((1,2),{'highway':'footway'}),((2,3),{'maxspeed':'36'}),((3,4),{'highway':'footway'})]))
        coverage=TileCoverage(frozenset(point_tile(q) for q in coords))
        branches=tuple(iter_joint_recoveries(graph,coverage,(p,),('taxi',),(1.,),
                     (5.,5.),(5.,5.),car_expanded_radii=(150.,),target_point=coords[2]))
        self.assertEqual([b.reference_modes for b in branches],[('taxi',),('walking',),('car',)])
        native,walking,car=branches
        self.assertTrue(native.feasible and walking.feasible and car.feasible)
        self.assertEqual(native.reference.stage,1)
        self.assertEqual(car.reference.stage,5)
        self.assertEqual(car.reference.domain.strict_hypotheses[0].radius,150.)
        self.assertFalse(native.lifted.problem.sources[0].car_starts)
        self.assertTrue(car.lifted.problem.sources[0].car_starts)
        self.assertEqual(car.lifted.problem.sources[0].car_starts[0].seconds,0.)
        self.assertEqual(car.lifted.problem.sources[0].starts,())
        self.assertAlmostEqual(car.lifted.result.travel_seconds,car.reference.result.travel_seconds)
        self.assertLess(car.lifted.result.travel_seconds,native.lifted.result.travel_seconds)
        self.assertEqual(car.lifted.problem.sources[0].mode,'taxi')

    async def test_joint_reference_configurations_preserve_non_taxi_sources(self):
        from tile_test.multimodal_joint_recovery import reference_configurations
        modes=('taxi','walking','taxi','car')
        rows=reference_configurations(modes)
        self.assertEqual(rows[0],modes)
        self.assertEqual(len(set(rows)),9)
        self.assertTrue(all(r[1]=='walking' and r[3]=='car' for r in rows))
        self.assertEqual(len(reference_configurations(('taxi',)*4)),81)

    async def test_joint_bounds_budget_retains_every_unexamined_branch(self):
        from tile_test.multimodal_joint_recovery import search_joint_recoveries
        from tile_test.search import TileCoverage,point_tile
        from test_car_profile import raw,profiles,east
        p=(48.,11.);coords=[p,east(p,100),east(p,1000),east(p,1100)]
        graph=profiles(raw(coords,[((1,2),{'highway':'footway'}),((2,3),{'maxspeed':'36'}),((3,4),{'highway':'footway'})]))
        coverage=TileCoverage(frozenset(point_tile(q) for q in coords))
        args=(graph,coverage,(p,),('taxi',),(1.,),(5.,5.),(5.,5.))
        kw=dict(car_expanded_radii=(150.,),target_point=coords[2],physical_geometry=True)
        exhaustive=search_joint_recoveries(*args,**kw)
        self.assertEqual(len(exhaustive.evaluated)+len(exhaustive.pruned),3)
        self.assertEqual(exhaustive.best.reference_modes,('car',))
        self.assertLessEqual(exhaustive.lower_seconds,exhaustive.upper_seconds)
        self.assertTrue(exhaustive.local_within_tolerance)
        limited=search_joint_recoveries(*args,max_branches=1,**kw)
        self.assertEqual(len(limited.evaluated),1)
        self.assertEqual(set(limited.deferred),{('walking',),('car',)})
        self.assertEqual(set(dict(limited.branch_bounds)),{('taxi',),('walking',),('car',)})
        self.assertEqual(limited.lower_seconds,min(dict(limited.branch_bounds).values()))
        self.assertLessEqual(limited.lower_seconds,exhaustive.upper_seconds)
        self.assertGreater(limited.upper_seconds,exhaustive.upper_seconds)
        self.assertFalse(limited.local_within_tolerance)
        empty=search_joint_recoveries(*args,max_branches=0,**kw)
        self.assertEqual(len(empty.deferred),3)
        self.assertIsNone(empty.best)
        self.assertFalse(empty.local_within_tolerance)
        self.assertEqual(empty.solves,0)

    async def test_joint_search_reuses_identical_lifted_problem(self):
        from tile_test.multimodal_joint_recovery import search_joint_recoveries
        from tile_test.search import TileCoverage,point_tile
        from test_car_profile import raw,profiles,east
        p=(48.,11.);coords=[p,east(p,100),east(p,1000),east(p,1100)]
        graph=profiles(raw(coords,[((1,2),{'highway':'footway'}),((2,3),{'maxspeed':'36'}),((3,4),{'highway':'footway'})]))
        coverage=TileCoverage(frozenset(point_tile(q) for q in coords))
        result=search_joint_recoveries(graph,coverage,(p,coords[1]),('taxi','walking'),(1.,1.),
                     (5.,5.),(5.,5.),car_expanded_radii=(150.,5.),max_branches=2)
        self.assertEqual([b.reference_modes for b in result.evaluated],
                         [('taxi','walking'),('walking','walking')])
        self.assertTrue(all(b.feasible for b in result.evaluated))
        self.assertGreater(result.cache_hits,0)
        self.assertIs(result.evaluated[0].lifted.result,result.evaluated[1].lifted.result)

    async def test_joint_bounds_use_lifted_speed_and_only_legal_free_radius(self):
        from tile_test.multimodal_joint_recovery import reference_lower_bounds
        from test_car_profile import east
        p=(48.,11.);q=east(p,1000)
        bounds=reference_lower_bounds((p,),('taxi',),(1.,),(5.,5.),(30.,5.),
                                      (150.,),target_point=q)
        self.assertGreater(bounds['walking',],bounds['taxi',])
        self.assertGreater(bounds['taxi',],bounds['car',])
        self.assertLess(bounds['walking',],1000./10.)

    async def test_joint_search_prunes_only_against_current_witness(self):
        from tile_test.multimodal_joint_recovery import search_joint_recoveries
        from tile_test.search import TileCoverage,point_tile
        from test_car_profile import raw,profiles,east
        p=(48.,11.);q=east(p,100)
        graph=profiles(raw([p,q],[((1,2),{'maxspeed':'36'})]))
        coverage=TileCoverage(frozenset(point_tile(x) for x in (p,q)))
        args=(graph,coverage,(p,),('taxi',),(1.,),(5.,5.),(5.,5.))
        kw=dict(car_expanded_radii=(150.,),target_point=q)
        fast=search_joint_recoveries(*args,tolerance=100.,**kw)
        self.assertEqual(len(fast.evaluated),1)
        self.assertEqual(len(fast.pruned),2)
        self.assertTrue(fast.local_within_tolerance)
        self.assertEqual(fast.lower_seconds,0.)
        full=search_joint_recoveries(*args,**kw)
        self.assertEqual(len(full.evaluated),3)
        self.assertLessEqual(full.upper_seconds,fast.upper_seconds)
        self.assertTrue(full.local_within_tolerance)

    async def test_recovery_does_not_replace_open_component_or_shift_coordinates(self):
        from tile_test.multimodal_recovery import recover
        from types import SimpleNamespace
        w=profile([(1,2,100,True,True),(3,4,100,True,True)])
        c=profile([(3,4,100,True,True)],car=True)
        profiles={'walking':w,'car':c}
        p=w.graph.nodes[1];q=w.graph.nodes[4]
        coverage=SimpleNamespace(contains=lambda p:False,clearance=lambda p:0.,keys=frozenset())
        r=recover(profiles,coverage,(p,),('taxi',),(1.,),(5.,5.),(30.,30.),target_point=q)
        self.assertFalse(r.feasible)
        self.assertTrue(r.pending)
        self.assertEqual(r.radii,(5.,5.))


class LayeredUncertaintyTests(unittest.TestCase):
    def test_fixed_zero_accuracy_uses_same_frozen_model(self):
        from tile_test.multimodal_uncertainty import estimate
        from tile_test.multimodal_recovery import recover
        from tile_test.search import TileCoverage,point_tile
        from test_car_profile import raw,profiles,east
        p=(48.,11.);coords=[p,east(p,100),east(p,1000),east(p,1100)]
        graph=profiles(raw(coords,[((1,2),{'highway':'footway'}),((2,3),{'maxspeed':'36'}),((3,4),{'highway':'footway'})]))
        coverage=TileCoverage(frozenset(point_tile(q) for q in coords))
        nominal=recover(graph,coverage,(p,),('taxi',),(1.,),(5.,5.),(5.,5.),target_point=coords[3])
        self.assertTrue(nominal.feasible)
        result=estimate(graph,coverage,(p,),('taxi',),(1.,),(0.,0.),coords[3],
                        nominal.result.travel_seconds,(5.,5.),(5.,5.),target_point=coords[3])
        self.assertEqual(result['uncertainty_status'],'estimated')
        self.assertEqual(result['uncertainty_scenarios'],32)
        self.assertEqual(result['time_uncertainty_seconds'],0)
        self.assertEqual(result['meeting_accuracy_m'],0)

    def test_uncovered_scenario_does_not_report_numeric_uncertainty(self):
        from types import SimpleNamespace
        from tile_test.multimodal_uncertainty import estimate
        w=profile([(1,2,1000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        p,q=w.graph.nodes.values()
        coverage=SimpleNamespace(contains=lambda p:False,clearance=lambda p:0.)
        result=estimate(profiles,coverage,(p,q),('taxi','walking'),(1.,1.),(10.,10.),p,100.,
                        (5.,5.),(10.,5.))
        self.assertEqual(result['uncertainty_status'],'incomplete_scenarios')
        self.assertIsNone(result['time_uncertainty_seconds'])
        self.assertEqual(result['uncertainty_scenarios'],0)


    def test_known_slow_traffic_changes_optimistic_witness(self):
        from tile_test.traffic.multimodal import lower_model
        from tile_test.traffic.matching import Observation
        w=profile([(1,2,100,True,True),(2,3,2000,True,True),(3,4,50,True,True)])
        c=profile([(2,3,2000,True,True)],car=True)
        profiles={'walking':w,'car':c}
        s=Source('taxi',1.,(at(w,1),),traffic=True)
        lower=lower_model(c,{(0,True):Observation(3000.,3000.,3000.,'vector')},{})
        result=fixed(profiles,s,4,overlay=lower)
        self.assertAlmostEqual(result.travel_seconds,2150.)
        self.assertFalse(any(isinstance(v,Transfer) for v in result.routes[0].steps))


class LayeredCoordinatorTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_coordinator_taxi_walks_on_network_to_fixed_zone(self):
        import tempfile
        from test_tiles import CoordinatorTests,record
        from test_mode_switches import init_modes
        from test_car_profile import raw,east
        from test_local_snap_recovery import KEY,xy
        p=xy(-500);q=xy(-300);r=xy(300);z=xy(500)
        data=raw([p,q,r,z],[((1,2),{'highway':'footway'}),((2,3),{'maxspeed':'36'}),((3,4),{'highway':'footway'})])
        with tempfile.TemporaryDirectory() as td:
            c,_=CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.driver','zone.target']
            # Isolate the paid walk example: the separate wider-Car
            # regression explicitly enables free GPS recovery.
            c.settings.update(tracker_1=c.trackers[0],tracker_2=c.trackers[1],speed_1=3.6,car_gps_recovery_m=0)
            c.gps_accuracy=[5.,0.]
            c.set_travel_mode(0,'taxi')
            self.assertFalse(c.car_only_graph())
            await c.activate({KEY:record(KEY,data['elements'])})
            result,checked=await c.run_mixed_solver([p,z])
            self.assertIsNotNone(result)
            self.assertEqual(result['multimodal_model'],'walk_access_drive_walk_egress')
            self.assertAlmostEqual(result['travel_seconds'],460.,delta=.1)
            self.assertAlmostEqual(result['car_start_walk_seconds'][0],200.,delta=.1)
            self.assertAlmostEqual(result['car_drive_seconds'][0],60.,delta=.1)
            self.assertAlmostEqual(result['car_target_walk_seconds'][0],200.,delta=.1)
            self.assertEqual(result['individual_seconds'][1],0.)
            self.assertEqual([x['properties']['mode'] for x in result['route_geometry'][0]],['foot','car','foot'])
            self.assertTrue(result['lower_bound_seconds']<=result['travel_seconds'])
            c.set_travel_mode(0,'car')
            self.assertTrue(c.car_only_graph())


    async def test_real_layered_recovery_is_provisional_and_keeps_actual_gps(self):
        import tempfile
        from test_tiles import CoordinatorTests,record
        from test_mode_switches import init_modes
        from test_car_profile import raw
        from test_local_snap_recovery import KEY,xy
        pts=[xy(-300),xy(0),xy(300),xy(-8,25),xy(8,25)]
        data=raw(pts,[((1,2,3),{}),((4,5),{'highway':'footway'})])
        with tempfile.TemporaryDirectory() as td:
            c,_=CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.driver','person.walker']
            c.settings.update(tracker_1=c.trackers[0],tracker_2=c.trackers[1])
            c.gps_accuracy=[80.,5.]
            c.set_travel_mode(0,'taxi')
            await c.activate({KEY:record(KEY,data['elements'])})
            origin=xy(-300,-120)
            result,checked=await c.run_solver([origin,xy(0,25)])
            self.assertIsNotNone(result)
            self.assertFalse(checked)
            self.assertTrue(result['walking_snap_recovered'])
            self.assertTrue(result['snap_recovery_uncertain'])
            self.assertEqual(result['snap_recovery_stage'],5)
            self.assertAlmostEqual(result['snap_m'][0],120.,places=2)
            self.assertEqual(result['route_geometry'][0][0]['geometry']['coordinates'][0],[origin[1],origin[0]])

    async def test_full_coordinator_refresh_publishes_layered_geometry_and_uncertainty(self):
        import tempfile
        from test_zone_sources import ZoneRuntime
        from test_proximity import east
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[east(100),east(300),east(400)])
            c.set_travel_mode(1,'taxi')
            result=await c._async_update_data()
            self.assertTrue(result['route_available'])
            self.assertEqual(result['multimodal_model'],'walk_access_drive_walk_egress')
            self.assertEqual(result['individual_seconds'][0],0.)
            self.assertEqual(len(result['route_geometry']),3)
            self.assertEqual(result['departure_statuses'][0],'stationary')
            self.assertIn(result['uncertainty_status'],('estimated','incomplete_scenarios','graph_too_large'))
            self.assertNotEqual(result['uncertainty_status'],'error')


    async def test_taxi_and_strict_car_share_certifiable_local_segment(self):
        import tempfile
        from test_tiles import CoordinatorTests,record
        from test_mode_switches import init_modes
        from test_car_profile import raw
        from test_local_snap_recovery import KEY,xy
        p,q=xy(-300),xy(300)
        with tempfile.TemporaryDirectory() as td:
            c,_=CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.taxi','person.car']
            c.settings.update(tracker_1=c.trackers[0],tracker_2=c.trackers[1])
            c.gps_accuracy=[5.,5.]
            c.set_travel_mode(0,'taxi');c.set_travel_mode(1,'car')
            await c.activate({KEY:record(KEY,raw([p,q],[((1,2),{'maxspeed':'36'})])['elements'])})
            result,checked=await c.run_solver([p,q])
            self.assertFalse(checked)
            self.assertFalse(result['within_tolerance'])
            self.assertTrue(result['multimodal_finite_within_tolerance'])
            self.assertEqual(result['multimodal_proof_scope'],'joint_recovery_continuous_geometric')
            self.assertLess(result['lower_bound_seconds'],result['travel_seconds'])
            self.assertAlmostEqual(result['travel_seconds'],30.,delta=.1)
            self.assertEqual(result['car_start_snap_correction_seconds'][1],0.)
            # AP13.3a's local continuous floor is tight on this road.
            # AP13.3b must skip additional solves without converting the
            # local certificate into a global geographic proof.
            self.assertTrue(result['multimodal_loaded_continuous_within_tolerance'])
            self.assertEqual(result['multimodal_refinement_reason'],'loaded_within_tolerance')
            self.assertEqual(result['multimodal_refinement_solves'],0)
            self.assertFalse(result['multimodal_refinement_improved'])


    async def test_exploratory_cached_tiles_are_bounded_per_map_refresh(self):
        import tempfile
        import time
        from test_tiles import CoordinatorTests,record
        from test_mode_switches import init_modes
        from test_car_profile import raw
        from test_local_snap_recovery import KEY,xy
        from tile_test.search import cell_sides
        p,q=xy(-10),xy(10)
        data=raw([p,q],[((1,2),{'maxspeed':'36'})])
        with tempfile.TemporaryDirectory() as td:
            c,_=CoordinatorTests().make(td,data,limit=1000)
            init_modes(c,2);c.trackers=['person.taxi','person.car']
            c.settings.update(tracker_1=c.trackers[0],tracker_2=c.trackers[1],
                              max_snap=5,car_gps_recovery_m=0,optimization_tolerance=.1)
            c.gps_accuracy=[5.,5.]
            c.set_travel_mode(0,'taxi');c.set_travel_mode(1,'car')
            c.tile_disk.write(KEY,record(KEY,data['elements'],when=time.time()))
            neighbors={s.neighbor for s in cell_sides(KEY) if s.neighbor is not None}
            for k in neighbors:
                c.tile_disk.write(k,record(k,[],when=time.time()))
            result,checked,_=await c.search_tiles([p,q])
            self.assertIsNotNone(result)
            self.assertFalse(checked);self.assertFalse(result['within_tolerance'])
            self.assertEqual(len(c.coverage().keys),2)
            self.assertEqual(c.tile_progress['joint_frontier_exploratory_tiles_added'],1)
            self.assertTrue(c.tile_progress['joint_frontier_exploration_deferred'])
            self.assertTrue(c.tile_progress['search_pending'])
            self.assertFalse(c.tile_progress['search_exhausted'])
            self.assertEqual(c.calls,[])
            old=set(c.coverage().keys)
            result2,_,_=await c.search_tiles([p,q])
            self.assertIsNotNone(result2)
            self.assertAlmostEqual(result2['travel_seconds'],result['travel_seconds'])
            self.assertEqual(len(set(c.coverage().keys)-old),1)
            self.assertEqual(c.tile_progress['joint_frontier_exploratory_tiles_added'],1)
            self.assertTrue(c.tile_progress['search_pending'])

    async def test_static_joint_uncertainty_is_wired_to_verified_graph(self):
        import tempfile
        from test_tiles import CoordinatorTests,record
        from test_mode_switches import init_modes
        from test_car_profile import raw
        from test_local_snap_recovery import KEY,xy
        p,q=xy(-100),xy(100)
        with tempfile.TemporaryDirectory() as td:
            c,_=CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.taxi','person.car']
            c.settings.update(tracker_1=c.trackers[0],tracker_2=c.trackers[1],
                              max_snap=5,car_gps_recovery_m=0,optimization_tolerance=10.)
            c.gps_accuracy=[0.,0.]
            c.set_travel_mode(0,'taxi');c.set_travel_mode(1,'car')
            await c.activate({KEY:record(KEY,raw([p,q],[((1,2),{'maxspeed':'36'})])['elements'])})
            result,_=await c.run_solver([p,q])
            self.assertIsNotNone(c._layered_uncertainty_context)
            estimate=await c.uncertainty([p,q],result,accuracy=[0.,0.])
            self.assertEqual(estimate['uncertainty_method'],'gps_joint_static_scenarios')
            self.assertEqual(estimate['uncertainty_status'],'estimated')
            self.assertEqual(estimate['time_uncertainty_seconds'],0)
            self.assertEqual(estimate['uncertainty_reference_configurations'],3)
            self.assertEqual(estimate['uncertainty_unique_scenarios'],1)
            self.assertIs(await c.uncertainty([p,q],result,accuracy=[0.,0.]),estimate)
            # Superseded route cannot inherit a cached sensitivity.
            bad=dict(result,travel_seconds=result['travel_seconds']+1.)
            self.assertEqual((await c.uncertainty([p,q],bad,accuracy=[0.,0.]))['uncertainty_status'],
                             'incomplete_scenarios')

    async def test_joint_traffic_uncertainty_uses_pinned_run_without_fetch(self):
        import tempfile
        from test_tiles import CoordinatorTests,record
        from test_mode_switches import init_modes
        from test_car_profile import raw
        from test_local_snap_recovery import KEY,xy
        from test_traffic import FakeClient,Run
        p,q=xy(-100),xy(100)
        with tempfile.TemporaryDirectory() as td:
            c,_=CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.taxi','person.car']
            c.settings.update(tracker_1=c.trackers[0],tracker_2=c.trackers[1],
                              max_snap=5,car_gps_recovery_m=0,optimization_tolerance=10.,
                              traffic_strategy='vector')
            c.gps_accuracy=[0.,0.]
            c.set_travel_mode(0,'taxi');c.set_travel_mode(1,'car')
            c.set_traffic(0,True)
            c.traffic_client=FakeClient({})
            c._traffic_run=Run.start()
            await c.activate({KEY:record(KEY,raw([p,q],[((1,2),{'maxspeed':'36'})])['elements'])})
            result,_=await c.run_solver([p,q])
            self.assertTrue(result['multimodal_route_verified'])
            self.assertIsNotNone(c._layered_uncertainty_context)
            calls=list(c.traffic_client.calls)
            snapshot=dict(c._traffic_run.snapshot)
            estimate=await c.uncertainty([p,q],result,accuracy=[0.,0.])
            self.assertEqual(estimate['uncertainty_method'],'gps_joint_verified_traffic_scenarios')
            self.assertEqual(estimate['uncertainty_status'],'estimated')
            self.assertEqual(estimate['time_uncertainty_seconds'],0)
            self.assertEqual(estimate['uncertainty_unique_scenarios'],1)
            self.assertEqual(c.traffic_client.calls,calls)
            self.assertEqual(c._traffic_run.snapshot,snapshot)
            self.assertIs(await c.uncertainty([p,q],result,accuracy=[0.,0.]),estimate)
            # Even identical cache entries in a new Run do not authorize
            # reuse of a previous refresh's verified sensitivity.
            c._traffic_run=Run.start()
            c._traffic_run.snapshot.update(snapshot)
            stale=await c.uncertainty([p,q],result,accuracy=[0.,0.])
            self.assertEqual(stale['uncertainty_status'],'incomplete_scenarios')
            self.assertIsNone(stale['time_uncertainty_seconds'])

    async def test_layered_routing_is_independent_of_tile_provider_and_index(self):
        import tempfile
        from types import SimpleNamespace
        from test_tiles import CoordinatorTests,record
        from test_mode_switches import init_modes
        from test_car_profile import raw
        from test_local_snap_recovery import KEY,xy
        p,q=xy(-300),xy(300)
        results=[]
        for source in ('overpass','pbf'):
            with tempfile.TemporaryDirectory() as td:
                c,_=CoordinatorTests().make(td,limit=1000)
                init_modes(c,2);c.trackers=['person.taxi','person.car']
                c.settings.update(tracker_1=c.trackers[0],tracker_2=c.trackers[1],
                                  max_snap=5,car_gps_recovery_m=0,optimization_tolerance=10.)
                c.gps_accuracy=[5.,5.]
                c.set_travel_mode(0,'taxi');c.set_travel_mode(1,'car')
                r=record(KEY,raw([p,q],[((1,2),{'maxspeed':'36'})])['elements'])
                if source=='pbf':
                    r=dict(r,source='pbf',pbf_version='fixture')
                    def forbidden(*args,**kw):
                        raise AssertionError('routing must not access a PBF proof index')
                    c.pbf_provider=SimpleNamespace(status='ready',geometry_limit=forbidden,
                        public_network_limit=forbidden,public_main_members=forbidden)
                    c._pbf_version='fixture';c._pbf_ready=True;c._pbf_source_available=True
                await c.activate({KEY:r})
                result,checked=await c.run_solver([p,q])
                self.assertIsNotNone(result)
                self.assertFalse(any(k.startswith('multimodal_pbf_source') for k in result))
                results.append((checked,{k:result.get(k) for k in (
                    'travel_seconds','latitude','longitude','individual_seconds','snap_m',
                    'snap_domain_m','multimodal_reference_modes','lower_bound_seconds',
                    'upper_bound_seconds','optimality_gap_seconds','within_tolerance',
                    'multimodal_loaded_continuous_lower_seconds','multimodal_loaded_continuous_within_tolerance')}))
        self.assertEqual(*results)

    async def test_coordinator_joint_recovery_selects_wider_car_reference(self):
        import tempfile
        from test_tiles import CoordinatorTests,record
        from test_mode_switches import init_modes
        from test_car_profile import raw
        from test_local_snap_recovery import KEY,xy
        p,q,r,z=xy(-500),xy(-300),xy(300),xy(500)
        data=raw([p,q,r,z],[((1,2),{'highway':'footway'}),((2,3),{'maxspeed':'36'}),((3,4),{'highway':'footway'})])
        with tempfile.TemporaryDirectory() as td:
            c,_=CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.driver','zone.target']
            c.settings.update(tracker_1=c.trackers[0],tracker_2=c.trackers[1],speed_1=3.6,
                              max_snap=5,car_gps_recovery_m=500)
            c.gps_accuracy=[5.,0.]
            c.set_travel_mode(0,'taxi')
            await c.activate({KEY:record(KEY,data['elements'])})
            result,checked=await c.run_mixed_solver([p,r])
            self.assertIsNotNone(result)
            self.assertEqual(result['multimodal_reference_modes'],['car','stationary'])
            self.assertAlmostEqual(result['travel_seconds'],60.,delta=.1)
            self.assertAlmostEqual(result['snap_m'][0],200.,delta=.1)
            self.assertEqual(result['car_start_walk_seconds'][0],0.)
            self.assertEqual(result['snap_recovery_stage'],5)
            self.assertTrue(result['snap_recovery_uncertain'])
            self.assertEqual(result['gps_free_snap_m'][0],505.)
            self.assertFalse(checked)
            self.assertLessEqual(result['lower_bound_seconds'],result['travel_seconds'])

    async def test_traffic_independent_witness_retains_pure_walk_reference(self):
        from tile_test.multimodal_runtime import traffic_independent_witness
        from tile_test.multimodal_joint_recovery import iter_joint_recoveries
        from tile_test.search import TileCoverage,point_tile
        from test_car_profile import raw,profiles,east
        p=(48.,11.);q=east(p,300)
        pp=profiles(raw([p,q],[((1,2),{'maxspeed':'36'})]))
        coverage=TileCoverage(frozenset(point_tile(x) for x in (p,q)))
        rows=tuple(iter_joint_recoveries(pp,coverage,(p,),('taxi',),(1.,),
                    (5.,5.),(5.,5.),car_expanded_radii=(5.,),target_point=q,traffic_sources=(0,)))
        walking=next(b for b in rows if b.reference_modes==('walking',))
        self.assertTrue(walking.feasible)
        self.assertLess(walking.lifted.result.travel_seconds,walking.reference.result.travel_seconds)
        self.assertIs(traffic_independent_witness(walking),walking.reference.result)
        car=next(b for b in rows if b.reference_modes==('car',))
        self.assertIsNone(traffic_independent_witness(car))

    async def test_walk_only_traffic_result_retains_evidence_ttl_after_congestion(self):
        from types import SimpleNamespace
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.traffic.multimodal import refine
        from tile_test.traffic.lazy import Run
        from tile_test.traffic.matching import Observation
        from tile_test.tile_grid import xyz
        w=profile([(1,2,100,True,True),(2,3,2000,True,True),(3,4,50,True,True)])
        car=profile([(2,3,2000,True,True)],car=True)
        profiles={'walking':w,'car':car}
        source=Source('taxi',1.,(at(w,1),),traffic=True)
        problem=LocalProblem((source,),(w.graph.nodes[1],),w.graph.nodes[4],
                             ((at(w,4),),),(frozenset(),))
        tile=xyz(w.graph.nodes[2])
        class Matcher:
            zoom=13
            def edge_tiles(self,j):return {tile}
            def observations(self,vector,raster,**kw):
                obs={(0,d):Observation(3000.,3000.,3000.,'vector') for d in (True,False)} if vector else {}
                return obs,{}, {},0
            def cost_overlay(self,obs,pieces):return {k:o.estimate for k,o in obs.items()},{}
        entry=SimpleNamespace(size_bytes=10,expires=300.)
        class Client:
            disabled=False
            cache={}
            def purge(self):pass
            def clock(self):return 0.
            async def fetch(self,kind,tile,settings,**kw):return entry,'downloaded'
        async def execute(fn,*a):return fn(*a)
        run=Run.start()
        result=await refine(Client(),{'traffic_strategy':'vector','optimization_tolerance':0.},
                            run,Matcher(),execute,problem,profiles)
        self.assertAlmostEqual(result.static.travel_seconds,350.)
        self.assertAlmostEqual(result.upper.travel_seconds,2150.)
        self.assertFalse(any(isinstance(v,Transfer) for v in result.upper.routes[0].steps))
        self.assertEqual(result.gap,0.)
        self.assertEqual(result.used_expiries,(300.,))


class SparseSplitTests(unittest.TestCase):
    def test_sparse_views_preserve_original_indexes(self):
        from tile_test.multimodal_split import SplitTopology
        w=profile([(1,2,100,True,True),(2,3,100,True,True)])
        c=profile([(1,2,100,True,True),(2,3,100,True,True)],car=True)
        pp={'walking':w,'car':c}
        t=SplitTopology(pp,{(1,2):(.25,.5)})
        v=t.profiles['car']
        self.assertIs(v.graph.edges[1],c.graph.edges[1])
        self.assertIs(v.arc_by_key[1,True],c.arc_by_key[1,True])
        self.assertEqual(len(v.arcs),len(c.arcs)+4)
        self.assertEqual(len(v.graph.edges),4)
        self.assertEqual(c.adjacency[1][0].v,2)
        self.assertNotEqual(v.adjacency[1][0].v,2)

    def test_nearly_identical_reversed_fractions(self):
        from tile_test.multimodal_split import SplitTopology
        w=profile([(1,2,100,True,True)])
        c=profile([(2,1,100,True,True)],car=True)
        t=SplitTopology({'walking':w,'car':c},{(1,2):(1e-20,.25,math.nextafter(.25,1.))})
        self.assertTrue(all(e.length>0 for p in t.profiles.values() for e in p.graph.edges))


class LayeredAStarTests(unittest.TestCase):
    def test_astar_matches_dijkstra_on_metric_graph(self):
        from tile_test.routing import distance
        rng=random.Random(44)
        for trial in range(50):
            rows=[(i,i+1,distance((48.,11.+i*.001),(48.,11.+(i+1)*.001)),True,True) for i in range(1,8)]
            rows.extend((i,j,distance((48.,11.+i*.001),(48.,11.+j*.001)),True,rng.choice((True,False)))
                        for i,j in [(1,4),(2,6),(4,8)])
            w=profile(rows);c=profile(rows[::2],car=True);pp={'walking':w,'car':c}
            sources=tuple(Source('taxi' if i%2==0 else 'walking',rng.uniform(1.,2.),(at(w,n),)) for i,n in enumerate((1,8,3,6)[:2+trial%3]))
            for fixed_target in (False,True):
                kw=dict(target_point=w.graph.nodes[7],target_attachments=tuple((at(w,7),) for _ in sources)) if fixed_target else {}
                a=solve_local(pp,sources,**kw);b=solve_local(pp,sources,geometric=True,**kw)
                self.assertAlmostEqual(a.travel_seconds,b.travel_seconds,places=6)

    def test_egress_minimax_matches_full_search_with_long_foot_only_suffix(self):
        from test_car_profile import raw,profiles
        from test_local_snap_recovery import xy
        from tile_test.multimodal_adapters import prepare_local_problem
        # Two short drive corridors, then foot-only connections and a
        # long pedestrian branch. A valid meeting needs car egress.
        points=(xy(-600),xy(-200),xy(0),xy(200),xy(600),
                xy(-200,200),xy(-200,400),xy(-200,600))
        pp=profiles(raw(points,[((1,2),{'maxspeed':'36'}),
                                ((2,3,4),{'highway':'footway'}),
                                ((4,5),{'maxspeed':'36'}),
                                ((2,6,7,8),{'highway':'footway'})]))
        p=prepare_local_problem(pp,(points[0],points[4]),('taxi','taxi'),
                                (1.2,1.5),(1.,1.))
        opens=tuple((n,q) for n,q in pp['walking'].graph.nodes.items())
        kw=dict(open_nodes=opens,early_interior=False)
        baseline=solve_local(pp,p.sources,geometric=False,**kw)
        result=solve_local(pp,p.sources,geometric=True,**kw)
        self.assertTrue(baseline.routes)
        self.assertAlmostEqual(result.travel_seconds,baseline.travel_seconds,places=6)
        self.assertLessEqual(result.settled,baseline.settled)
        # Compare prefix floors to unrestricted earliest layer arrivals
        # at every reachable boundary; the no-geometry cutoff supplies
        # a conservative comparator rather than treating F as time.
        for (_,_,new),(_,_,old) in zip(result.boundary,baseline.boundary):
            for a,b in zip(new,old):
                self.assertLessEqual(a,b+1e-6)

    def test_astar_boundary_is_prefix_not_priority(self):
        from tile_test.routing import distance
        length=distance((48.,11.001),(48.,11.002))
        w=profile([(1,2,length,True,True),(2,3,length,True,True)])
        c=profile([(1,2,length,True,True)],car=True)
        r=fixed({'walking':w,'car':c},Source('taxi',1.,(at(w,1),)),3,geometric=True,
                open_nodes=((2,w.graph.nodes[2]),))
        self.assertLessEqual(r.boundary[0][2][0],length/10+1e-7)


class LayeredFrontierTests(unittest.TestCase):
    def test_open_index_does_not_scan_unrelated_edges(self):
        from tile_test.multimodal_adapters import LocalProblem,geographic_proof
        from tile_test.search import TileCoverage,point_tile,Candidate
        w=profile([(1,2,100,True,True),(2,3,100,True,True)])
        pp={'walking':w};a=w.graph.nodes[1];b=w.graph.nodes[3]
        p=LocalProblem((Source('walking',1.,(at(w,1),)),),(a,),b,((at(w,3),),),(frozenset(),))
        r=p.solve(pp)
        cov=TileCoverage(frozenset((point_tile(a),point_tile(b))))
        candidate=Candidate(None,10000.,(500.,500.),(10000.,10000.))
        result=geographic_proof(pp,p,r,cov,(candidate,),(1.,),(5.,5.),clean=True,open_nodes=())
        self.assertAlmostEqual(result.lower_seconds,r.travel_seconds)


class TaxiDirectStartTests(unittest.TestCase):
    def test_taxi_admits_strict_car_gps_projection(self):
        from test_car_profile import raw,profiles,east
        from tile_test.multimodal_adapters import prepare_local_problem,route_features
        from tile_test.routing import distance
        a=(48.,11.);b=east(a,1000);p=(a[0]+.0001,a[1])
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        taxi=prepare_local_problem(pp,(p,),('taxi',),(1.,),(100.,),target_point=b,target_radius=5.)
        car=prepare_local_problem(pp,(p,),('car',),(1.,),(100.,),target_point=b,target_radius=5.)
        r=taxi.solve(pp)
        self.assertLessEqual(r.travel_seconds,car.solve(pp).travel_seconds+1e-6)
        self.assertEqual(r.routes[0].start.layer,Layer.DRIVE)
        self.assertEqual(r.routes[0].start.seconds,0.)
        geo=route_features(pp,taxi.sources[0],r.routes[0],p,b)
        self.assertFalse(geo[0]['properties']['charged'])

    def test_target_only_expansion_not_pending_due_to_open_start(self):
        from test_car_profile import raw,profiles,east
        from tile_test.multimodal_recovery import recover
        from tile_test.search import TileCoverage,point_tile
        a=(48.,11.);b=east(a,300);p=(b[0]+.0002,b[1])
        pp=profiles(raw([a,b],[((1,2),{})]))
        cov=TileCoverage(frozenset(point_tile(x) for x in (a,b,p)))
        r=recover(pp,cov,(a,),('taxi',),(1.,),(5.,5.),(5.,40.),target_point=p)
        self.assertTrue(r.feasible);self.assertEqual(r.stage,5);self.assertFalse(r.pending)

    def test_strict_car_target_uses_mapped_foot_egress(self):
        from test_car_profile import raw,profiles,east
        from test_car_snap_recovery_0332 import north
        from tile_test.multimodal_adapters import prepare_local_problem,route_features
        a=(48.,11.);b=east(a,300);c=north(b,100);d=east(c,100)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36'}),((2,3,4),{'highway':'footway'})]))
        p=prepare_local_problem(pp,(a,),('car',),(1.,),(100.,),target_point=d,target_radius=200.)
        r=p.solve(pp)
        self.assertIsNotNone(p.target_approaches[0]);self.assertAlmostEqual(r.travel_seconds,230.,delta=.1)
        geo=route_features(pp,p.sources[0],r.routes[0],a,d,zone_approach=p.target_approaches[0])
        self.assertTrue(any(f['properties']['mode']=='foot' for f in geo))


class TaxiTrafficSchedulerTests(unittest.IsolatedAsyncioTestCase):
    async def test_hybrid_loads_entire_primary_vector_corridor_before_resolve(self):
        from types import SimpleNamespace
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.traffic.multimodal import refine
        from tile_test.traffic.lazy import Run
        from tile_test.traffic.matching import Observation
        from tile_test.tile_grid import xyz
        w=profile([(i,i+1,1000,True,True) for i in range(1,12)])
        c=profile([(i,i+1,1000,True,True) for i in range(1,12)],car=True)
        z,x,y=xyz(w.graph.nodes[1]);tiles=tuple((z,x+i%4,y+i//4) for i in range(11))
        c.graph.__dict__['bbox']=(46.,9.,50.,13.)
        pp={'walking':w,'car':c};source=Source('taxi',1.,(at(w,1),),traffic=True)
        p=LocalProblem((source,),(w.graph.nodes[1],),w.graph.nodes[12],((at(w,12),),),(frozenset(),))
        observations=[];calls=[]
        class Matcher:
            zoom=z
            def edge_tiles(self,j):return {tiles[j]}
            def observations(self,vector,raster,**kw):
                observations.append((len(vector),len(raster)))
                return ({(j,d):Observation(100.,100.,100.,'vector') for j,t in enumerate(tiles) if t in vector for d in (True,False)}, {},{},0)
            def cost_overlay(self,obs,pieces):return {},{}
        class Client:
            disabled=False;cache={}
            def purge(self):pass
            def clock(self):return 0.
            async def fetch(self,kind,tile,settings,**kw):
                calls.append((kind,tile));return SimpleNamespace(size_bytes=1,expires=300.),'downloaded'
        async def execute(fn,*a):return fn(*a)
        run=Run.start();nodes=((1,w.graph.nodes[1]),)
        initial=p.solve(pp,open_nodes=nodes)
        result=await refine(Client(),{'traffic_strategy':'hybrid','optimization_tolerance':0.},run,Matcher(),execute,p,pp,static_base=initial,open_nodes=nodes)
        self.assertEqual(len(calls),11);self.assertTrue(all(k=='vector' for k,t in calls))
        self.assertEqual(run.iterations,1);self.assertEqual(observations,[(0,0),(11,0)])
        self.assertIs(result.static,initial);self.assertTrue(result.static.boundary)
        self.assertEqual(result.gap,0.)

    async def test_real_gate_rejection_does_not_fetch(self):
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.traffic.multimodal import refine
        from tile_test.traffic.lazy import Run
        from tile_test.tile_grid import xyz
        w=profile([(1,2,1000,True,True)]);c=profile([(1,2,1000,True,True)],car=True)
        pp={'walking':w,'car':c};p=LocalProblem((Source('taxi',1.,(at(w,1),),traffic=True),),(w.graph.nodes[1],),w.graph.nodes[2],((at(w,2),),),(frozenset(),))
        class Matcher:
            zoom=13
            def edge_tiles(self,j):return {xyz(w.graph.nodes[1])}
            def observations(self,*a,**kw):return {},{},{},0
            def cost_overlay(self,*a):return {},{}
        class Client:
            disabled=False;cache={}
            def purge(self):pass
            def clock(self):return 0.
            async def fetch(self,*a,**kw):raise AssertionError('map gate must prevent network')
        async def execute(fn,*a):return fn(*a)
        async def gate(candidate):return False
        r=await refine(Client(),{'traffic_strategy':'vector'},Run.start(),Matcher(),execute,p,pp,before_fetch=gate)
        self.assertEqual(r.reason,'osm_first')


class LayeredSensitivityBudgetTests(unittest.TestCase):
    def test_exact_anchor_reuses_independent_normal_stage(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from tile_test import multimodal_uncertainty as m
        w=profile([(1,2,100,True,True)])
        c=profile([(1,2,100,True,True)],car=True)
        pp={'walking':w,'car':c}
        pts=((48.,11.),(48.,11.001),(48.,11.002))
        target=(48.,11.003)
        cov=SimpleNamespace(contains=lambda p:True,clearance=lambda p:10000.)
        def recover(*args,**kwargs):
            self.assertEqual(len(args[2]),1)
            t=10.+abs(args[2][0][1]-11.)*1000
            part=SimpleNamespace(sources=(Source('taxi',1.,(at(w,1),)),),target_attachments=((at(w,2),),))
            return SimpleNamespace(feasible=True,stage=1,pending=False,problem=part,result=SimpleNamespace(travel_seconds=t))
        with patch.object(m,'recover',side_effect=recover) as mock:
            r=m.estimate(pp,cov,pts,('taxi',)*3,(1.,)*3,(5.,5.,5.,0.),target,12.,
                         (100.,)*4,(500.,)*4,target_point=target,clock=lambda:0.)
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['uncertainty_scenarios'],88)
        self.assertEqual(mock.call_count,27)

    def test_deadline_never_publishes_partial_sensitivity(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from tile_test import multimodal_uncertainty as m
        w=profile([(1,2,100,True,True)])
        pp={'walking':w,'car':w}
        cov=SimpleNamespace(contains=lambda p:True,clearance=lambda p:10000.)
        a,b=w.graph.nodes[1],w.graph.nodes[2]
        now=[0.]
        def recover(*args,**kwargs):
            now[0]=1.
            kwargs['cancel']()
        with patch.object(m,'recover',side_effect=recover):
            r=m.estimate(pp,cov,(a,),('taxi',),(1.,),(5.,0.),b,10.,
                         (100.,100.),(500.,500.),target_point=b,clock=lambda:now[0])
        self.assertEqual(r['uncertainty_status'],'time_limit')
        self.assertIsNone(r['time_uncertainty_seconds'])
        self.assertIsNone(r['sampled_latest_seconds'])
        self.assertEqual(r['uncertainty_scenarios'],0)


    def test_joint_transfer_cuts_force_joint_sensitivity(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from tile_test import multimodal_uncertainty as m
        w=profile([(1,2,100,True,True)])
        c=profile([(1,2,100,True,True)],car=True)
        pp={'walking':w,'car':c}
        a,b=w.graph.nodes[1],w.graph.nodes[2]
        cov=SimpleNamespace(contains=lambda p:True,clearance=lambda p:10000.)
        calls=[]
        def recover(*args,**kwargs):
            n=len(args[2]);calls.append(n)
            sources=tuple(Source('taxi',1.,(Attachment(0,.25 if p==a else .75),)) for p in args[2])
            part=SimpleNamespace(sources=sources,target_attachments=((at(w,2),),)*n)
            return SimpleNamespace(feasible=True,stage=1,pending=False,problem=part,
                                   radii=(100.,)*(n+1),result=SimpleNamespace(travel_seconds=10. if n==1 else 8.,point=b))
        with patch.object(m,'recover',side_effect=recover):
            r=m.estimate(pp,cov,(a,b),('taxi','taxi'),(1.,1.),(0.,0.,0.),b,8.,
                         (100.,)*3,(500.,)*3,target_point=b,clock=lambda:0.)
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(calls,[1,1,2])


class TaxiCarStopDominanceTests(unittest.TestCase):
    def test_car_only_legal_stop_is_a_taxi_meeting(self):
        from tile_test.multimodal_split import SplitTopology
        from tile_test.multimodal_adapters import route_features
        # Both endpoints have a footpath, but the road's interior is not
        # a pedestrian segment. A legal vehicle stop remains a meeting.
        w=profile([(1,3,2000,True,True),(2,3,2000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        pp={'walking':w,'car':c}
        car=tuple(Source('car',1.,(at(c,n),)) for n in (1,2))
        taxi=tuple(Source('taxi',1.,(at(w,n),),car_starts=(Attachment(0,float(n-1),0.,Layer.DRIVE),)) for n in (1,2))
        baseline=solve_local(pp,car)
        r=SplitTopology(pp,{}).solve(taxi)
        self.assertAlmostEqual(r.travel_seconds,50.)
        self.assertAlmostEqual(r.travel_seconds,baseline.travel_seconds)
        for i,route in enumerate(r.routes):
            self.assertEqual(route.car_stop,(0,.5))
            self.assertEqual(route_features(pp,taxi[i],route,w.graph.nodes[i+1],r.point)[-1]['properties']['mode'],'car')

    def test_taxi_car_only_stop_requires_all_sources_to_reach_it(self):
        from tile_test.multimodal_split import SplitTopology
        w=profile([(1,3,2000,True,True),(2,3,2000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        pp={'walking':w,'car':c}
        r=SplitTopology(pp,{}).solve((Source('taxi',1.,(at(w,1),)),Source('walking',1.,(at(w,2),))))
        self.assertEqual(r.point,w.graph.nodes[2])
        self.assertAlmostEqual(r.travel_seconds,100.)


    def test_zero_drive_terminal_stop_still_requires_evidence(self):
        from tile_test.multimodal import LocalResult,Route
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.traffic.multimodal import path_evidence
        from tile_test.multimodal_runtime import _uses_traffic
        c=profile([(1,2,100,True,True)],car=True)
        a=c.graph.nodes[1]
        source=Source('taxi',1.,(),traffic=True,car_starts=(Attachment(0,0.,0.,Layer.DRIVE),))
        r=LocalResult(a,(Route(0.,source.car_starts[0],(),car_stop=(0,0.)),),0,(0.,))
        p=LocalProblem((source,),(a,),None,None,(frozenset(),))
        self.assertTrue(_uses_traffic(p,r))
        self.assertEqual(path_evidence(r,(source,),c)[0][0],{(0,True),(0,False)})


class ContinuousRadiusPartitionTests(unittest.TestCase):
    def test_radius_cuts_on_spherical_arc(self):
        from tile_test.multimodal_partition import radius_intervals
        from tile_test.routing import distance,interpolate
        p=profile([(1,2,100.,True,True)]).graph
        a,b=p.nodes[1],p.nodes[2]
        center=interpolate(a,b,.5)
        radius=distance(a,b)*.2
        rows=radius_intervals(p,0,center,radius)
        self.assertEqual(len(rows),1)
        lo,hi=rows[0]
        self.assertAlmostEqual(lo,.3,places=7)
        self.assertAlmostEqual(hi,.7,places=7)
        for f in (lo,hi):
            self.assertLessEqual(distance(center,interpolate(a,b,f)),radius)
        self.assertEqual(radius_intervals(p,0,center,1000.),((0.,1.),))
        self.assertEqual(radius_intervals(p,0,(49.,11.),1.),())
        # Endpoint and tiny intervals must not be discarded.
        lo,hi=radius_intervals(p,0,a,.001)[0]
        self.assertEqual(lo,0.)
        self.assertGreater(hi,0.)
        self.assertLessEqual(distance(a,interpolate(a,b,hi)),.001)

    def test_reversed_arc_and_partition_preserve_short_cuts(self):
        from tile_test.multimodal_partition import radius_intervals,partition_fractions
        from tile_test.routing import interpolate,distance
        p=profile([(1,2,100.,True,True),(2,1,100.,True,True)]).graph
        a,b=p.nodes[1],p.nodes[2];center=interpolate(a,b,.3)
        radius=distance(a,b)*.1
        lo,hi=radius_intervals(p,0,center,radius)[0]
        l,r=radius_intervals(p,1,center,radius)[0]
        self.assertAlmostEqual(lo,1.-r,places=7)
        self.assertAlmostEqual(hi,1.-l,places=7)
        self.assertEqual(partition_fractions((.5,.500000000001),(.5,.75)),
                         (0.,.5,.500000000001,.75,1.))
        with self.assertRaises(ValueError):partition_fractions((float('nan'),))

    def test_zone_radius_boundary_is_a_real_egress_candidate(self):
        from test_car_profile import raw,profiles,east
        from tile_test.multimodal_adapters import prepare_local_problem,route_features
        from tile_test.routing import distance,interpolate
        a=(48.,11.);b=east(a,300.)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        # Walking is deliberately faster than the car, so a strict car
        # prefers the first legal parking position on the radius boundary.
        problem=prepare_local_problem(pp,(a,),('car',),(20.,),(5.,),
                                      target_point=b,target_radius=100.)
        result=problem.solve(pp)
        self.assertTrue(result.routes)
        route=result.routes[0]
        edge=pp['car'].graph.edges[route.target.edge]
        pos=interpolate(pp['car'].graph.nodes[edge.u],pp['car'].graph.nodes[edge.v],route.target.fraction)
        self.assertAlmostEqual(distance(pos,b),100.,places=4)
        self.assertAlmostEqual(route.target.seconds,5.,places=4)
        self.assertLess(result.travel_seconds,30.)
        self.assertTrue(route_features(pp,problem.sources[0],route,a,b,
                        zone_approach=problem.target_approaches[0]))


class TaxiFixedCarDominanceTests(unittest.TestCase):
    def test_explicit_car_target_on_unshared_road(self):
        from tile_test.multimodal_split import SplitTopology
        w=profile([(1,3,2000,True,True),(2,3,2000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        pp={'walking':w,'car':c}
        taxi=Source('taxi',1.,(at(w,1),),car_starts=(Attachment(0,.1,0.,Layer.DRIVE),),
                    car_targets=(Attachment(0,.7,20.,Layer.DRIVE),))
        car=Source('car',1.,(Attachment(0,.1),))
        target=(48.,11.0017)
        r=SplitTopology(pp,{}).solve((taxi,),target_point=target,target_attachments=((at(w,2),),))
        baseline=solve_local(pp,(car,),target_point=target,target_attachments=((Attachment(0,.7,20.),),))
        self.assertAlmostEqual(r.travel_seconds,80.)
        self.assertAlmostEqual(r.travel_seconds,baseline.travel_seconds)
        self.assertEqual(r.routes[0].target.layer,Layer.DRIVE)
        self.assertEqual(r.routes[0].car_stop,(0,.7))

    def test_zone_adapter_includes_mapped_car_egress_for_taxi(self):
        from test_car_profile import raw,profiles,east
        from test_car_snap_recovery_0332 import north
        from tile_test.multimodal_adapters import prepare_local_problem,route_features
        a=(48.,11.);b=east(a,300);c=north(b,100);d=east(c,100)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36'}),((2,3,4),{'highway':'footway'})]))
        taxi=prepare_local_problem(pp,(a,),('taxi',),(1.,),(100.,),target_point=d,target_radius=200.)
        car=prepare_local_problem(pp,(a,),('car',),(1.,),(100.,),target_point=d,target_radius=200.)
        self.assertTrue(taxi.sources[0].car_targets)
        r=taxi.solve(pp)
        self.assertLessEqual(r.travel_seconds,car.solve(pp).travel_seconds+1e-7)
        self.assertTrue(route_features(pp,taxi.sources[0],r.routes[0],a,d,zone_approach=taxi.target_approaches[0]))


class LayeredReversePotentialTests(unittest.TestCase):
    def test_reverse_relaxation_admissible_and_consistent(self):
        from tile_test.multimodal_potential import fixed_potential
        w=profile([(1,2,100,True,True),(2,3,2000,True,True),(3,4,50,True,True)])
        c=profile([(2,3,2000,True,False)],car=True)
        pp={'walking':w,'car':c}
        source=Source('taxi',1.,(at(w,1),))
        h=fixed_potential(pp,source,(at(w,4),))
        self.assertAlmostEqual(h(1,w.graph.nodes[1]),350.,places=5)
        self.assertIs(h,fixed_potential(pp,source,(at(w,4),)))
        for limit in (1,2,3,20000):
            h=fixed_potential(pp,source,(at(w,4),),max_nodes=limit)
            for name,p in pp.items():
                for a in p.arcs:
                    cost=a.base_time_s if name=='car' else a.length
                    self.assertLessEqual(h(a.u,p.graph.nodes[a.u]),cost+h(a.v,p.graph.nodes[a.v])+1e-8)
            self.assertLessEqual(h(1,w.graph.nodes[1]),350.)

    def test_large_metric_fixed_search_matches_reference(self):
        from tile_test.routing import distance
        # A long corridor with directed car edges and expensive foot alternatives.
        rows=[(i,i+1,distance((48.,11.+i*.001),(48.,11.+(i+1)*.001)),True,True) for i in range(1,601)]
        w=profile(rows);c=profile(rows,car=True)
        pp={'walking':w,'car':c}
        source=Source('taxi',1.4,(at(w,1),))
        args=dict(target_point=w.graph.nodes[50],target_attachments=((at(w,50),),),geometric=True,
                  open_nodes=((25,w.graph.nodes[25]),(70,w.graph.nodes[70])))
        a=solve_local(pp,(source,),reverse_potential=False,**args)
        b=solve_local(pp,(source,),**args)
        self.assertAlmostEqual(a.travel_seconds,b.travel_seconds,places=7)
        self.assertLessEqual(b.settled,a.settled)
        self.assertLessEqual(b.boundary[0][2][0],a.travel_seconds)

    def test_faster_observation_disables_static_potential(self):
        from tile_test.multimodal_potential import monotone_overlay
        c=profile([(1,2,100,True,True)],car=True)
        self.assertFalse(monotone_overlay(CostOverlay(c,{(0,True):5.})))
        self.assertTrue(monotone_overlay(CostOverlay(c,{(0,True):15.})))


class EarlyInteriorMinimaxTests(unittest.TestCase):
    def test_four_direct_interior_starts_bound_search_before_common_vertex(self):
        w=profile([(1,2,10000,True,False)]+[(i,i+1,1000,True,True) for i in range(2,100)])
        pp={'walking':w}
        sources=tuple(Source('walking',1.,(Attachment(0,f),)) for f in (.1,.11,.12,.13))
        a=solve_local(pp,sources,early_interior=False)
        b=solve_local(pp,sources)
        self.assertAlmostEqual(a.travel_seconds,300.)
        self.assertAlmostEqual(a.travel_seconds,b.travel_seconds,places=7)
        self.assertEqual(a.point,b.point)
        self.assertLess(b.settled,a.settled)

    def test_early_incumbent_matches_full_envelopes_on_directed_graphs(self):
        rng=random.Random(222)
        for trial in range(60):
            rows=[(i,i+1,rng.randint(10,100),True,rng.choice((True,False))) for i in range(1,8)]
            w=profile(rows);c=profile(rows[::2],car=True);pp={'walking':w,'car':c}
            sources=tuple(Source('taxi' if i%2 else 'walking',1.3,(Attachment(rng.randrange(7),rng.random()),)) for i in range(3+trial%2))
            a=solve_local(pp,sources,early_interior=False,continuous_alight=True)
            b=solve_local(pp,sources,continuous_alight=True)
            self.assertEqual(bool(a.routes),bool(b.routes))
            if a.routes:self.assertAlmostEqual(a.travel_seconds,b.travel_seconds,places=7)


class TrafficZoneTargetDomainTests(unittest.TestCase):
    def test_partial_closure_cut_adds_mapped_target_to_both_models(self):
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.traffic.multimodal import evaluate
        from tile_test.traffic.matching import Observation
        w=profile([(1,2,1000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        pp={'walking':w,'car':c}
        class Approach:
            road_edges={0}
            def choices(self,extra_fractions=None,**kwargs):
                return [(0,f,1000*(1.-f)) for f in sorted({1.,*(extra_fractions(0) if extra_fractions else ())})]
        source=Source('taxi',1.,(at(w,1),),traffic=True,
                      car_starts=(Attachment(0,0.,0.,Layer.DRIVE),),
                      car_targets=(Attachment(0,1.,0.,Layer.DRIVE),))
        p=LocalProblem((source,),(w.graph.nodes[1],),w.graph.nodes[2],((at(w,2),),),(frozenset(),),False,(Approach(),))
        obs={(0,True):Observation(math.inf,math.inf,math.inf,'vector',closed=((.6,1.),)),
             (0,False):Observation(100.,100.,100.,'vector')}
        pieces={(0,True):((0.,.6,100.),(.6,1.,math.inf))}
        class Matcher:
            def observations(self,*args,**kwargs):return obs,pieces,{},0
            def cost_overlay(self,*args):return {(0,True):math.inf},pieces
        state={}
        static,lower,nominal,upper,overlay,upper_overlay,allowed,stops=evaluate(
            p,pp,Matcher(),{}, {},state=state,tolerance=0.)
        from tile_test.traffic.scenario import freeze_scenario_traffic
        from tile_test.traffic.multimodal import TrafficResult
        from tile_test.traffic.lazy import Run
        from tile_test.multimodal_global import BranchTraffic
        traffic=TrafficResult(static,lower,nominal,upper,overlay,upper_overlay,allowed,stops,'test',(),
                              observations=obs,pieces=pieces)
        frozen=freeze_scenario_traffic(c,(BranchTraffic(None,traffic,(),(),1),),Run.start())
        self.assertIsNotNone(frozen)
        scenario=frozen.solve(pp,p)
        self.assertAlmostEqual(scenario.travel_seconds,upper.travel_seconds,places=7)
        self.assertEqual(scenario.routes,upper.routes)
        extended=state['problem']
        self.assertIn(Attachment(0,.6,400.,Layer.DRIVE,True),extended.sources[0].car_targets)
        self.assertEqual(len(p.sources[0].car_targets),1)
        self.assertLessEqual(lower.travel_seconds,upper.travel_seconds+1e-8)
        self.assertLess(upper.travel_seconds,1000.)


class TaxiExactTargetTests(unittest.TestCase):
    def test_selected_car_only_interior_can_be_rechecked(self):
        from tile_test.multimodal_uncertainty import exact_targets,at_exact_point
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.routing import interpolate,distance
        w=profile([(1,3,2000,True,True),(2,3,2000,True,True)])
        # Distinct geometry, not coincident parallel OSM ways.
        w.graph.nodes[3]=(48.01,11.003)
        c=profile([(1,2,1000,True,True)],car=True)
        pp={'walking':w,'car':c}
        point=interpolate(c.graph.nodes[1],c.graph.nodes[2],.5)
        targets=exact_targets(pp,('taxi','car'),point)
        self.assertTrue(all(targets))
        self.assertEqual(targets[0][0].layer,Layer.DRIVE)
        self.assertFalse(any(exact_targets(pp,('taxi','walking'),point)))
        source=Source('taxi',1.,(at(w,1),),car_starts=(Attachment(0,0.,0.,Layer.DRIVE),))
        p=LocalProblem((source,Source('car',1.,(at(c,2),))),(w.graph.nodes[1],c.graph.nodes[2]),None,None,(frozenset(),frozenset()))
        r=at_exact_point(p,point,targets).solve(pp)
        self.assertAlmostEqual(r.travel_seconds,50.,places=5)
        self.assertLess(distance(r.point,point),.001)


class RideAdapterTests(unittest.TestCase):
    def test_frozen_road_adapter_respects_partial_closures_and_lower_contract(self):
        from tile_test.ride_adapter import RoadRideAdapter
        c=profile([(1,2,1000,True,True)],car=True)
        a=c.arc_by_key[0,True]
        overlay=CostOverlay(c,{(0,True):math.inf},
                            {(0,True):((0.,.3,100.),(.3,.7,math.inf),(.7,1.,200.))})
        ride=RoadRideAdapter(c,overlay,{(0,True)},{0:((0.,.3),(.7,1.))})
        self.assertTrue(ride.time_independent)
        self.assertEqual(ride.lower_duration(a),100.)
        self.assertEqual(ride.duration(a,12345.),math.inf)
        self.assertAlmostEqual(ride.partial(a,.7,1.),60.)
        self.assertEqual(ride.partial(a,.2,.8),math.inf)
        self.assertFalse(ride.stop(0,.5))
        self.assertTrue(ride.stop(0,.8))
        self.assertEqual(ride.partial(a,.2,.2),0.)


class MappedImmediateEgressTests(unittest.TestCase):
    def test_closed_car_projection_permits_only_mapped_immediate_egress(self):
        w=profile([(1,2,1000,True,True)])
        c=profile([(1,2,1000,True,True)],car=True)
        pp={'walking':w,'car':c}
        overlay=CostOverlay(c,{(0,True):math.inf,(0,False):math.inf})
        target=(48.,11.0015)
        for mode in ('car','taxi'):
            if mode=='car':
                source=Source('car',1.,(Attachment(0,.5),),traffic=True)
                def solve(egress):
                    return solve_local(pp,(source,),target_point=target,target_attachments=((Attachment(0,.5,20.,None,egress),),),overlay=overlay)
            else:
                def solve(egress):
                    source=Source('taxi',1.,(),traffic=True,car_starts=(Attachment(0,.5,0.,Layer.DRIVE),),
                                  car_targets=(Attachment(0,.5,20.,Layer.DRIVE,egress),))
                    return solve_local(pp,(source,),target_point=target,target_attachments=((),),overlay=overlay)
            result=solve(True)
            self.assertAlmostEqual(result.travel_seconds,20.)
            self.assertFalse(any(isinstance(v,Segment) and v.layer==Layer.DRIVE for v in result.routes[0].steps))
            self.assertFalse(solve(False).routes)

    def test_closed_taxi_start_cannot_seed_a_free_drive_on_adjacent_road(self):
        w=profile([(1,2,1000,True,True),(2,3,1000,True,True)])
        c=profile([(1,2,1000,True,True),(2,3,1000,True,True)],car=True)
        pp={'walking':w,'car':c}
        source=Source('taxi',1.,(),traffic=True,car_starts=(Attachment(0,1.,0.,Layer.DRIVE),),
                      car_targets=(Attachment(1,1.,0.,Layer.DRIVE),))
        r=solve_local(pp,(source,),target_point=w.graph.nodes[3],target_attachments=((at(w,3),),),
                      overlay=CostOverlay(c,{(0,True):math.inf,(0,False):math.inf}))
        self.assertAlmostEqual(r.travel_seconds,1000.)


class ExactLayeredReverseTests(unittest.TestCase):
    def test_reverse_batch_matches_forward_with_turns_closure_and_splits(self):
        from tile_test.multimodal_reverse import solve_fixed_batch
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.routing import interpolate
        w=profile([(1,2,100,True,True),(2,3,200,True,True),(2,4,50,True,True),(4,3,60,True,True)])
        c=profile([(1,2,100,True,True),(2,3,200,True,False),(2,4,50,True,True),(4,3,60,True,True)],car=True)
        c.rules={2:[(100,101,'no_straight_on')]}
        pp={'walking':w,'car':c}
        overlay=CostOverlay(c,{(1,True):math.inf},
                            {(1,True):((0.,.4,20.),(.4,.6,math.inf),(.6,1.,20.))})
        stops={0:((0.,1.),),1:((0.,.4),(.6,1.)),2:((0.,1.),),3:((0.,1.),)}
        point=interpolate(w.graph.nodes[2],w.graph.nodes[3],.6)
        for mode in ('walking','car','taxi'):
            name='car' if mode=='car' else 'walking';profile_=pp[name]
            targets=(Attachment(1,.6,3.),)
            problems=[]
            for n in (1,2,3,4):
                source=Source(mode,1.2,(at(profile_,n),),traffic=mode!='walking',
                    car_starts=(Attachment(at(c,n).edge,at(c,n).fraction,0.,Layer.DRIVE),) if mode=='taxi' else (),
                    car_targets=(Attachment(1,.6,3.,Layer.DRIVE,True),) if mode=='taxi' else ())
                problems.append(LocalProblem((source,),(profile_.graph.nodes[n],),point,(targets,),(frozenset(),)))
            expected=tuple(p.solve(pp,overlay=overlay,stop_ranges=stops).travel_seconds for p in problems)
            actual,work=solve_fixed_batch(pp,problems,overlay=overlay,stop_ranges=stops)
            self.assertIsNotNone(actual)
            for a,b in zip(actual,expected):
                if math.isinf(b):self.assertEqual(a,b)
                else:self.assertAlmostEqual(a,b,places=7)

    def test_reverse_batch_refuses_different_interior_transfer_domains(self):
        from tile_test.multimodal_reverse import solve_fixed_batch
        from tile_test.multimodal_adapters import LocalProblem
        w=profile([(1,2,100,True,True)]);c=profile([(1,2,100,True,True)],car=True)
        pp={'walking':w,'car':c}
        problems=tuple(LocalProblem((Source('taxi',1.,(Attachment(0,f),)),),(w.graph.nodes[1],),
                       w.graph.nodes[2],((at(w,2),),),(frozenset(),)) for f in (.2,.4))
        with self.assertRaises(ValueError):solve_fixed_batch(pp,problems)

    def test_reverse_work_budget_is_not_a_certificate(self):
        from tile_test.multimodal_reverse import solve_fixed_batch
        from tile_test.multimodal_adapters import LocalProblem
        w=profile([(1,2,100,True,True),(2,3,100,True,True)])
        c=profile([(1,2,100,True,True),(2,3,100,True,True)],car=True)
        pp={'walking':w,'car':c}
        p=LocalProblem((Source('taxi',1.,(at(w,1),)),),(w.graph.nodes[1],),w.graph.nodes[3],
                       ((at(w,3),),),(frozenset(),))
        result,work=solve_fixed_batch(pp,(p,),work_limit=0)
        self.assertIsNone(result)
        self.assertGreater(work,0)


class ReverseSensitivityIntegrationTests(unittest.TestCase):
    def test_equal_domain_prepared_batch_matches_forward_costs(self):
        from test_car_profile import raw,profiles,east
        from tile_test.multimodal_uncertainty import prepare_fixed_batches
        a=(48.,11.);b=east(a,100);c=east(a,200);d=east(a,300)
        pp=profiles(raw([a,b,c,d],[((1,2,3,4),{'maxspeed':'36'})]))
        prepared,solved=prepare_fixed_batches(pp,(a,d),('taxi',),(1.2,),(5.,5.),
                                             ((b,d),(c,d)),frozenset())
        self.assertEqual(len(prepared),3)
        self.assertEqual(len(solved),3)
        for key,(part,domain) in prepared.items():
            value,_,cuts=solved[key]
            self.assertEqual(cuts,domain)
            self.assertAlmostEqual(value,part.solve(pp).travel_seconds,places=7)

    def test_work_limited_reverse_keeps_forward_preparation(self):
        from test_car_profile import raw,profiles,east
        from tile_test.multimodal_uncertainty import prepare_fixed_batches
        a=(48.,11.);b=east(a,100);c=east(a,200);d=east(a,300)
        pp=profiles(raw([a,b,c,d],[((1,2,3,4),{'maxspeed':'36'})]))
        prepared,solved=prepare_fixed_batches(pp,(a,d),('taxi',),(1.2,),(5.,5.),
                           ((b,d),(c,d)),frozenset(),work_limit=0)
        self.assertEqual(len(prepared),3)
        self.assertEqual(solved,{})


class LayeredTrafficFallbackTests(unittest.IsolatedAsyncioTestCase):
    async def test_hybrid_primary_vector_failure_uses_raster_fallback(self):
        from types import SimpleNamespace
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.traffic.multimodal import refine
        from tile_test.traffic.lazy import Run
        from tile_test.traffic.matching import Observation
        from tile_test.tile_grid import xyz
        w=profile([(1,2,1000,True,True)]);c=profile([(1,2,1000,True,True)],car=True)
        pp={'walking':w,'car':c};source=Source('taxi',1.,(at(w,1),),traffic=True)
        p=LocalProblem((source,),(w.graph.nodes[1],),w.graph.nodes[2],((at(w,2),),),(frozenset(),))
        tile=xyz(w.graph.nodes[1]);calls=[]
        class Matcher:
            zoom=13
            def edge_tiles(self,j):return {tile}
            def observations(self,vector,raster,**kw):
                return ({(0,d):Observation(100.,100.,100.,'raster_green') for d in (True,False)} if raster else {},{}, {},0)
            def cost_overlay(self,obs,pieces):return {},{}
        class Client:
            disabled=False;cache={}
            def purge(self):pass
            def clock(self):return 0.
            async def fetch(self,kind,tile,settings,**kw):
                calls.append(kind)
                return (None,'http_500') if kind=='vector' else (SimpleNamespace(size_bytes=1,expires=300.),'downloaded')
        async def execute(fn,*a):return fn(*a)
        r=await refine(Client(),{'traffic_strategy':'hybrid','optimization_tolerance':0.},
                       Run.start(),Matcher(),execute,p,pp)
        self.assertEqual(calls,['vector','raster'])
        self.assertEqual(r.gap,0.)

    def test_map_deferral_never_masks_a_strictly_better_open_frontier(self):
        from tile_test.multimodal_runtime import defer_layered_map
        args=dict(static_ready=True,full_snap_coverage=True,recovery_pending=False,recovered=False,
                  reason='optimality_unproven',outside=100.,local_lower=200.,incumbent=400.,tolerance=10.)
        self.assertFalse(defer_layered_map(**args))
        self.assertTrue(defer_layered_map(**dict(args,outside=250.)))
        self.assertFalse(defer_layered_map(**dict(args,local_lower=None,incumbent=None)))
        self.assertTrue(defer_layered_map(**dict(args,local_lower=None,incumbent=None,outside=math.inf)))
        self.assertFalse(defer_layered_map(**dict(args,recovery_pending=True,outside=500.)))


class TaxiDomainDominanceTests(unittest.TestCase):
    def test_dominates_each_reference_mode_on_same_directed_domain(self):
        from tile_test.multimodal_adapters import LocalProblem
        rng=random.Random(5603)
        for trial in range(60):
            rows=[(i,i+1,rng.randint(30,300),True,rng.choice((True,False))) for i in range(1,8)]
            rows.extend((u,v,rng.randint(30,300),True,True) for u,v in ((1,4),(2,6),(4,8)))
            w=profile(rows)
            c=profile(rows[:7]+rows[7::2],car=True)
            pp={'walking':w,'car':c}
            count=2+trial%3
            nodes=rng.sample(range(1,9),count)
            speeds=tuple(rng.uniform(1.,2.) for _ in nodes)
            arc=c.arcs[rng.randrange(len(c.arcs))]
            key=(arc.edge,arc.forward)
            base=arc.base_time_s
            overlay=CostOverlay(c,{key:math.inf},{key:((0.,.3,base),(.3,.6,math.inf),(.6,1.,base))})
            for mode in ('walking','car'):
                profile_=pp[mode]
                source=tuple(Source(mode,v,(at(profile_,n),),traffic=mode=='car') for n,v in zip(nodes,speeds))
                for fixed in (False,True):
                    target=8 if fixed else None
                    targets=tuple((at(profile_,target),) for _ in nodes) if fixed else None
                    point=profile_.graph.nodes[target] if fixed else None
                    args=dict(target_point=point,target_attachments=targets,overlay=overlay)
                    baseline=solve_local(pp,source,**args)
                    if not baseline.routes:continue
                    for i in range(count):
                        taxi=Source('taxi',speeds[i],(at(w,nodes[i]),),traffic=True,
                               car_starts=(Attachment(at(c,nodes[i]).edge,at(c,nodes[i]).fraction,0.,Layer.DRIVE),),
                               car_targets=(Attachment(at(c,target).edge,at(c,target).fraction,0.,Layer.DRIVE),) if fixed else ())
                        sources=tuple(taxi if j==i else a for j,a in enumerate(source))
                        terminal=None if not fixed else tuple((at(w,target),) if j==i else t for j,t in enumerate(targets))
                        problem=LocalProblem(sources,tuple(w.graph.nodes[n] for n in nodes),point,terminal,
                                             tuple(frozenset() for _ in nodes))
                        result=problem.solve(pp,overlay=overlay)
                        with self.subTest(trial=trial,mode=mode,fixed=fixed,source=i):
                            self.assertTrue(result.routes)
                            self.assertLessEqual(result.travel_seconds,baseline.travel_seconds+1e-7)
