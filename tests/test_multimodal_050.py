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
        result=fixed(profiles,s,3,allowed_arcs=set(),verified_stop=lambda j,f:False)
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
