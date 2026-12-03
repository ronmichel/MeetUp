"""Loaded-graph relaxation including unenumerated transfers."""
import unittest
from types import SimpleNamespace as NS

import test_tiles
from tile_test.multimodal_graph_relaxation import relaxed_graph_lower
from tile_test.driving import CAR_CAP_KMH
from tile_test.routing import distance


def profile(rows,nodes=None):
    nodes=nodes or {i:(48.,11.+i*.001) for row in rows for i in row[:2]}
    edges=tuple(NS(u=u,v=v,length=d) for u,v,d in rows)
    inc={}
    for j,e in enumerate(edges):
        inc.setdefault(e.u,[]).append(j);inc.setdefault(e.v,[]).append(j)
    return NS(graph=NS(nodes=nodes,edges=edges,incidence=inc))


def source(mode,j,*,car_starts=(),targets=()):
    return NS(mode=mode,walking_mps=1.,starts=() if j is None else (NS(edge=j),),
              car_starts=tuple(NS(edge=k) for k in car_starts),car_targets=tuple(NS(edge=k) for k in targets))


def problem(sources,target=None,attachments=None,approaches=(),geometric=True):
    return NS(sources=tuple(sources),target_point=target,target_attachments=attachments,
              target_approaches=approaches,geometric=geometric)


class RelaxedGraphTests(unittest.TestCase):
    def test_pairwise_distance_through_union_of_walk_and_car(self):
        w=profile(((1,2,10.),(3,4,100.),(5,6,10.)))
        c=profile(((2,3,200.),(4,5,300.)))
        p=problem((source('taxi',0),source('walking',2)))
        r=relaxed_graph_lower(dict(walking=w,car=c),p)
        self.assertAlmostEqual(r.lower_seconds,600./(CAR_CAP_KMH/3.6+1.),places=5)
        self.assertTrue(r.complete)
        self.assertEqual(relaxed_graph_lower(dict(walking=w,car=c),p,max_settled=0).lower_seconds,0.)
        limited=relaxed_graph_lower(dict(walking=w,car=c),p,max_settled=3)
        self.assertFalse(limited.complete)
        self.assertLessEqual(limited.lower_seconds,r.lower_seconds)
        self.assertGreater(limited.lower_seconds,0.)

    def test_parallel_edge_relaxation_and_direct_car_root(self):
        w=profile(((1,2,10.),(2,3,100.),(3,4,10.)))
        c=profile(((1,2,10.),(2,3,50.)))
        p=problem((source('taxi',None,car_starts=(0,)),source('walking',2)))
        r=relaxed_graph_lower(dict(walking=w,car=c),p)
        self.assertAlmostEqual(r.lower_seconds,50./(CAR_CAP_KMH/3.6+1.),places=5)

    def test_fixed_target_outward_radius_is_not_limited_to_candidate_edges(self):
        nodes={i:(48.,11.+i*.001) for i in range(1,5)}
        rows=tuple((i,i+1,distance(nodes[i],nodes[i+1])) for i in range(1,4))
        w=profile(rows,nodes);c=profile(rows,nodes)
        # The target is inside the last edge; no explicit parking candidate
        # was supplied. The outward radius relaxation still sees that edge.
        target=(48.,11.0035)
        approach=NS(road_edges=(),radius=10.)
        p=problem((source('car',0),),target,((),),(approach,))
        r=relaxed_graph_lower(dict(walking=w,car=c),p)
        self.assertTrue(r.complete)
        self.assertAlmostEqual(r.lower_seconds,rows[1][2]/(CAR_CAP_KMH/3.6),places=5)

    def test_missing_index_and_nonmetric_model_do_not_claim_proof(self):
        w=profile(((1,2,1.),));c=profile(((1,2,1.),))
        pp=dict(walking=w,car=c);p=problem((source('taxi',0),source('walking',0)))
        del c.graph.incidence
        self.assertEqual(relaxed_graph_lower(pp,p).reason,'index_unavailable')
        p.geometric=False
        self.assertEqual(relaxed_graph_lower(pp,p).reason,'nonmetric_model')

    def test_existing_directed_indices_are_read_as_undirected(self):
        w=profile(((1,2,10.),(3,2,30.),(3,4,10.)))
        c=profile(())
        for p in (w,c):
            del p.graph.incidence
            p.adjacency={};p.incoming={}
            for e in p.graph.edges:
                p.adjacency.setdefault(e.u,[]).append(e)
                p.incoming.setdefault(e.v,[]).append(e)
        p=problem((source('walking',0),source('walking',2)))
        r=relaxed_graph_lower(dict(walking=w,car=c),p)
        self.assertAlmostEqual(r.lower_seconds,15.,places=5)
        self.assertTrue(r.complete)

    def test_disconnected_graph_is_only_local_relaxation_infeasibility(self):
        w=profile(((1,2,1.),(3,4,1.)));c=profile(())
        p=problem((source('taxi',0),source('walking',1)))
        r=relaxed_graph_lower(dict(walking=w,car=c),p)
        self.assertTrue(r.complete)
        self.assertEqual(r.lower_seconds,float('inf'))
