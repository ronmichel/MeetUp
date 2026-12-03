"""AP13.3b: shared optional work and verified incumbent identity."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import test_tiles
from tile_test.multimodal_joint_refinement import Candidate,refine_candidates


def candidate(mode,time,*,overlay=None,allowed=None,stops=None,verified=True):
    return Candidate(NS(reference_modes=(mode,)),NS(name=mode),
                     NS(routes=(mode,) if verified else (),travel_seconds=time),
                     overlay,allowed,stops,mode)


class JointRefinementTests(unittest.TestCase):
    def setUp(self):
        self.pp={k:NS(graph=NS(edges=(1,2))) for k in ('walking','car')}
        self.bounds=NS(loaded_seconds=2.,road_cap_mps=10.)
        self.rows=(candidate('taxi',10.),candidate('car',12.),candidate('walking',15.))
        self.floors=tuple((c.branch.reference_modes,2.) for c in self.rows)

    def test_tight_loaded_bound_needs_no_solver(self):
        self.bounds.loaded_seconds=9.9
        with patch('tile_test.multimodal_joint_refinement.refine_loaded_problem',
                   side_effect=AssertionError('unexpected solve')):
            r=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=.2)
            self.assertEqual(r.reason,'loaded_within_tolerance')
            self.assertIs(r.chosen,self.rows[0])
            self.assertEqual((r.attempted,r.solves,r.samples,r.scanned),(0,0,0,0))
            r=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,enabled=False)
            self.assertEqual(r.reason,'deferred_map_or_cache')

    def test_shared_budget_other_branch_wins_matching_overlay(self):
        self.rows=(self.rows[0],candidate('car',12.,overlay=object(),allowed=frozenset({1}),stops={1:((0.,.5),)}),self.rows[2])
        calls=[]
        def solve(pp,p,**kw):
            calls.append((p,kw))
            t=8. if p.name=='car' else kw['initial_result'].travel_seconds+1.
            return NS(problem=NS(name=p.name+' refined'),
                      result=NS(routes=(p.name,),travel_seconds=t),
                      solves=kw['max_extra_solves'],samples=kw['max_samples'],
                      scanned=kw['max_segments'],pruned=0)
        r=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,
                            max_solves=2,max_samples=8,max_segments=9,_refine=solve)
        self.assertTrue(r.improved)
        self.assertEqual(r.chosen.payload,'car')
        self.assertIs(r.chosen.overlay,self.rows[1].overlay)
        self.assertEqual(r.chosen.allowed,self.rows[1].allowed)
        self.assertEqual(r.chosen.stops,self.rows[1].stops)
        self.assertIs(calls[1][1]['initial_result'],self.rows[1].result)
        self.assertIs(calls[1][1]['overlay'],self.rows[1].overlay)
        self.assertEqual(calls[1][1]['incumbent_seconds'],10.)
        self.assertEqual(r.chosen.problem.name,'car refined')
        self.assertEqual(r.solves,2)
        self.assertLessEqual(r.samples,8)
        self.assertLessEqual(r.scanned,9)
        self.assertEqual(r.reason,'continuous_unresolved')

    def test_branch_floor_and_missing_witness_do_not_consume_solves(self):
        rows=(candidate('taxi',10.),candidate('car',12.),candidate('walking',1.,verified=False))
        floors=((('taxi',),2.),(('car',),11.),(('walking',),0.))
        calls=[]
        def solve(pp,p,**kw):
            calls.append(p.name)
            return NS(problem=p,result=kw['initial_result'],solves=0,samples=0,scanned=0,pruned=0)
        r=refine_candidates(self.pp,rows,self.bounds,floors,tolerance=0.,_refine=solve)
        self.assertEqual(calls,['taxi'])
        self.assertEqual(r.pruned,1)
        self.assertIs(r.chosen,rows[0])
        self.assertFalse(r.improved)

    def test_static_visit_continuation_retains_incumbent_and_visits_remaining_rows(self):
        calls=[]
        def solve(pp,p,**kw):
            calls.append(p.name)
            t=8. if p.name=='taxi' else 7. if p.name=='walking' else 12.
            return NS(problem=p,result=NS(routes=(p.name,),travel_seconds=t),
                      solves=1,samples=1,scanned=1,pruned=0)
        first=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,
                                max_solves=1,_refine=solve)
        second=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,
                                 max_solves=1,_refine=solve,previous=first)
        third=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,
                                max_solves=1,_refine=solve,previous=second)
        self.assertEqual(calls,['taxi','car','walking'])
        self.assertEqual(second.chosen.result.travel_seconds,8.)
        self.assertEqual(third.chosen.result.travel_seconds,7.)
        self.assertEqual(len(third.visited_modes),3)
        fourth=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,
                                 max_solves=1,_refine=solve,previous=third)
        self.assertEqual(calls,['taxi','car','walking'])
        self.assertEqual(fourth.chosen.result.travel_seconds,7.)
        self.assertEqual(fourth.reason,'continuous_unresolved')

    def test_static_checkpoints_rotate_after_all_first_visits(self):
        calls=[]
        def solve(pp,p,**kw):
            cp=kw['checkpoint']
            calls.append((p.name,cp.total_samples if cp is not None else 0))
            samples=1+(cp.total_samples if cp is not None else 0)
            saved=NS(profiles=pp,original=p,open_nodes=(),tolerance=0.,road_cap_mps=10.,
                     total_samples=samples) if samples<2 else None
            return NS(problem=p,result=kw['initial_result'],solves=1,samples=1,
                      scanned=0 if cp is not None else 1,pruned=0,checkpoint=saved)
        state=None
        for i in range(6):
            state=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,
                                    max_solves=1,_refine=solve,previous=state,retain_checkpoints=True)
            self.assertLessEqual(state.solves,1)
        self.assertEqual(calls,[('taxi',0),('car',0),('walking',0),
                                ('taxi',1),('car',1),('walking',1)])
        self.assertFalse(state.checkpoints)
        self.assertEqual(len(state.visited_modes),3)
        state=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,
                                max_solves=1,_refine=solve,previous=state,retain_checkpoints=True)
        self.assertEqual(len(calls),6)

    def test_excess_work_is_detected(self):
        def solve(pp,p,**kw):
            return NS(problem=p,result=kw['initial_result'],solves=100,samples=0,scanned=0,pruned=0)
        with self.assertRaises(ValueError):
            refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,_refine=solve)

    def test_large_graph_and_zero_budget_retain_incumbent(self):
        for kwargs,reason in ((dict(max_edges=3),'edge_budget'),(dict(max_samples=0),'work_limit')):
            r=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,**kwargs)
            self.assertIs(r.chosen,self.rows[0])
            self.assertEqual(r.reason,reason)
            self.assertEqual(r.solves,0)

    def test_optional_refinement_does_not_replace_incumbent_on_roundoff(self):
        def solve(pp,p,**kw):
            return NS(problem=p,result=NS(routes=(1,),travel_seconds=10.-1e-9),
                      solves=1,samples=1,scanned=1,pruned=0)
        r=refine_candidates(self.pp,self.rows,self.bounds,self.floors,tolerance=0.,_refine=solve)
        self.assertIs(r.chosen,self.rows[0])
