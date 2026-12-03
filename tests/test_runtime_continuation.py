"""AP14b2a static runtime continuation policy."""
import unittest
from types import SimpleNamespace as NS

import test_tiles
from tile_test.multimodal_runtime import static_resume_allowed,recovery_can_continue,retain_static_witness
from tile_test.multimodal_joint_refinement import JointRefinement


class RuntimeContinuationPolicyTests(unittest.TestCase):
    def test_only_clean_small_static_models(self):
        pp={k:NS(graph=NS(edges=range(100))) for k in ('walking','car')}
        inp=NS(traffic=(),modes=('taxi',)*4,mobile_values=lambda x:x)
        self.assertTrue(static_resume_allowed(pp,inp,True,False))
        self.assertFalse(static_resume_allowed(pp,inp,False,False))
        self.assertFalse(static_resume_allowed(pp,inp,True,True))
        inp.traffic=(0,)
        self.assertFalse(static_resume_allowed(pp,inp,True,False))
        inp.traffic=()
        pp['car'].graph.edges=range(100000)
        self.assertFalse(static_resume_allowed(pp,inp,True,False))

    def test_local_pending_uses_loaded_gap_not_geographic_certificate(self):
        plan=NS(deferred=(1,),resume_token=object(),best=None,
                static_refinement=None,continuous_bounds=None)
        self.assertTrue(recovery_can_continue(plan,1.))
        plan.best=NS(lifted=NS(result=NS(travel_seconds=10.)))
        plan.continuous_bounds=NS(loaded_seconds=9.5)
        self.assertFalse(recovery_can_continue(plan,1.))
        self.assertTrue(recovery_can_continue(plan,.1))
        plan.continuous_bounds.loaded_seconds=12.
        self.assertTrue(recovery_can_continue(plan,1.))
        plan.deferred=()
        self.assertFalse(recovery_can_continue(plan,.1))

    def test_prior_sampled_incumbent_is_not_lost(self):
        candidate=lambda t:NS(result=NS(travel_seconds=t))
        old=JointRefinement(candidate(7.),candidate(10.),solves=2)
        new=JointRefinement(candidate(8.),candidate(9.),solves=1)
        result=retain_static_witness(old,new)
        self.assertIs(result.chosen,old.chosen)
        self.assertIs(result.initial,new.initial)
        self.assertEqual(result.solves,1)
        self.assertTrue(result.improved)
        faster=JointRefinement(candidate(6.),candidate(9.))
        self.assertIs(retain_static_witness(old,faster),faster)
