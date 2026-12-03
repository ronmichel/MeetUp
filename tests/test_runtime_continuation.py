"""AP14b2a static runtime continuation policy."""
import unittest
from types import SimpleNamespace as NS

import test_tiles
from tile_test.multimodal_runtime import static_resume_allowed,static_resume_batch,recovery_can_continue,retain_static_witness
from tile_test.multimodal_joint_refinement import JointRefinement


class RuntimeContinuationPolicyTests(unittest.TestCase):
    def test_clean_static_models_progress_at_any_graph_size(self):
        pp={k:NS(graph=NS(edges=range(100))) for k in ('walking','car')}
        inp=NS(traffic=(),modes=('taxi',)*4,mobile_values=lambda x:x)
        self.assertTrue(static_resume_allowed(pp,inp,True,False))
        self.assertFalse(static_resume_allowed(pp,inp,False,False))
        self.assertFalse(static_resume_allowed(pp,inp,True,True))
        inp.traffic=(0,)
        self.assertFalse(static_resume_allowed(pp,inp,True,False))
        inp.traffic=()
        self.assertEqual(static_resume_batch(pp),5)
        pp['car'].graph.edges=range(100000)
        self.assertTrue(static_resume_allowed(pp,inp,True,False))
        self.assertEqual(static_resume_batch(pp),1)
        pp['car'].graph.edges=range(1000000)
        self.assertEqual(static_resume_batch(pp),1)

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
        self.assertTrue(recovery_can_continue(plan,100.,traffic=True))
        plan.deferred=()
        self.assertFalse(recovery_can_continue(plan,.1))
        self.assertFalse(recovery_can_continue(plan,.1,traffic=True))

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


class CoordinatorContinuationTests(unittest.IsolatedAsyncioTestCase):
    def make(self,td,limit):
        import time
        from test_tiles import record,get_coordinator
        from test_mode_switches import init_modes
        from test_proximity import CoordinatorProximityTests
        from test_car_profile import raw
        from test_local_snap_recovery import KEY,xy
        # A connected physical road graph, three mobile Taxi sources.
        points=[xy(-100),xy(100),xy(0,100)]
        data=raw(points+[xy(0,-100)],[((1,4,2),{'maxspeed':'20'}),
                                      ((4,3),{'maxspeed':'20'})])
        c=init_modes(CoordinatorProximityTests().coordinator(td,points,[5.]*3,data))
        c.settings.update(max_area=limit,max_snap=5,car_gps_recovery_m=500,
                          optimization_tolerance=0.)
        c.settings.update({f'tracker_{i+1}':v for i,v in enumerate(c.trackers)})
        for i in range(3):c.set_travel_mode(i,'taxi')
        c.tile_disk.write(KEY,record(KEY,data['elements'],when=time.time()))
        c.next_fetch=time.time()+3600
        async def offline(box):
            c.calls.append(box)
            raise get_coordinator().FetchDeferred('HTTP cooldown')
        c.download_tile=offline
        return c,points

    def conservative_bounds(self,*args,**kwargs):
        from dataclasses import replace
        from tile_test.multimodal_domain_bounds import continuous_domain_bounds
        b=continuous_domain_bounds(*args,**kwargs)
        # Keep a valid but deliberately weak local floor to exercise
        # scheduling even if the physical fixture has an easy certificate.
        return replace(b,loaded_seconds=b.global_seconds)

    async def test_real_refresh_advances_after_geographic_exhaustion(self):
        import tempfile
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,0)
            with patch('tile_test.multimodal_runtime.continuous_domain_bounds',
                       side_effect=self.conservative_bounds):
                previous=await c._calculate()
                self.assertIn('travel_seconds',previous)
                self.assertTrue(previous['search_exhausted'])
                self.assertTrue(previous['search_pending'])
                self.assertTrue(previous['multimodal_recovery_local_pending'])
                p=c._layered_static_memo[2];graph=c.graph
                self.assertEqual(len(p.branches),5)
                for _ in range(6):
                    if not previous['multimodal_recovery_local_pending']:break
                    result=await c._calculate()
                    q=c._layered_static_memo[2]
                    self.assertIs(c.graph,graph)
                    self.assertIs(q.resume_token,p.resume_token)
                    self.assertLess(len(q.deferred),len(p.deferred))
                    self.assertLessEqual(len(q.branches)-len(p.branches),5)
                    self.assertLessEqual(result['multimodal_recovery_full_witnesses'],5)
                    self.assertLessEqual(result['travel_seconds'],previous['travel_seconds']+1e-7)
                    self.assertFalse(result['within_tolerance'])
                    self.assertEqual(len(q.branches)+len(q.pruned)+len(q.deferred),27)
                    if result['multimodal_recovery_local_pending']:
                        self.assertTrue(result['search_pending'])
                    p,previous=q,result
                self.assertFalse(previous['multimodal_recovery_local_pending'])
                self.assertFalse(p.deferred)
                self.assertEqual(c.calls,[])

    async def test_http_cooldown_does_not_freeze_and_accuracy_invalidates(self):
        import tempfile
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,1000)
            with patch('tile_test.multimodal_runtime.continuous_domain_bounds',
                       side_effect=self.conservative_bounds):
                first=await c._calculate()
                self.assertTrue(first['multimodal_recovery_local_pending'])
                p=c._layered_static_memo[2]
                graph=c.graph
                self.assertTrue(c.http_blocked(__import__('time').time()))
                second=await c._calculate()
                q=c._layered_static_memo[2]
                self.assertIs(q.resume_token,p.resume_token)
                self.assertLess(len(q.deferred),len(p.deferred))
                self.assertLessEqual(second['travel_seconds'],first['travel_seconds']+1e-7)
                c.gps_accuracy=[6.,5.,5.]
                changed=await c._calculate()
                r=c._layered_static_memo[2]
                self.assertIs(c.graph,graph)
                self.assertIsNot(r.resume_token,q.resume_token)
                self.assertEqual(len(r.branches),5)
                self.assertEqual(changed['input_gps_accuracy_m'],[6.,5.,5.])
                # GPS movement above jitter threshold likewise restarts.
                from test_local_snap_recovery import xy
                points[0]=xy(-90,-10)
                await c._calculate()
                moved=c._layered_static_memo[2]
                self.assertIsNot(moved.resume_token,r.resume_token)
                self.assertEqual(len(moved.branches),5)

    async def test_traffic_enabled_no_client_still_continues_static_ledger(self):
        import tempfile
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,0)
            for i in range(3):c.set_traffic(i,True)
            c.traffic_client=None
            first=await c._calculate()
            p=c._layered_static_memo[2]
            self.assertTrue(p.replay_static)
            self.assertTrue(first['multimodal_recovery_local_pending'])
            self.assertTrue(first['search_pending'])
            for _ in range(6):
                if not p.deferred:break
                result=await c._calculate()
                q=c._layered_static_memo[2]
                self.assertIs(q.resume_token,p.resume_token)
                self.assertLess(len(q.deferred),len(p.deferred))
                self.assertLessEqual(sum(b.lifted is not None for b in q.branches),5)
                self.assertFalse(q.pruned)
                self.assertFalse(result['within_tolerance'])
                p=q
            self.assertFalse(p.deferred)
            self.assertEqual(len(p.branches),27)
