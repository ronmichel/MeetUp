"""AP13 joint conditional-domain scheduling and snapshot identity."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import test_tiles
from tile_test.multimodal_global import JointPlan,plan_joint_domains,refine_joint_domains
from tile_test.multimodal_joint_recovery import reference_configurations


def branch(row,value,pending=False):
    outcome=NS(problem=row,result=NS(routes=(row,),travel_seconds=value),pending=pending)
    return NS(reference_modes=row,reference=outcome,lifted=outcome,feasible=True)


def fake_iter(*args,_order,_admit,_stats,**kwargs):
    for row in _order:
        if _admit(row):
            _stats['solves']+=1
            yield branch(row,20. if row==_order[0] else 10.)


class JointPlanTests(unittest.TestCase):
    def test_priority_and_complete_floors_even_with_deferred_branches(self):
        modes=('taxi','taxi')
        with patch('tile_test.multimodal_global.iter_joint_recoveries',fake_iter):
            p=plan_joint_domains(None,None,((48.,11.),(48.,11.1)),modes,(1.,1.),(5.,5.),(50.,50.),
                                 car_expanded_radii=(500.,500.),max_branches=3)
        self.assertEqual(tuple(b.reference_modes for b in p.branches),(modes,('car','car'),('walking','walking')))
        self.assertEqual(set(dict(p.floors)),set(reference_configurations(modes)))
        self.assertEqual(len(p.deferred),6)
        self.assertEqual(p.global_lower_seconds,0.)
        self.assertEqual(p.best.lifted.result.travel_seconds,10.)

    def test_static_upper_never_prunes_traffic_alternatives(self):
        modes=('taxi',)
        args=(None,None,((48.,11.),),modes,(1.,),(5.,5.),(50.,50.))
        kw=dict(car_expanded_radii=(500.,),target_point=(48.,11.),tolerance=100.,max_branches=3)
        with patch('tile_test.multimodal_global.iter_joint_recoveries',fake_iter):
            a=plan_joint_domains(*args,**kw)
            b=plan_joint_domains(*args,traffic_sources=(0,),**kw)
        # Even with a huge tolerance, pure-mode references must be tested.
        self.assertEqual(len(a.branches),3)
        self.assertFalse(a.pruned)
        self.assertEqual(len(b.branches),3)
        self.assertFalse(b.pruned)
        modes=('taxi','taxi')
        args=(None,None,((48.,11.),(48.,11.1)),modes,(1.,1.),(5.,5.),(50.,50.))
        kw=dict(car_expanded_radii=(500.,500.),tolerance=100.,max_branches=9)
        with patch('tile_test.multimodal_global.iter_joint_recoveries',fake_iter):
            a=plan_joint_domains(*args,**kw)
            b=plan_joint_domains(*args,traffic_sources=(0,1),**kw)
        self.assertEqual(len(a.branches),3)
        self.assertEqual(len(a.pruned),6)
        self.assertEqual(len(b.branches),9)
        self.assertFalse(b.pruned)


class JointTrafficTests(unittest.IsolatedAsyncioTestCase):
    def fixture(self):
        rows=(('taxi',),('car',),('walking',))
        p=JointPlan(rows,tuple(branch(row,i+10.) for i,row in enumerate(rows)),tuple((row,1.) for row in rows),(),(),3,0)
        run=NS(snapshot={},max_requests=6,max_iterations=6,requests=0,iterations=0,witness_items=(),used_expiries=())
        return p,run

    async def test_same_final_snapshot_and_verified_priority(self):
        p,run=self.fixture();calls=[]
        async def fake(client,settings,r,matcher,execute,problem,profiles,*,cache_only,**kw):
            calls.append((problem,cache_only,r.max_requests-r.requests))
            if not cache_only:
                r.snapshot[problem]=object();r.requests+=1;r.iterations+=1
            r.witness_items=(problem,);r.used_expiries=(100.+len(r.snapshot),)
            # Native becomes slower only after the other branch's evidence.
            v=5. if problem==('taxi',) and ('car',) not in r.snapshot else 20. if problem==('taxi',) else 12.
            upper=NS(routes=() if problem==('walking',) else (1,),travel_seconds=v)
            return NS(upper=upper,nominal=NS(routes=(1,),travel_seconds=2.))
        out=await refine_joint_domains(None,{},run,None,None,p,{},_refine=fake)
        self.assertEqual(out.chosen.branch.reference_modes,('car',))
        self.assertTrue(out.chosen.verified)
        self.assertEqual(run.witness_items,(('car',),('taxi',),('walking',)))
        self.assertEqual(run.used_expiries,(103.,))
        self.assertEqual(run.requests,3)
        self.assertEqual((run.max_requests,run.max_iterations),(6,6))
        self.assertEqual(len(calls),5)
        self.assertEqual(len({r.snapshot for r in out.evaluated}),1)
        self.assertIn(('walking',),out.unresolved)
        self.assertEqual(out.global_lower_seconds,1.)

    async def test_losing_traffic_expiry_is_retained_when_walking_wins(self):
        p,run=self.fixture()
        async def fake(client,settings,r,matcher,execute,problem,profiles,**kw):
            r.used_expiries=() if problem==('walking',) else (101. if problem==('car',) else 102.,)
            r.witness_items=() if problem==('walking',) else (problem,)
            return NS(upper=NS(routes=(1,),travel_seconds=2. if problem==('walking',) else 10.),nominal=None)
        out=await refine_joint_domains(None,{},run,None,None,p,{},_refine=fake)
        self.assertEqual(out.chosen.branch.reference_modes,('walking',))
        self.assertEqual(run.used_expiries,(101.,102.))
        self.assertEqual(run.witness_items,(('taxi',),('car',)))

    async def test_caps_restored_on_failure(self):
        p,run=self.fixture()
        async def fail(*a,**kw):raise RuntimeError('cancel')
        with self.assertRaises(RuntimeError):await refine_joint_domains(None,{},run,None,None,p,{},_refine=fail)
        self.assertEqual((run.max_requests,run.max_iterations),(6,6))

    async def test_replaced_tile_identity_rechecks_old_results(self):
        p,run=self.fixture();calls=[];run.snapshot['tile']=object()
        async def fake(client,settings,r,matcher,execute,problem,profiles,*,cache_only,**kw):
            calls.append((problem,cache_only))
            if problem==('car',) and not cache_only:r.snapshot['tile']=object()
            return NS(upper=NS(routes=(1,),travel_seconds=10.),nominal=None)
        await refine_joint_domains(None,{},run,None,None,p,{},_refine=fake)
        self.assertIn((('taxi',),True),calls)
        self.assertNotIn((('car',),True),calls)
