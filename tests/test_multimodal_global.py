"""AP13 joint conditional-domain scheduling and snapshot identity."""
import unittest
from dataclasses import dataclass
from types import SimpleNamespace as NS
from unittest.mock import patch

import test_tiles
from tile_test.multimodal_global import JointPlan,plan_joint_domains,refine_joint_domains,traffic_window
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


    def test_map_filter_keeps_other_branch_bottlenecks_and_nominal_alternatives(self):
        from tile_test.search import Candidate,relevant_candidates
        from math import inf
        tile=Candidate((1,2),20.,(1000.,1000.,1000.),(120.,20.,inf))
        result=dict(optimal_travel_seconds=100.,upper_bound_seconds=100.,
                    individual_seconds=(100.,30.,0.),snap_domain_m=(5.,5.,5.),
                    gps_free_snap_m=(0.,0.,0.))
        self.assertEqual(relevant_candidates((tile,),result,(1.,1.,0.),5.),[])
        result['multimodal_joint_domain']=True
        self.assertEqual([x.key for x in relevant_candidates((tile,),result,(1.,1.,0.),5.)],[(1,2)])
        far=Candidate((2,2),200.,(1000.,1000.,1000.),(200.,200.,inf))
        # A frontier bound ranks a tile but does not prove that its
        # full-way OSM contents cannot contain an overhanging shortcut.
        self.assertEqual(relevant_candidates((far,),result,(1.,1.,0.),5.),[far])
        # A noncompetitive tile can still be required by another
        # branch's wider GPS search domain. Do not change the selected
        # route's own snap metadata to make the filter retain it.
        wider=Candidate((3,2),200.,(300.,1000.,1000.),(200.,200.,inf))
        result['multimodal_search_snap_domain_m']=[600.,5.,5.]
        self.assertEqual([x.key for x in relevant_candidates((wider,),result,(1.,1.,0.),5.)],[(3,2)])
        self.assertEqual(result['snap_domain_m'],(5.,5.,5.))
        result['upper_bound_seconds']=None
        self.assertEqual(relevant_candidates((far,),result,(1.,1.,0.),5.),[far])

    def test_joint_frontier_tiers_and_no_discard(self):
        from tile_test.search import Candidate,joint_frontier_plan,JOINT_COMPONENT,JOINT_SNAP,JOINT_ROUTE,JOINT_EXPLORATORY
        from math import inf
        component=Candidate((1,1),1000.,(500.,500.,500.),(1000.,1000.,inf))
        snap=Candidate((1,2),500.,(400.,1000.,1000.),(500.,500.,inf))
        possible=Candidate((1,3),20.,(1000.,1000.,1000.),(300.,20.,inf))
        far=Candidate((1,4),200.,(1000.,1000.,1000.),(200.,200.,inf))
        farther=Candidate((1,5),300.,(1000.,1000.,1000.),(300.,300.,inf))
        result=dict(multimodal_joint_domain=True,multimodal_route_verified=True,
                    upper_bound_seconds=100.,individual_seconds=(100.,30.,0.),
                    multimodal_search_snap_domain_m=(500.,5.,5.),
                    gps_free_snap_m=(0.,0.,0.),gps_snap_frontier_keys=(component.key,),
                    gps_snap_network_pending=True)
        p=joint_frontier_plan((farther,far,possible,snap,component),result,(1.,1.,0.),5.)
        self.assertEqual(p.ordered,(component,snap,possible,far,farther))
        self.assertEqual(tuple(p.tier(c) for c in p.ordered),
                         (JOINT_COMPONENT,JOINT_SNAP,JOINT_ROUTE,JOINT_EXPLORATORY,JOINT_EXPLORATORY))
        self.assertEqual(p.batch(p.ordered),[component])
        self.assertEqual(p.batch(p.ordered[3:]),[far])
        self.assertEqual(p.ordered[2].lower_cost,possible.lower_cost)
        # No verified upper: a nominal ETA cannot demote either far tile.
        for change in ({'upper_bound_seconds':None},{'multimodal_route_verified':False}):
            q=joint_frontier_plan((far,farther,possible,snap,component),dict(result,**change),(1.,1.,0.),5.)
            self.assertEqual(q.ordered[:2],(component,snap))
            self.assertTrue(all(q.tier(c)==JOINT_ROUTE for c in (far,farther,possible)))
            self.assertEqual(set(q.batch(q.ordered[2:])),{far,farther,possible})

    def test_mobile_full_free_radius_and_strict_threshold(self):
        from tile_test.search import Candidate,joint_frontier_plan,JOINT_ROUTE,JOINT_EXPLORATORY
        c=Candidate((2,2),140.,(1000.,1000.))
        result=dict(multimodal_route_verified=True,upper_bound_seconds=100.,
                    gps_free_snap_m=(50.,0.),snap_domain_m=(5.,5.))
        self.assertEqual(joint_frontier_plan((c,),result,(1.,1.),99.).tier(c),JOINT_ROUTE)
        result['gps_free_snap_m']=(0.,0.)
        self.assertEqual(joint_frontier_plan((c,),result,(1.,1.),99.).tier(c),JOINT_EXPLORATORY)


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

    async def test_independent_upper_remains_available_without_observations(self):
        p,run=self.fixture()
        @dataclass(frozen=True)
        class Traffic:
            upper: object
            nominal: object
        async def fake(*args,**kw):
            return Traffic(NS(routes=(),travel_seconds=float('inf')),NS(routes=(1,),travel_seconds=2.))
        def fallback(b):
            return NS(routes=(1,),travel_seconds=30.) if b.reference_modes==('walking',) else None
        out=await refine_joint_domains(None,{},run,None,None,p,{},_refine=fake,independent_upper=fallback)
        self.assertTrue(out.chosen.verified)
        self.assertEqual(out.chosen.branch.reference_modes,('walking',))
        self.assertEqual(out.chosen.result.travel_seconds,30.)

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

    async def test_window_rotates_and_keeps_protected_winner(self):
        rows=reference_configurations(('taxi','taxi'))
        p=JointPlan(rows,tuple(branch(row,i+10.) for i,row in enumerate(rows)),
                    tuple((row,1.) for row in rows),(),(),9,0)
        protected=(rows[0],rows[-1]);cursor=0;seen=set()
        for _ in range(7):
            window,cursor=traffic_window(p,cursor=cursor,protected=protected,max_branches=3)
            self.assertEqual(len(window),3)
            self.assertEqual(window[:2],protected)
            seen.update(window)
        self.assertEqual(seen,set(rows))
        with self.assertRaises(ValueError):
            traffic_window(p,protected=protected,max_branches=2)

    async def test_window_omissions_are_unresolved_and_winner_is_rechecked(self):
        p,run=self.fixture()
        calls=[]
        async def fake(client,settings,r,matcher,execute,problem,profiles,*,cache_only,**kw):
            calls.append((problem,r.snapshot['epoch'],cache_only))
            epoch=r.snapshot['epoch']
            value=(5. if problem==('taxi',) else 12.) if epoch==1 else (30. if problem==('taxi',) else 9.)
            return NS(upper=NS(routes=(1,),travel_seconds=value),nominal=None)
        run.snapshot['epoch']=1
        first=await refine_joint_domains(None,{},run,None,None,p,{},selected_modes=(('taxi',),('car',)),_refine=fake)
        self.assertEqual(first.chosen.branch.reference_modes,('taxi',))
        self.assertIn(('walking',),first.unresolved)
        self.assertEqual(first.global_lower_seconds,p.global_lower_seconds)
        _,fresh=self.fixture();fresh.snapshot['epoch']=2
        second=await refine_joint_domains(None,{},fresh,None,None,p,{},selected_modes=(('taxi',),('walking',)),_refine=fake)
        self.assertEqual(second.chosen.branch.reference_modes,('walking',))
        self.assertEqual(second.chosen.result.travel_seconds,9.)
        self.assertIn(('car',),second.unresolved)
        self.assertIn((('taxi',),2,False),calls)
        self.assertEqual(len(second.evaluated),2)
        with self.assertRaises(ValueError):
            await refine_joint_domains(None,{},fresh,None,None,p,{},selected_modes=(('taxi',),('taxi',)),_refine=fake)
        with self.assertRaises(ValueError):
            await refine_joint_domains(None,{},fresh,None,None,p,{},selected_modes=(('stationary',),),_refine=fake)

    async def test_safe_floor_suppresses_only_current_snapshot_network_work(self):
        from dataclasses import replace
        p,run=self.fixture()
        p=replace(p,floors=((('taxi',),1.),(('car',),12.),(('walking',),2.)))
        calls=[]
        async def fake(client,settings,r,matcher,execute,problem,profiles,*,cache_only,**kw):
            calls.append((problem,cache_only))
            if problem==('walking',) and not cache_only:r.snapshot['new']=object()
            value=20. if problem==('taxi',) and r.snapshot else 10. if problem==('taxi',) else 12. if problem==('car',) else 30.
            return NS(upper=NS(routes=(1,),travel_seconds=value),nominal=None)
        out=await refine_joint_domains(None,{},run,None,None,p,{},_refine=fake)
        self.assertIn((('car',),True),calls)
        self.assertIn((('walking',),False),calls)
        self.assertIn((('taxi',),True),calls)
        self.assertEqual(out.chosen.branch.reference_modes,('car',))
        self.assertEqual(len(out.evaluated),3)
        self.assertEqual(len({r.snapshot for r in out.evaluated}),1)
