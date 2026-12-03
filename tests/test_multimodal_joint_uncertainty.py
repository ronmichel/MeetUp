"""AP13.5a: sensitivity must re-evaluate the entire reference ledger."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import test_tiles
from test_car_profile import raw,profiles
from test_local_snap_recovery import KEY,xy
from tile_test.multimodal_joint_recovery import iter_joint_recoveries,reference_configurations
from tile_test.multimodal_joint_uncertainty import estimate_joint
from tile_test.search import TileCoverage
from tile_test.cancellation import SearchSuperseded


class JointSensitivityTests(unittest.TestCase):
    def setup_model(self):
        a,b=xy(-100),xy(100)
        self.pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        self.cov=TileCoverage(frozenset({KEY}))
        self.a=a;self.b=b
        self.args=dict(profiles=self.pp,coverage=self.cov,points=(a,),modes=('taxi',),
            walking_mps=(1.,),accuracy=(0.,0.),selected_point=b,selected_seconds=20.,
            normal_radii=(5.,5.),expanded_radii=(5.,5.),car_expanded_radii=(5.,),
            target_point=b,clock=lambda:0.)

    def setUp(self):
        self.setup_model()

    def test_real_fixed_zero_accuracy_reproduces_joint_reference_optimum(self):
        branches=tuple(iter_joint_recoveries(self.pp,self.cov,(self.a,),('taxi',),(1.,),
                    (5.,5.),(5.,5.),car_expanded_radii=(5.,),target_point=self.b))
        nominal=min(b.lifted.result.travel_seconds for b in branches if b.feasible)
        r=estimate_joint(**dict(self.args,selected_seconds=nominal))
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['uncertainty_reference_configurations'],3)
        self.assertEqual(r['uncertainty_unique_scenarios'],1)
        self.assertEqual(r['uncertainty_scenarios'],32)
        self.assertEqual(r['time_uncertainty_seconds'],0)
        self.assertEqual(r['optimal_time_uncertainty_seconds'],0)
        self.assertEqual(r['uncertainty_hypothesis_status'],'estimated')
        self.assertAlmostEqual(r['uncertainty_hypothesis_seconds'][0]['difference_seconds'],0.,places=2)

    def test_nominal_hypotheses_keep_walking_boarding_and_vehicle_egress(self):
        from dataclasses import replace
        from tile_test.multimodal_joint_uncertainty import native_hypothesis_times
        branch=next(iter_joint_recoveries(self.pp,self.cov,(self.a,),('taxi',),(1.,),
                    (5.,5.),(5.,5.),car_expanded_radii=(5.,),target_point=self.b))
        problem=branch.lifted.problem
        source=problem.sources[0]
        self.assertTrue(source.starts and source.car_starts)
        modified=replace(source,starts=tuple(replace(a,seconds=a.seconds+8.) for a in source.starts))
        result=native_hypothesis_times(self.pp,replace(problem,sources=(modified,)))
        self.assertAlmostEqual(result[0]['vehicle'],20.,places=2)
        self.assertAlmostEqual(result[0]['pedestrian'],28.,places=2)
        self.assertAlmostEqual(result[0]['difference_seconds'],8.,places=2)
        missing=native_hypothesis_times(self.pp,replace(problem,sources=(replace(source,car_starts=()),)))
        self.assertIsNone(missing[0]['vehicle'])
        self.assertIsNone(missing[0]['difference_seconds'])

    def test_real_moving_zero_accuracy(self):
        args=dict(self.args,points=(self.a,self.b),modes=('taxi','car'),
                  walking_mps=(1.,1.),car_expanded_radii=(5.,5.),target_point=None)
        branches=tuple(iter_joint_recoveries(self.pp,self.cov,args['points'],args['modes'],args['walking_mps'],
                    args['normal_radii'],args['expanded_radii'],car_expanded_radii=args['car_expanded_radii']))
        best=min((b.lifted.result for b in branches if b.feasible),key=lambda r:r.travel_seconds)
        r=estimate_joint(**dict(args,selected_point=best.point,selected_seconds=best.travel_seconds))
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['time_uncertainty_seconds'],0)
        self.assertEqual(r['optimal_time_uncertainty_seconds'],0)

    def test_regional_moving_work_accounts_for_all_reference_and_terminal_solves(self):
        from tile_test.multimodal_global import plan_joint_domains
        from tile_test.multimodal_adapters import LocalProblem
        coords=[self.a,self.b]
        ways=[((1,2),{'maxspeed':'36'})]
        for j in range(120):
            coords.extend((xy(-500+5*j,700),xy(-498+5*j,700)))
            ways.append(((len(coords)-1,len(coords)),{'maxspeed':'30'}))
        pp=profiles(raw(coords,ways));cov=self.cov
        points=(self.a,self.b);modes=('taxi','taxi');foot=(1.,1.)
        radii=(5.,5.);cases=(points,(xy(-98),self.b))
        plan=plan_joint_domains(pp,cov,points,modes,foot,radii,radii,
              car_expanded_radii=radii,max_branches=9,factor_normal=True,
              _disable_floor_pruning=True)
        best=plan.best.lifted.result
        args=dict(profiles=pp,coverage=cov,points=points,modes=modes,walking_mps=foot,
                  accuracy=(2.,0.),selected_point=best.point,selected_seconds=best.travel_seconds,
                  normal_radii=radii,expanded_radii=radii,car_expanded_radii=radii,
                  clock=lambda:0.)
        edges=2*len(pp['walking'].graph.edges)+len(pp['car'].graph.edges)
        results=[];original=LocalProblem.solve
        def count(p,*args,**kw):
            r=original(p,*args,**kw);results.append(r.settled);return r
        with patch('tile_test.multimodal_joint_uncertainty.scenarios',return_value=cases), \
                patch('tile_test.multimodal_joint_uncertainty.native_hypothesis_times',return_value=[]):
            reference=estimate_joint(**args)
            self.assertEqual(reference['uncertainty_status'],'estimated')
            with patch('tile_test.multimodal_joint_uncertainty.SCENARIO_WORK_BUDGET',edges*2*len(cases)*2-1):
                old=estimate_joint(**args)
                self.assertEqual(old['uncertainty_status'],'graph_too_large')
                with patch.object(LocalProblem,'solve',count):
                    regional=estimate_joint(**dict(args,allow_checkpoint=True))
        self.assertEqual(regional['uncertainty_status'],'estimated')
        self.assertEqual(regional['uncertainty_work_accounting'],'settled_plus_attempt_setup')
        self.assertEqual(regional['uncertainty_reference_solves'],len(results))
        self.assertEqual(regional['uncertainty_work_units'],sum(results)+len(results)*max(1,edges*2//32))
        self.assertGreater(regional['uncertainty_reference_solves'],2)
        self.assertNotIn('uncertainty_fixed_source_cache_hits',regional)
        for key in ('sampled_earliest_seconds','sampled_latest_seconds',
                    'time_uncertainty_seconds','optimal_time_uncertainty_seconds',
                    'uncertainty_scenarios','uncertainty_reference_subsumed'):
            self.assertEqual(regional[key],reference[key],key)

    def test_regional_moving_checkpoint_replays_whole_joint_solves_before_center(self):
        from tile_test.multimodal_global import plan_joint_domains
        from tile_test.multimodal_adapters import LocalProblem
        from tile_test.multimodal_uncertainty import SensitivityBudgetExceeded
        coords=[self.a,self.b]
        ways=[((1,2),{'maxspeed':'36'})]
        for j in range(120):
            coords.extend((xy(-500+5*j,700),xy(-498+5*j,700)))
            ways.append(((len(coords)-1,len(coords)),{'maxspeed':'30'}))
        pp=profiles(raw(coords,ways));cov=self.cov
        points=(self.a,self.b);modes=('taxi','taxi');foot=(1.,1.)
        radii=(5.,5.);cases=(points,(xy(-98),self.b))
        plan=plan_joint_domains(pp,cov,points,modes,foot,radii,radii,
              car_expanded_radii=radii,max_branches=9,factor_normal=True,
              _disable_floor_pruning=True)
        best=plan.best.lifted.result
        args=dict(profiles=pp,coverage=cov,points=points,modes=modes,walking_mps=foot,
                  accuracy=(2.,0.),selected_point=best.point,selected_seconds=best.travel_seconds,
                  normal_radii=radii,expanded_radii=radii,car_expanded_radii=radii,
                  clock=lambda:0.,allow_checkpoint=True)
        edges=2*len(pp['walking'].graph.edges)+len(pp['car'].graph.edges)
        original=LocalProblem.solve;calls=[]
        def interrupt(p,*a,**kw):
            calls.append(p.sources)
            if len(calls)==2:raise SensitivityBudgetExceeded()
            return original(p,*a,**kw)
        with patch('tile_test.multimodal_joint_uncertainty.scenarios',return_value=cases), \
                patch('tile_test.multimodal_joint_uncertainty.native_hypothesis_times',return_value=[]), \
                patch('tile_test.multimodal_joint_uncertainty.SCENARIO_WORK_BUDGET',edges*2*len(cases)*2-1):
            with patch.object(LocalProblem,'solve',interrupt):
                first=estimate_joint(**args)
            self.assertEqual(first['uncertainty_status'],'time_limit')
            self.assertTrue(first['uncertainty_local_pending'])
            self.assertEqual(first['uncertainty_completed_unique_scenarios'],0)
            self.assertIsNone(first['time_uncertainty_seconds'])
            cp=first['_scenario_checkpoint']
            self.assertEqual(cp.moving_sample,points)
            self.assertEqual(len(cp.moving_rows),1)
            self.assertEqual(cp.moving_stalled_slices,1)
            with patch.object(LocalProblem,'solve',side_effect=SensitivityBudgetExceeded()):
                stalled=estimate_joint(**dict(args,checkpoint=cp))
            self.assertFalse(stalled.get('uncertainty_local_pending',False))
            self.assertIsNone(stalled['time_uncertainty_seconds'])
            final=estimate_joint(**dict(args,checkpoint=cp))
            reference=estimate_joint(**args)
        self.assertEqual(final['uncertainty_status'],'estimated')
        self.assertGreater(final['uncertainty_moving_cache_hits'],0)
        for key in ('sampled_earliest_seconds','sampled_latest_seconds',
                    'time_uncertainty_seconds','optimal_time_uncertainty_seconds',
                    'uncertainty_reference_subsumed','uncertainty_scenarios'):
            self.assertEqual(final[key],reference[key],key)

    def test_static_terminal_containment_matches_exhaustive_moving_reference(self):
        from tile_test.multimodal_global import plan_joint_domains
        # The grid fixture can select a terminal with several coincident
        # network identities. Sensitivity deliberately rejects ambiguity.
        # Use a single physical road with an unambiguous interior meeting.
        pp,cov=self.pp,self.cov
        points=(self.a,self.b);modes=('taxi','taxi')
        foot=(1.,1.);normal=expanded=(5.,5.)
        args=(pp,cov,points,modes,foot,normal,expanded)
        params=dict(car_expanded_radii=(5.,5.))
        plan=plan_joint_domains(*args,**params,max_branches=9,factor_normal=True,resume_token=object())
        best=plan.best.lifted.result
        params.update(clock=lambda:0.)
        input=(pp,cov,points,modes,foot,(0.,)*2,best.point,best.travel_seconds,normal,expanded)
        reference=estimate_joint(*input,**dict(params,_iter=iter_joint_recoveries))
        fast=estimate_joint(*input,**dict(params,center_plan=plan))
        self.assertEqual(reference['uncertainty_status'],'estimated')
        self.assertEqual(fast['uncertainty_status'],'estimated')
        self.assertTrue(fast['uncertainty_center_reused'])
        self.assertEqual(fast['uncertainty_reference_solves'],1)
        for key in ('sampled_earliest_seconds','sampled_latest_seconds',
                    'time_uncertainty_seconds','optimal_time_uncertainty_seconds'):
            self.assertEqual(fast[key],reference[key])

    def synthetic(self,positions,*,moving=False,missing=False,pending=False):
        calls=[]
        def iterate(profiles,coverage,points,modes,walking_mps,normal,expanded,**kw):
            calls.append(tuple(points))
            i=positions.index(tuple(points))
            # The faster branch changes under perturbation. For moving
            # meetings the selected-point winner is a different branch.
            rows=((20.,25.,30.),(25.,10.,15.)) if i==0 else ((30.,10.,50.),(12.,18.,22.))
            times,at=rows
            if moving and i==0:times=at=(20.,25.,30.)
            for j,row in enumerate(reference_configurations(modes)):
                if missing and j==2:continue
                result=NS(travel_seconds=times[j],point=self.b,routes=(1,))
                yield NS(reference_modes=row,feasible=True,
                    reference=NS(pending=pending and j==2,stage=5 if j==1 else 1,domain=None),
                    lifted=NS(result=result,problem=NS(cost=at[j])))
        return iterate,calls

    def test_fixed_winner_changes_and_range_is_not_native_delta(self):
        other=xy(-95)
        iterate,calls=self.synthetic(((self.a,),(other,)))
        with patch('tile_test.multimodal_joint_uncertainty.scenarios',return_value=((self.a,self.b),(other,self.b),(other,self.b))):
            r=estimate_joint(**dict(self.args,accuracy=(5.,0.),_iter=iterate))
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['sampled_earliest_seconds'],10.)
        self.assertEqual(r['sampled_latest_seconds'],20.)
        self.assertEqual(r['time_uncertainty_seconds'],10)
        self.assertEqual(r['uncertainty_scenarios'],3)
        self.assertEqual(len(calls),2)

    def test_moving_selected_point_and_reoptimized_cost_are_separate(self):
        other=xy(-95);positions=((self.a,self.b),(other,self.b))
        calls=[]
        def iterate(profiles,coverage,points,modes,*args,**kw):
            i=positions.index(tuple(points));calls.append(i)
            for j,row in enumerate(reference_configurations(modes)):
                optimal=((20.,22.,24.),(5.,10.,16.))[i][j]
                at=((20.,23.,26.),(30.,18.,25.))[i][j]
                yield NS(reference_modes=row,feasible=True,reference=NS(pending=False,stage=1,domain=None),
                    lifted=NS(result=NS(travel_seconds=optimal,point=self.b,routes=(1,)),problem=NS(cost=at)))
        args=dict(self.args,points=positions[0],modes=('taxi','car'),walking_mps=(1.,1.),
                  car_expanded_radii=(5.,5.),target_point=None,accuracy=(5.,0.),_iter=iterate)
        def local(problem,*args):
            return NS(solve=lambda *a,**kw:NS(routes=(1,),travel_seconds=problem.cost))
        with patch('tile_test.multimodal_joint_uncertainty.scenarios',return_value=positions),patch(
                'tile_test.multimodal_joint_uncertainty.exact_targets',return_value=((1,),(1,))),patch(
                'tile_test.multimodal_joint_uncertainty.at_exact_point',side_effect=local):
            r=estimate_joint(**args)
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['time_uncertainty_seconds'],2)
        self.assertEqual(r['optimal_time_uncertainty_seconds'],15)
        self.assertEqual(r['sampled_earliest_seconds'],18.)
        self.assertEqual(calls,[0,1])

    def test_static_checkpoint_resumes_only_completed_samples(self):
        other=xy(-95)
        iterate,calls=self.synthetic(((self.a,),(other,)))
        now=[0.];expire=[True]
        def bounded(*args,**kw):
            if tuple(args[2])==(other,) and expire[0]:
                now[0]=1.
                kw['cancel']()
            yield from iterate(*args,**kw)
        args=dict(self.args,accuracy=(5.,0.),clock=lambda:now[0],_iter=bounded,allow_checkpoint=True)
        with patch('tile_test.multimodal_joint_uncertainty.scenarios',return_value=((self.a,self.b),(other,self.b),(other,self.b))):
            first=estimate_joint(**args)
            self.assertEqual(first['uncertainty_status'],'time_limit')
            self.assertIsNone(first['time_uncertainty_seconds'])
            self.assertEqual(first['uncertainty_scenarios'],0)
            self.assertTrue(first['uncertainty_local_pending'])
            self.assertEqual(first['uncertainty_completed_unique_scenarios'],1)
            checkpoint=first['_scenario_checkpoint']
            self.assertEqual(calls,[(self.a,)])
            now[0]=0.;expire[0]=False
            with self.assertRaises(ValueError):
                estimate_joint(**dict(args,selected_seconds=21.,checkpoint=checkpoint))
            second=estimate_joint(**dict(args,checkpoint=checkpoint))
            self.assertEqual(calls,[(self.a,),(other,)])
            self.assertEqual(second['uncertainty_status'],'estimated')
            self.assertFalse(second['uncertainty_local_pending'])
            self.assertEqual(second['time_uncertainty_seconds'],10)
            self.assertEqual(second['uncertainty_scenarios'],3)
            self.assertNotIn('_scenario_checkpoint',second)
            # If no additional whole scenario fits, stop scheduling retries.
            expire[0]=True;now[0]=0.
            stalled=estimate_joint(**dict(args,checkpoint=checkpoint))
            self.assertEqual(stalled['uncertainty_status'],'time_limit')
            self.assertNotIn('_scenario_checkpoint',stalled)
            self.assertFalse(stalled.get('uncertainty_local_pending',False))
            self.assertIsNone(stalled['time_uncertainty_seconds'])

    def test_roundoff_does_not_invent_one_second_of_uncertainty(self):
        iterate,_=self.synthetic(((self.a,),))
        r=estimate_joint(**dict(self.args,selected_seconds=20.+1e-9,_iter=iterate))
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['time_uncertainty_seconds'],0)
        self.assertEqual(r['optimal_time_uncertainty_seconds'],0)

    def test_incomplete_branch_and_center_mismatch_never_publish_partial_range(self):
        for missing,pending,nominal in ((True,False,20.),(False,True,20.),(False,False,19.)):
            iterate,_=self.synthetic(((self.a,),),missing=missing,pending=pending)
            r=estimate_joint(**dict(self.args,selected_seconds=nominal,_iter=iterate))
            self.assertEqual(r['uncertainty_status'],'incomplete_scenarios')
            self.assertIsNone(r['time_uncertainty_seconds'])
            self.assertIsNone(r['sampled_latest_seconds'])
            self.assertEqual(r['uncertainty_scenarios'],0)

    def test_full_comparison_radius_required_and_deadline_discards_work(self):
        iterate,calls=self.synthetic(((self.a,),))
        r=estimate_joint(**dict(self.args,car_expanded_radii=(100000.,),_iter=iterate))
        self.assertEqual(r['uncertainty_status'],'incomplete_scenarios')
        self.assertEqual(calls,[])
        now=[0.]
        def expired(*args,**kw):
            now[0]=1.
            kw['cancel']()
            yield
        r=estimate_joint(**dict(self.args,clock=lambda:now[0],_iter=expired))
        self.assertEqual(r['uncertainty_status'],'time_limit')
        self.assertEqual(r['uncertainty_scenarios'],0)
        self.assertIsNone(r['time_uncertainty_seconds'])
        with self.assertRaises(SearchSuperseded):
            estimate_joint(**dict(self.args,cancel=lambda:True))


class FactoredSensitivityTests(unittest.TestCase):
    def test_complete_static_normal_center_reused_without_reference_solves(self):
        from test_normal_factoring import NormalFactoringTests
        from tile_test.multimodal_global import plan_joint_domains
        args,kw=NormalFactoringTests().fixture(3,True)
        pp,cov,points,modes,foot,normal,expanded=args
        kw=dict(kw,traffic_sources=(),physical_geometry=False)
        plan=plan_joint_domains(*args,**kw,max_branches=27,factor_normal=True,resume_token=object())
        self.assertFalse(plan.deferred)
        self.assertEqual(set(plan.pruned),set(plan.normal_subsumed))
        best=plan.best.lifted.result
        params=dict(car_expanded_radii=kw['car_expanded_radii'],target_point=kw['target_point'],
                    clock=lambda:0.,center_plan=plan)
        inputs=(pp,cov,points,modes,foot,(0.,)*4,best.point,best.travel_seconds,normal,expanded)
        with patch('tile_test.multimodal_joint_uncertainty.plan_joint_domains',
                   side_effect=AssertionError('unexpected nominal reference solve')):
            result=estimate_joint(*inputs,**params)
        self.assertEqual(result['uncertainty_status'],'estimated')
        self.assertTrue(result['uncertainty_center_reused'])
        self.assertEqual(result['uncertainty_reference_solves'],0)
        self.assertEqual(result['time_uncertainty_seconds'],0)
        # A stale input signature cannot authorize reuse.
        from dataclasses import replace
        invalid=replace(plan,deferred=(plan.configurations[-1],))
        reference=estimate_joint(*inputs,**dict(params,center_plan=invalid))
        self.assertFalse(reference.get('uncertainty_center_reused',False))
        self.assertEqual(reference['time_uncertainty_seconds'],result['time_uncertainty_seconds'])

    def test_regional_static_fixed_work_uses_settled_states_not_whole_graph(self):
        JointSensitivityTests.setup_model(self)
        # A short local solution plus many irrelevant disconnected roads.
        # Artificially lower the work budget to exercise the regional path
        # without requiring a slow, large graph in every unit test.
        coords=[self.a,self.b]
        ways=[((1,2),{'maxspeed':'36'})]
        for j in range(120):
            coords.extend((xy(-500+5*j,700),xy(-498+5*j,700)))
            ways.append(((len(coords)-1,len(coords)),{'maxspeed':'30'}))
        pp=profiles(raw(coords,ways))
        edges=2*len(pp['walking'].graph.edges)+len(pp['car'].graph.edges)
        args=dict(self.args,profiles=pp,allow_checkpoint=True)
        reference=estimate_joint(**args)
        self.assertEqual(reference['uncertainty_status'],'estimated')
        with patch('tile_test.multimodal_joint_uncertainty.SCENARIO_WORK_BUDGET',edges-1):
            legacy=estimate_joint(**dict(args,allow_checkpoint=False))
            self.assertEqual(legacy['uncertainty_status'],'graph_too_large')
            measured=estimate_joint(**args)
        self.assertEqual(measured['uncertainty_status'],'estimated')
        self.assertEqual(measured['uncertainty_work_accounting'],'settled_plus_attempt_setup')
        self.assertLess(measured['uncertainty_work_units'],edges)
        for key in ('sampled_earliest_seconds','sampled_latest_seconds',
                    'time_uncertainty_seconds','optimal_time_uncertainty_seconds'):
            self.assertEqual(measured[key],reference[key])
        self.assertEqual(measured['uncertainty_scenarios'],reference['uncertainty_scenarios'])

    def test_regional_actual_work_exhaustion_publishes_no_partial_range(self):
        JointSensitivityTests.setup_model(self)
        from tile_test.multimodal_joint_recovery import iter_joint_recoveries
        from tile_test.multimodal_adapters import LocalProblem
        from dataclasses import replace
        original=LocalProblem.solve
        def costly(p,*args,**kwargs):
            return replace(original(p,*args,**kwargs),settled=100000)
        with patch.object(LocalProblem,'solve',costly), \
                patch('tile_test.multimodal_joint_uncertainty.SCENARIO_WORK_BUDGET',2):
            r=estimate_joint(**dict(self.args,allow_checkpoint=True))
        self.assertEqual(r['uncertainty_status'],'graph_too_large')
        self.assertEqual(r['uncertainty_scenarios'],0)
        self.assertIsNone(r['time_uncertainty_seconds'])
        self.assertNotIn('_scenario_checkpoint',r)

    def test_regional_source_reuse_matches_full_joint_scenario_results(self):
        from tile_test.multimodal_global import plan_joint_domains
        a,goal,b=xy(-100),xy(0),xy(100)
        coords=[a,goal,b]
        ways=[((1,2,3),{'maxspeed':'36'})]
        for j in range(120):
            coords.extend((xy(-500+5*j,700),xy(-498+5*j,700)))
            ways.append(((len(coords)-1,len(coords)),{'maxspeed':'30'}))
        pp=profiles(raw(coords,ways))
        cov=TileCoverage(frozenset({KEY}))
        points=(a,b);modes=('taxi','taxi');foot=(1.,1.)
        radii=(5.,5.,5.);car_radii=(5.,5.)
        plan=plan_joint_domains(pp,cov,points,modes,foot,radii,radii,
              car_expanded_radii=car_radii,target_point=goal,max_branches=9,
              factor_normal=True,_disable_floor_pruning=True)
        nominal=plan.best.lifted.result.travel_seconds
        args=dict(profiles=pp,coverage=cov,points=points,modes=modes,walking_mps=foot,
                  accuracy=(2.,2.,0.),selected_point=goal,selected_seconds=nominal,
                  normal_radii=radii,expanded_radii=radii,car_expanded_radii=car_radii,
                  target_point=goal,clock=lambda:0.)
        cases=((a,b,goal),(xy(-98),b,goal),(a,xy(98),goal))
        edges=2*len(pp['walking'].graph.edges)+len(pp['car'].graph.edges)
        with patch('tile_test.multimodal_joint_uncertainty.scenarios',return_value=cases):
            reference=estimate_joint(**args)
            self.assertEqual(reference['uncertainty_status'],'estimated')
            with patch('tile_test.multimodal_joint_uncertainty.SCENARIO_WORK_BUDGET',edges*2*len(cases)-1):
                measured=estimate_joint(**dict(args,allow_checkpoint=True))
        self.assertEqual(measured['uncertainty_status'],'estimated')
        self.assertEqual(measured['uncertainty_work_accounting'],'settled_plus_attempt_setup')
        self.assertGreater(measured['uncertainty_fixed_source_cache_hits'],0)
        for key in ('sampled_earliest_seconds','sampled_latest_seconds',
                    'time_uncertainty_seconds','optimal_time_uncertainty_seconds',
                    'uncertainty_scenarios','uncertainty_reference_configurations',
                    'uncertainty_recovered_scenarios'):
            self.assertEqual(measured[key],reference[key],key)

    def test_regional_checkpoint_can_retain_complete_source_before_center_finishes(self):
        from tile_test.multimodal_global import plan_joint_domains
        from tile_test.multimodal_split import SplitTopology
        from tile_test.multimodal_uncertainty import SensitivityBudgetExceeded
        a,goal,b=xy(-100),xy(0),xy(100)
        coords=[a,goal,b]
        ways=[((1,2,3),{'maxspeed':'36'})]
        for j in range(120):
            coords.extend((xy(-500+5*j,700),xy(-498+5*j,700)))
            ways.append(((len(coords)-1,len(coords)),{'maxspeed':'30'}))
        pp=profiles(raw(coords,ways));cov=TileCoverage(frozenset({KEY}))
        points=(a,b);modes=('taxi','taxi');foot=(1.,1.)
        radii=(5.,5.,5.);car_radii=(5.,5.)
        plan=plan_joint_domains(pp,cov,points,modes,foot,radii,radii,
              car_expanded_radii=car_radii,target_point=goal,max_branches=9,
              factor_normal=True,_disable_floor_pruning=True)
        args=dict(profiles=pp,coverage=cov,points=points,modes=modes,walking_mps=foot,
                  accuracy=(2.,2.,0.),selected_point=goal,selected_seconds=plan.best.lifted.result.travel_seconds,
                  normal_radii=radii,expanded_radii=radii,car_expanded_radii=car_radii,
                  target_point=goal,clock=lambda:0.,allow_checkpoint=True)
        cases=((a,b,goal),(xy(-98),b,goal),(a,xy(98),goal))
        edges=2*len(pp['walking'].graph.edges)+len(pp['car'].graph.edges)
        original=SplitTopology.solve;calls=[]
        def interrupt(topo,sources,**kw):
            calls.append(tuple(sources))
            if len(calls)==2:raise SensitivityBudgetExceeded()
            return original(topo,sources,**kw)
        with patch('tile_test.multimodal_joint_uncertainty.scenarios',return_value=cases), \
                patch('tile_test.multimodal_joint_uncertainty.SCENARIO_WORK_BUDGET',edges*2*len(cases)-1):
            with patch.object(SplitTopology,'solve',interrupt):
                first=estimate_joint(**args)
            self.assertEqual(first['uncertainty_status'],'time_limit')
            self.assertTrue(first['uncertainty_local_pending'])
            self.assertEqual(first['uncertainty_completed_unique_scenarios'],0)
            self.assertIsNone(first['time_uncertainty_seconds'])
            cp=first['_scenario_checkpoint']
            self.assertEqual(cp.fixed_source_stalled_slices,1)
            self.assertEqual(len(cp.fixed_source_rows),1)
            with patch.object(SplitTopology,'solve',side_effect=SensitivityBudgetExceeded()):
                stalled=estimate_joint(**dict(args,checkpoint=cp))
            self.assertFalse(stalled.get('uncertainty_local_pending',False))
            self.assertIsNone(stalled['time_uncertainty_seconds'])
            final=estimate_joint(**dict(args,checkpoint=cp))
            reference=estimate_joint(**args)
        self.assertEqual(final['uncertainty_status'],'estimated')
        self.assertGreater(final['uncertainty_fixed_source_cache_hits'],0)
        self.assertEqual(final['time_uncertainty_seconds'],reference['time_uncertainty_seconds'])
        self.assertEqual(final['sampled_latest_seconds'],reference['sampled_latest_seconds'])

    def test_fixed_four_participants_fit_actual_solve_budget(self):
        from test_normal_factoring import NormalFactoringTests
        from tile_test.multimodal_global import plan_joint_domains
        args,kw=NormalFactoringTests().fixture(3,True)
        pp,cov,points,modes,foot,normal,expanded=args
        full=plan_joint_domains(*args,**kw,max_branches=27)
        best=full.best.lifted.result
        edges=2*len(pp['walking'].graph.edges)+len(pp['car'].graph.edges)
        params=dict(car_expanded_radii=kw['car_expanded_radii'],target_point=kw['target_point'],
                    clock=lambda:0.)
        input=(pp,cov,points,modes,foot,(0.,)*4,best.point,best.travel_seconds,normal,expanded)
        # Much smaller than the former 27 * 4 preflight, but enough
        # for the actual three normal reference domains and lift solves.
        with patch('tile_test.multimodal_joint_uncertainty.SCENARIO_WORK_BUDGET',edges*len(points)*12):
            r=estimate_joint(*input,**params)
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['time_uncertainty_seconds'],0)
        self.assertEqual(r['uncertainty_reference_configurations'],27)
        self.assertEqual(r['uncertainty_reference_subsumed'],24)
        self.assertLessEqual(r['uncertainty_reference_solves'],5)
        self.assertLessEqual(r['uncertainty_work_units'],edges*len(points)*12)
        with patch('tile_test.multimodal_joint_uncertainty.SCENARIO_WORK_BUDGET',edges*len(points)*2):
            limited=estimate_joint(*input,**params)
        self.assertEqual(limited['uncertainty_status'],'graph_too_large')
        self.assertIsNone(limited['time_uncertainty_seconds'])
        self.assertEqual(limited['uncertainty_reference_solves'],2)
        self.assertEqual(limited['uncertainty_scenarios'],0)


class FrozenTrafficSensitivityTests(unittest.TestCase):
    def setUp(self):
        JointSensitivityTests.setup_model(self)

    def evidence(self,obs):
        from tile_test.traffic.multimodal import TrafficResult,upper_model
        from tile_test.driving import CostOverlay
        from tile_test.traffic.lazy import Run
        from tile_test.multimodal_global import BranchTraffic
        from tile_test.traffic.scenario import capture_scenario_traffic
        from tile_test.tile_grid import xyz
        car=self.pp['car']
        overlay,allowed,stops=upper_model(car,obs,{})
        nominal=CostOverlay(car,{k:o.estimate for k,o in obs.items()})
        tile=xyz(self.a)
        run=Run.start()
        run.snapshot['vector',tile]=NS(expires=100.)
        tr=TrafficResult(None,None,None,None,nominal,overlay,allowed,stops,'test',(),
                         observations=obs,vector_tiles=frozenset({tile}))
        rows=(BranchTraffic(None,tr,(),(),1),BranchTraffic(None,tr,(),(),1))
        return capture_scenario_traffic(car,rows,run),rows,run

    def test_real_congestion_and_unknown_evidence_keep_walking_reference(self):
        from tile_test.traffic.matching import Observation
        from tile_test.multimodal_joint_uncertainty import TRAFFIC_METHOD,TRAFFIC_SCOPE
        branches=tuple(iter_joint_recoveries(self.pp,self.cov,(self.a,),('taxi',),(1.,),
                    (5.,5.),(5.,5.),car_expanded_radii=(5.,),target_point=self.b,traffic_sources=(0,)))
        static=min(b.lifted.result.travel_seconds for b in branches if b.feasible)
        for obs in ({(0,d):Observation(3000.,3000.,3000.,'vector') for d in (True,False)},{}):
            with self.subTest(obs=bool(obs)):
                evidence,_,_=self.evidence(obs)
                model=evidence.prepare()
                routes=[model.solve(self.pp,b.lifted.problem) for b in branches if b.feasible]
                nominal=min(r.travel_seconds for r in routes if r.routes)
                self.assertGreater(nominal,static)
                self.assertAlmostEqual(nominal,200.,delta=.1)
                r=estimate_joint(**dict(self.args,selected_seconds=nominal,
                                         traffic_sources=(0,),traffic_evidence=evidence))
                self.assertEqual(r['uncertainty_status'],'estimated')
                self.assertEqual(r['uncertainty_method'],TRAFFIC_METHOD)
                self.assertEqual(r['uncertainty_scope'],TRAFFIC_SCOPE)
                self.assertEqual(r['time_uncertainty_seconds'],0)

    def test_no_verified_car_scenario_means_no_numeric_range(self):
        evidence,_,_=self.evidence({})
        r=estimate_joint(**dict(self.args,modes=('car',),traffic_sources=(0,),traffic_evidence=evidence))
        self.assertEqual(r['uncertainty_status'],'incomplete_scenarios')
        self.assertIsNone(r['time_uncertainty_seconds'])

    def test_capture_is_lazy_and_rejects_replaced_or_inconsistent_evidence(self):
        from dataclasses import replace
        from tile_test.traffic.scenario import capture_scenario_traffic
        from tile_test.traffic.matching import Observation
        obs={(0,True):Observation(100.,100.,100.,'vector')}
        evidence,rows,run=self.evidence(obs)
        with patch('tile_test.traffic.scenario.lower_model',side_effect=AssertionError('capture must not prepare')):
            fresh=capture_scenario_traffic(self.pp['car'],rows,run)
            self.assertTrue(fresh.matches(run))
            self.assertIsNone(fresh.rows[0].branch)
            self.assertIsNone(fresh.rows[0].traffic.upper)
        inconsistent=capture_scenario_traffic(self.pp['car'],(rows[0],
                     replace(rows[1],traffic=replace(rows[1].traffic,allowed=frozenset()))),run)
        self.assertIsNone(inconsistent.prepare())
        self.assertIsNone(capture_scenario_traffic(self.pp['car'],(rows[0],
                          replace(rows[1],snapshot=2)),run).prepare())
        key=next(iter(run.snapshot))
        run.snapshot[key]=NS(expires=100.)
        self.assertFalse(evidence.matches(run))
        self.assertIsNone(evidence.prepare())
