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
