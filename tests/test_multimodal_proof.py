"""AP13.4a: a certificate must have same-scope endpoints."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import test_tiles
from tile_test.multimodal import Layer,Segment,Attachment,Source,Route,LocalResult
from tile_test.multimodal_proof import bound_pair,proof_metadata,preserve_proof_publication,stable_pbf_walking_witness
from tile_test.presentation import publication_data,apply_green_eta


class ProofTests(unittest.TestCase):
    def metadata(self,**kw):
        args=dict(global_lower=4.,loaded_lower=9.,source_lower=9.5,seconds=10.,
                  verified=True,source_stable=False,source_reason='vehicle_or_mixed_recovery_unproved',tolerance=1.)
        args.update(kw)
        return proof_metadata(**args)

    def test_scopes_and_missing_upper(self):
        for verified in (False,True):
            for stable in (False,True):
                d=self.metadata(verified=verified,source_stable=stable)
                self.assertEqual(d['multimodal_loaded_continuous_within_tolerance'],verified)
                self.assertEqual(d['multimodal_pbf_source_within_tolerance'],verified and stable)
                self.assertEqual(d['multimodal_pbf_source_gap_seconds'],.5 if verified and stable else None)
                self.assertIsNone(d['multimodal_global_upper_seconds'])
                self.assertIsNone(d['multimodal_global_gap_seconds'])
                self.assertFalse(d['multimodal_global_within_tolerance'])

    def test_bad_pair_cannot_certify_by_clamping(self):
        for lower in (11.,float('inf'),float('nan'),-1.):
            p=bound_pair(lower,10.,10.)
            self.assertIsNone(p.lower)
            self.assertIsNone(p.gap)
            self.assertFalse(p.within)
        self.assertFalse(bound_pair(9.,None,2.).within)

    def test_unverified_eta_not_an_upper_at_any_publication_stage(self):
        r=dict(self.metadata(verified=False),multimodal_joint_domain=True,
               multimodal_global_lower_seconds=4.,travel_seconds=10.,
               upper_bound_seconds=10.,lower_bound_seconds=8.,optimality_gap_seconds=2.,
               individual_seconds=[10.,7.],status='optimal_model',within_tolerance=True,
               traffic_enabled=[False,False])
        d=dict(r)
        preserve_proof_publication(d,r)
        self.assertIsNone(d['upper_bound_seconds'])
        self.assertIsNone(d['optimality_gap_seconds'])
        self.assertEqual(d['lower_bound_seconds'],4.)
        self.assertFalse(d['within_tolerance'])
        r.update(traffic_green_nominal_individual_seconds=[7.,5.],
                 traffic_green_upper_individual_seconds=[12.,8.])
        apply_green_eta(d,r,NS(expand=list))
        self.assertEqual(d['travel_seconds'],7.)
        self.assertIsNone(d['upper_bound_seconds'])
        out=publication_data(r)
        self.assertIsNone(out['upper_bound_seconds'])
        self.assertIsNone(out['optimality_gap_seconds'])
        self.assertIsNone(out['upper_bound_minutes'])
        self.assertFalse(out['within_tolerance'])
        self.assertNotEqual(out['status'],'optimal_model')

    def test_verified_upper_survives_nominal_green_eta_and_rounding(self):
        r=dict(self.metadata(source_stable=True,seconds=10.0009,loaded_lower=9.0009,source_lower=9.5009),
               multimodal_joint_domain=True,multimodal_global_lower_seconds=4.0009,
               travel_seconds=10.0009,individual_seconds=[10.0009,8.],status='provisional',
               traffic_enabled=[False,False],traffic_green_nominal_individual_seconds=[7.,5.],
               traffic_green_upper_individual_seconds=[12.,8.])
        d=dict(r)
        apply_green_eta(d,r,NS(expand=list))
        self.assertEqual(d['travel_seconds'],7.)
        self.assertEqual(d['upper_bound_seconds'],10.0009)
        self.assertEqual(d['lower_bound_seconds'],4.0009)
        out=publication_data(d)
        self.assertEqual(out['upper_bound_seconds'],10.001)
        self.assertEqual(out['multimodal_pbf_source_lower_seconds'],9.5)
        self.assertEqual(out['multimodal_pbf_source_upper_seconds'],10.001)
        self.assertEqual(out['multimodal_pbf_source_gap_seconds'],.5)
        self.assertTrue(out['multimodal_pbf_source_within_tolerance'])
        self.assertFalse(out['within_tolerance'])

    def test_stale_witness_revokes_every_upper_certificate(self):
        r=dict(self.metadata(source_stable=True),multimodal_joint_domain=True,
               multimodal_global_lower_seconds=4.,travel_seconds=10.,
               individual_seconds=[10.,8.],status='provisional',traffic_enabled=[False,False])
        for flag in ('gps_snapshot_superseded','traffic_snapshot_expired','mode_change_pending','tile_conflicts'):
            with self.subTest(flag=flag):
                out=publication_data(dict(r,**{flag:True}))
                self.assertFalse(out['multimodal_route_verified'])
                self.assertFalse(out['multimodal_pbf_source_recovery_stable'])
                self.assertFalse(out['multimodal_pbf_source_within_tolerance'])
                self.assertIsNone(out['multimodal_pbf_source_upper_seconds'])
                self.assertIsNone(out['multimodal_loaded_continuous_upper_seconds'])
                self.assertIsNone(out['upper_bound_seconds'])


class SourceWitnessTests(unittest.TestCase):
    def fixture(self):
        graph=NS(edges=(NS(u=1,v=2),NS(u=1,v=3),NS(u=4,v=5)),connector_guard=NS(complete=True))
        pp={'walking':NS(graph=graph)}
        a=Attachment(0,0.,0.)
        source=Source('walking',1.,(a,))
        route=Route(10.,a,(Segment(Layer.WALK_ACCESS,0,True,0.,.5),))
        result=LocalResult((48.,11.),(route,),1,())
        problem=NS(sources=(source,),origins=((48.,11.),),target_point=None,target_attachments=None)
        branch=NS(reference_modes=('walking',),reference=NS(stage=1,pending=False,recovered=(),feasible=True,problem=problem,radii=(5.,)))
        return pp,branch,problem,result,NS(root_edges_covered=True)

    def test_unique_and_equivalent_positive_junction(self):
        for near in (((0,0.,0.),),((0,0.,0.),(1,0.,0.))):
            with patch('tile_test.multimodal_proof.radius_snaps',return_value=near):
                self.assertEqual(stable_pbf_walking_witness(*self.fixture(),verified=True),(True,'normal_walking_witness'))

    def test_distinct_near_tie_remains_unproved(self):
        with patch('tile_test.multimodal_proof.radius_snaps',return_value=((0,0.,0.),(2,0.,.005))):
            self.assertEqual(stable_pbf_walking_witness(*self.fixture(),verified=True),(False,'ambiguous_walking_projection'))

    def test_remote_main_component_and_recovery_cannot_be_assumed(self):
        pp,b,p,r,s=self.fixture()
        b.reference_modes=('car',)
        self.assertEqual(stable_pbf_walking_witness(pp,b,p,r,s,verified=True),(False,'vehicle_or_mixed_recovery_unproved'))
        b.reference_modes=('walking',);b.reference.stage=5
        self.assertEqual(stable_pbf_walking_witness(pp,b,p,r,s,verified=True),(False,'conditional_recovery_unproved'))
        b.reference.stage=1;s.root_edges_covered=False
        self.assertEqual(stable_pbf_walking_witness(pp,b,p,r,s,verified=True),(False,'source_root_coverage_unproved'))
        self.assertEqual(stable_pbf_walking_witness(pp,b,p,r,s,verified=False),(False,'unverified_route'))

    def test_native_taxi_tie_can_use_same_stable_walking_root(self):
        from dataclasses import replace
        pp,b,p,r,s=self.fixture()
        lifted=NS(**vars(p));lifted.sources=(replace(p.sources[0],mode='taxi'),)
        with patch('tile_test.multimodal_proof.radius_snaps',return_value=((0,0.,0.),)):
            self.assertEqual(stable_pbf_walking_witness(pp,b,lifted,r,s,verified=True),(True,'normal_walking_witness'))
            lifted.sources=(replace(p.sources[0],mode='taxi',walking_mps=2.),)
            self.assertEqual(stable_pbf_walking_witness(pp,b,lifted,r,s,verified=True),(False,'changed_walking_attachment'))
