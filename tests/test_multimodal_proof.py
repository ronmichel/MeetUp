"""AP13.4a: a certificate must have same-scope endpoints."""
import unittest
from types import SimpleNamespace as NS

import test_tiles
from tile_test.multimodal_proof import bound_pair,proof_metadata,preserve_proof_publication
from tile_test.presentation import publication_data,apply_green_eta


class ProofTests(unittest.TestCase):
    def metadata(self,**kw):
        args=dict(global_lower=4.,loaded_lower=9.,seconds=10.,verified=True,tolerance=1.)
        args.update(kw)
        return proof_metadata(**args)

    def test_scopes_and_missing_upper(self):
        for verified in (False,True):
            d=self.metadata(verified=verified)
            self.assertEqual(d['multimodal_loaded_continuous_within_tolerance'],verified)
            self.assertEqual(d['multimodal_loaded_continuous_gap_seconds'],1. if verified else None)
            self.assertIsNone(d['multimodal_global_upper_seconds'])
            self.assertIsNone(d['multimodal_global_gap_seconds'])
            self.assertFalse(d['multimodal_global_within_tolerance'])
            self.assertFalse(any(k.startswith('multimodal_pbf_source') for k in d))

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
        r=dict(self.metadata(seconds=10.0009,loaded_lower=9.0009),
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
        self.assertEqual(out['multimodal_loaded_continuous_lower_seconds'],9.)
        self.assertEqual(out['multimodal_loaded_continuous_upper_seconds'],10.001)
        self.assertEqual(out['multimodal_loaded_continuous_gap_seconds'],1.)
        self.assertTrue(out['multimodal_loaded_continuous_within_tolerance'])
        self.assertFalse(out['within_tolerance'])

    def test_stale_witness_revokes_every_upper_certificate(self):
        r=dict(self.metadata(),multimodal_joint_domain=True,
               multimodal_global_lower_seconds=4.,travel_seconds=10.,
               individual_seconds=[10.,8.],status='provisional',traffic_enabled=[False,False])
        for flag in ('gps_snapshot_superseded','traffic_snapshot_expired','mode_change_pending','tile_conflicts'):
            with self.subTest(flag=flag):
                out=publication_data(dict(r,**{flag:True}))
                self.assertFalse(out['multimodal_route_verified'])
                self.assertFalse(out['multimodal_loaded_continuous_within_tolerance'])
                self.assertIsNone(out['multimodal_global_upper_seconds'])
                self.assertIsNone(out['multimodal_loaded_continuous_upper_seconds'])
                self.assertIsNone(out['upper_bound_seconds'])

    def test_stale_joint_sensitivity_is_revoked_alongside_witness(self):
        for method in ('gps_joint_static_scenarios','gps_joint_verified_traffic_scenarios'):
            r=dict(self.metadata(),multimodal_joint_domain=True,
                   multimodal_global_lower_seconds=4.,travel_seconds=10.,
                   individual_seconds=[10.,8.],status='provisional',traffic_enabled=[False,False],
                   uncertainty_method=method,uncertainty_status='estimated',meeting_accuracy_m=5,
                   time_uncertainty_seconds=2,optimal_time_uncertainty_seconds=3,
                   sampled_earliest_seconds=8.,sampled_latest_seconds=12.,
                   uncertainty_scenarios=32,uncertainty_unique_scenarios=4)
            self.assertEqual(publication_data(r)['time_uncertainty_seconds'],2)
            for flag in ('gps_snapshot_superseded','traffic_snapshot_expired','mode_change_pending','tile_conflicts'):
                out=publication_data(dict(r,**{flag:True}))
                self.assertEqual(out['uncertainty_status'],'incomplete_scenarios')
                for k in ('meeting_accuracy_m','time_uncertainty_seconds','optimal_time_uncertainty_seconds',
                          'sampled_earliest_seconds','sampled_latest_seconds'):
                    self.assertIsNone(out[k])
                self.assertEqual(out['uncertainty_scenarios'],0)
                self.assertEqual(out['uncertainty_unique_scenarios'],0)
