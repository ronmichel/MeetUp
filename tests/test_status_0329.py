"""Model proof and live traffic uncertainty must not contradict each other."""
import math
import unittest
import test_tiles as fixtures
from test_result_publication import example


class StatusTests(unittest.TestCase):
    def setUp(self):
        self.publish=fixtures.get_coordinator().publication_data
        self.proof=dict(traffic_status='vector_model',traffic_model_within_tolerance=True,
                        traffic_joint_model_within_tolerance=True,traffic_joint_lower_seconds=115.,
                        traffic_incumbent_seconds=120.,optimization_tolerance_seconds=10.,
                        traffic_verified=False,traffic_estimated=True,lower_bound_seconds=50.,
                        upper_bound_seconds=120.,optimality_gap_seconds=70.)

    def test_joint_certificate_sets_status_and_same_bounds(self):
        raw=example(**self.proof)
        out=self.publish(raw)
        self.assertEqual(out['status'],'within_tolerance')
        self.assertEqual(out['model_status'],'within_tolerance')
        self.assertTrue(out['within_tolerance']);self.assertTrue(out['boundary_checked'])
        self.assertEqual(out['traffic_model_gap_seconds'],5.)
        self.assertFalse(out['estimate']);self.assertFalse(out['traffic_estimated'])
        self.assertTrue(out['traffic_live_estimate']);self.assertFalse(out['traffic_verified'])
        self.assertEqual((out['lower_bound_seconds'],out['upper_bound_seconds'],out['optimality_gap_seconds']),(115.,120.,5.))
        self.assertEqual(out['lower_bound_minutes'],1.9166)
        self.assertEqual(raw['status'],'provisional');self.assertEqual(raw['lower_bound_seconds'],50.)
        exact=self.publish(example(**{**self.proof,'traffic_joint_lower_seconds':120.}))
        self.assertEqual(exact['status'],'optimal_model')

    def test_bad_or_stale_certificate_never_promotes(self):
        for changes in ({'traffic_joint_model_within_tolerance':False}, {'traffic_model_within_tolerance':False},
                        {'traffic_joint_lower_seconds':100.}, {'traffic_joint_lower_seconds':121.},
                        {'traffic_joint_lower_seconds':None}, {'traffic_incumbent_seconds':math.inf},
                        {'traffic_snap_relaxed':True}, {'traffic_static_map_pending':True},
                        {'tile_car_conflicts':1}, {'traffic_snapshot_expired':True},
                        {'gps_snapshot_superseded':True}, {'traffic_reason':'osm_first'}):
            with self.subTest(changes=changes):
                out=self.publish(example(**{**self.proof,**changes}))
                self.assertNotIn(out['status'],('within_tolerance','optimal_model'))
                self.assertFalse(out['within_tolerance']);self.assertTrue(out['estimate'])
                self.assertEqual(out['model_status'],'estimate')

    def test_missing_key_result_is_an_uncertified_estimate(self):
        out=self.publish(example(**{**self.proof,'traffic_status':'unavailable','traffic_reason':'no_api_key'}))
        self.assertEqual(out['status'],'traffic_data_incomplete')
        self.assertEqual(out['traffic_action_status'],'traffic_api_key_missing')
        self.assertTrue(out['route_available']);self.assertTrue(out['estimate'])
        self.assertFalse(out['traffic_model_within_tolerance'])

    def test_pinned_ttl_and_raster_nominal_do_not_replace_upper(self):
        raw=example(**{**self.proof,'traffic_status':'green_interval_model','traffic_refresh_due':True,
                      'traffic_green_upper_seconds':120.,'traffic_joint_lower_seconds':112.,
                      'travel_seconds':110.,'individual_seconds':[110.,90.]})
        out=self.publish(raw)
        self.assertEqual(out['status'],'within_tolerance')
        self.assertEqual(out['travel_seconds'],110.)
        self.assertEqual(out['upper_bound_seconds'],120.)
        self.assertEqual(out['optimality_gap_seconds'],8.)

    def test_static_model_and_actionable_status_are_separate(self):
        static=example(traffic_enabled=[False,False],status='within_tolerance',within_tolerance=True)
        out=self.publish(static)
        self.assertEqual(out['model_status'],'within_tolerance');self.assertFalse(out['estimate'])
        out=self.publish(example(traffic_enabled=[False,False],search_pending=True,reason='Overpass cooldown active',overpass_block_reason='cooldown'))
        self.assertEqual(out['status'],'waiting_for_overpass');self.assertEqual(out['model_status'],'estimate')
        self.assertTrue(out['estimate']);self.assertFalse(out['within_tolerance'])
        out=self.publish(example(traffic_enabled=[False,False]))
        self.assertEqual(out['status'],'estimate')
