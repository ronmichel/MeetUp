"""Regression tests for the five residual v0.3.37 audit findings."""
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch,AsyncMock

import test_tiles as fixtures
from test_local_snap_recovery import KEY,COVER,xy
from test_car_profile import raw,CAR_CAP_KMH
from test_mode_switches import init_modes
from tile_test.routing import from_osm
from tile_test.driving import driving_profile,walking_profile,solve_profiles
from tile_test.snap_recovery import walking_start_recovery
from tile_test.traffic.lazy import Run


class RecoveryAudit(unittest.IsolatedAsyncioTestCase):
    async def test_normal_walking_recovery_precedes_wider_car_or_zone(self):
        pts=[xy(-300),xy(0),xy(300),xy(-8,25),xy(8,25)]
        data=raw(pts,[((1,2,3),{}),((4,5),{'highway':'footway'})])
        for zone in (False,True):
            with self.subTest(zone=zone),tempfile.TemporaryDirectory() as td:
                c,_=fixtures.CoordinatorTests().make(td,limit=1000)
                init_modes(c,3 if zone else 2)
                c.trackers=['person.driver','person.walker']+(['zone.target'] if zone else [])
                c.car_modes=[True,False]+([False] if zone else [])
                c.stationary_modes=[False,False]+([True] if zone else [])
                c.mixed_routing_modes=[True,False]+([False] if zone else [])
                c.gps_accuracy=[10.,5.]+([0.] if zone else [])
                c.settings['optimization_tolerance']=0
                await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
                points=[pts[0],xy(0,25)]+([pts[2]] if zone else [])
                # Historical regression exercises the legacy connector model.
                with patch.object(c,'layered_taxi',return_value=False), \
                     patch('tile_test.coordinator.solve_profiles',wraps=solve_profiles) as solve:
                    result,checked=await c.run_solver(points)
                self.assertTrue(checked)
                self.assertTrue(result['walking_snap_recovered'])
                self.assertEqual(result['snap_recovery_stage'],2)
                self.assertFalse(result['snap_recovery_expanded'])
                self.assertFalse(result['snap_recovery_uncertain'])
                self.assertEqual(len(solve.call_args_list),2)
                self.assertTrue(all(not call.kwargs['recover_car_start'] for call in solve.call_args_list))
                self.assertAlmostEqual(result['snap_m'][1],25.,places=3)

    async def test_wider_recovery_remains_available_after_normal_failure(self):
        pts=[xy(-300),xy(0),xy(300),xy(-8,25),xy(8,25)]
        data=raw(pts,[((1,2,3),{}),((4,5),{'highway':'footway'})])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.driver','person.walker']
            c.car_modes=[True,False];c.mixed_routing_modes=[True,False]
            c.gps_accuracy=[80.,5.]
            c.settings['optimization_tolerance']=0
            await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
            with patch.object(c,'layered_taxi',return_value=False):
                result,checked=await c.run_solver([xy(-300,-120),xy(0,25)])
            self.assertTrue(checked)
            self.assertTrue(result['walking_snap_recovered'])
            self.assertEqual(result['snap_recovery_stage'],5)
            self.assertTrue(result['snap_recovery_uncertain'])
            self.assertAlmostEqual(result['snap_m'][0],120.,places=2)

    def test_one_way_walking_component_reaches_only_upstream_car_stop(self):
        pts=[xy(-300),xy(0),xy(80)]
        data=raw(pts,[((1,2),{}),((2,3),{'highway':'footway','oneway:foot':'yes'})])
        pp={'walking':walking_profile(from_osm(data)),'car':driving_profile(data)}
        points=[xy(50),pts[0]]
        args=dict(profiles=pp,points=points,modes=['walking','car'],speeds=[1.,CAR_CAP_KMH/3.6],
                  max_snap=100,optimize_car_snaps=True,car_start_walk=(False,False))
        self.assertIsNone(solve_profiles(**args)[0])
        shared=pp['walking'].stops & pp['car'].stops
        plan,pending,_=walking_start_recovery(pp['walking'].graph,COVER,points,[0],100,(),shared_nodes=shared)
        self.assertFalse(pending)
        self.assertIn(0,plan)
        self.assertAlmostEqual(plan[0][2],50.,places=3)
        result,_=solve_profiles(**args,walking_start_choices=plan)
        self.assertTrue(result['walking_snap_recovered'])
        self.assertGreaterEqual(result['individual_seconds'][0],49.999)

    def test_directed_recovery_waits_for_better_possible_car_stop(self):
        # Nearest point can reach node 3 but not the actual car stop 1.
        # Node 3 might become reachable after map expansion.
        pts=[xy(0),xy(80),xy(150)]
        g=from_osm(raw(pts,[((1,2,3),{'highway':'footway','oneway:foot':'yes'})]))
        plan,pending,frontier=walking_start_recovery(g,COVER,[xy(50)], [0],100,(),
                shared_nodes={1},possible_shared_nodes={1,3},car_frontier=((KEY[0],KEY[1]+1),))
        self.assertEqual(plan,{})
        self.assertTrue(pending)
        self.assertEqual(frontier,((KEY[0],KEY[1]+1),))

    async def test_uncertainty_matches_held_snap_in_both_directions(self):
        # Inject the two solver witnesses to isolate publication policy
        # from the difficulty of constructing an exact equal-cost OSM tie.
        pts=[xy(-300),xy(300)]
        data=raw(pts,[((1,2),{})])
        for optimum,held in ((99.,101.),(101.,99.)):
            with self.subTest(optimum=optimum,held=held),tempfile.TemporaryDirectory() as td:
                c,_=fixtures.CoordinatorTests().make(td,limit=1000)
                init_modes(c,2);c.trackers=['person.a','person.b'];c.car_modes=[True,True]
                c.mixed_routing_modes=[True,False];c.gps_accuracy=[10.,5.]
                c.settings['optimization_tolerance']=5.
                await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
                def solve(**kw):
                    if not kw['recover_car_start']:return None,{'skip_reason':'fixture'}
                    result,bounds=solve_profiles(**kw)
                    result['snap_m']=[optimum,0.]
                    result['preferred']={k:result[k] for k in ('latitude','longitude','travel_seconds','individual_seconds','distance_m','individual_m')}
                    result['preferred']['snap_m']=[held,0.]
                    return result,bounds
                with patch.object(c,'layered_taxi',return_value=False), \
                     patch('tile_test.coordinator.solve_profiles',side_effect=solve):
                    result,checked=await c.run_solver(pts)
                self.assertTrue(checked)
                self.assertTrue(result['held_previous_point'])
                self.assertEqual(result['snap_recovery_stage'],5)
                self.assertEqual(result['snap_m'][0],held)
                self.assertEqual(result['snap_recovery_uncertain'],held>100.)


class TrafficAudit(unittest.IsolatedAsyncioTestCase):
    async def test_final_expiry_count_uses_client_clock(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            init_modes(c,2);c.car_modes=[True,False];c.traffic_modes=[True,False]
            c.traffic_client=SimpleNamespace(clock=lambda:100.)
            c._traffic_expiry=90.
            run=Run.start();run.used_expiries=(90.,99.,101.,120.)
            c._traffic_run=run;c.run_number=0;c.last_points=None
            c.last_result={'car_model':'osm_traffic_estimate'}
            c._calculate_checked=AsyncMock(return_value=dict(c.last_result))
            c.queue_prepared_snapshot=lambda data:None
            with patch('tile_test.coordinator.add_schedule',side_effect=lambda raw,*a,**kw:raw),patch('tile_test.coordinator.publication_data',side_effect=lambda raw:raw):
                result=await c._refresh_locked()
            self.assertTrue(result['traffic_refresh_due'])
            self.assertEqual(result['traffic_tiles_past_ttl'],2)
            self.assertEqual(c.last_result['traffic_tiles_past_ttl'],2)
            self.assertFalse(hasattr(run,'witness_error'))
