"""Open/closed pedestrian attachment regressions for all routing modes."""
import tempfile
import time
import unittest
import test_tiles as fixtures
from tile_test.snap_recovery import recover_local_snap, walking_start_recovery
from tile_test.routing import from_osm, solve, solve_zone
from tile_test.driving import driving_profile, walking_profile, solve_profiles, CAR_CAP_KMH
from tile_test.search import TileCoverage, prioritized
from test_local_snap_recovery import KEY, CENTER, COVER, xy, s, w, n, e, island
from test_car_profile import raw


class WalkingComponents(unittest.TestCase):
    def test_open_disconnected_walking_components_prioritize_frontier(self):
        nodes=[(CENTER[0],w+.0001),(CENTER[0],w-.001),
               (CENTER[0],e-.0001),(CENTER[0],e+.001)]
        g=from_osm(raw(nodes,[((1,2),{}),((3,4),{})]))
        pts=[nodes[0],nodes[2]];speeds=[1.,1.]
        candidates=COVER.candidates(pts,speeds)
        recovery=recover_local_snap(g,COVER,pts,speeds,100,candidates=candidates)
        self.assertTrue(recovery.pending)
        self.assertFalse(recovery.exhausted)
        self.assertIsNone(recovery.choices)
        self.assertIn((KEY[0],KEY[1]-1),recovery.frontier)
        self.assertIn((KEY[0],KEY[1]+1),recovery.frontier)
        ranked=prioritized(candidates,None,100,fixed_progress={'gps_snap_frontier_keys':recovery.frontier})
        self.assertIn(ranked[0].key,recovery.frontier)

    def test_small_component_is_valid_when_zone_is_on_it(self):
        data,pts=island();g=from_osm(data)
        target=xy(4,25);points=[pts[-1],target]
        plan,pending,_=walking_start_recovery(g,COVER,points,[0],100,(),target=target,target_radius=10)
        self.assertEqual(plan,{})
        self.assertFalse(pending)
        result=solve_zone(g,points,[1.,0.],100,10)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['travel_seconds'],4.,places=3)

    def test_zone_recovery_charges_actual_walking_connector(self):
        data,pts=island();g=from_osm(data)
        points=[pts[-1],pts[0]]
        self.assertIsNone(solve_zone(g,points,[1.,0.],100,100))
        plan,pending,_=walking_start_recovery(g,COVER,points,[0],100,(),target=points[1],target_radius=100)
        self.assertFalse(pending)
        self.assertIn(0,plan)
        self.assertAlmostEqual(plan[0][2],25.,places=3)
        result=solve_zone(g,points,[1.,0.],100,100,start_choices=plan)
        self.assertTrue(result['walking_snap_recovered'])
        self.assertAlmostEqual(result['snap_m'][0],25.,places=3)
        self.assertGreaterEqual(result['travel_seconds'],325.-.01)
        self.assertEqual((result['latitude'],result['longitude']),points[1])

    def test_closed_one_way_component_may_use_upstream_alternative_for_zone(self):
        # The closest projection is downstream of the zone. An upstream
        # endpoint on that same closed one-way path is accessible on foot.
        pts=[xy(0),xy(80)]
        data=raw(pts,[((1,2),{'highway':'footway','oneway:foot':'yes'})])
        g=from_osm(data);points=[xy(50),pts[0]]
        # Force the destination to lie only at the upstream endpoint.
        self.assertIsNone(solve_zone(g,points,[1.,0.],100,1.))
        plan,pending,_=walking_start_recovery(g,COVER,points,[0],100,(),target=points[1],target_radius=1.)
        self.assertFalse(pending)
        self.assertIn(0,plan)
        result=solve_zone(g,points,[1.,0.],100,1.,start_choices=plan)
        self.assertTrue(result['walking_snap_recovered'])
        self.assertGreater(result['snap_m'][0],49.)

    def test_mixed_closed_footpath_island_recovers_to_nearest_shared_road(self):
        pts=[xy(-300),xy(0),xy(300),xy(-8,25),xy(8,25)]
        data=raw(pts,[((1,2,3),{}),((4,5),{'highway':'footway'})])
        pp={'walking':walking_profile(from_osm(data)),'car':driving_profile(data)}
        points=[xy(0,25),pts[0]]
        args=dict(profiles=pp,points=points,modes=['walking','car'],speeds=[1.,CAR_CAP_KMH/3.6],
                  max_snap=100,optimize_car_snaps=True,car_start_walk=(False,False))
        self.assertIsNone(solve_profiles(**args)[0])
        plan,pending,_=walking_start_recovery(pp['walking'].graph,COVER,points,[0],100,(),
                         shared_nodes=pp['walking'].stops & pp['car'].stops)
        self.assertFalse(pending)
        self.assertAlmostEqual(plan[0][2],25.,places=3)
        result,_=solve_profiles(**args,walking_start_choices=plan)
        self.assertTrue(result['walking_snap_recovered'])
        self.assertAlmostEqual(result['snap_m'][0],25.,places=3)
        self.assertGreaterEqual(result['individual_seconds'][0],25.-.01)

    def test_open_walking_island_must_not_be_replaced_by_near_car_road(self):
        near=(CENTER[0],w+.0001)
        nodes=[near,(CENTER[0],w-.001),xy(0,25),xy(100,25)]
        data=raw(nodes,[((1,2),{'highway':'footway'}),((3,4),{})])
        walk=walking_profile(from_osm(data));car=driving_profile(data)
        points=[near,nodes[2]]
        candidates=COVER.candidates(points,[1.,CAR_CAP_KMH/3.6])
        plan,pending,frontier=walking_start_recovery(walk.graph,COVER,points,[0],100,candidates,
                                                   shared_nodes=walk.stops & car.stops)
        self.assertEqual(plan,{})
        self.assertTrue(pending)
        self.assertIn((KEY[0],KEY[1]-1),frontier)
