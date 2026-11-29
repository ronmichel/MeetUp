"""Directed time-optimal finite snap-domain regressions."""
import math
import unittest
from types import SimpleNamespace
from test_car_profile import BASE,east,raw,profiles,CAR_CAP_KMH
from tile_test.driving import solve_profiles,car_attachment_choices
from tile_test.routing import distance, SnapError
from tile_test.graph_bounds import OpenNodeIndex
from tile_test.search import TileCoverage, point_tile
from tile_test.traffic.optimization import bounds_and_incumbent
from tile_test.traffic.matching import Observation

CAP=CAR_CAP_KMH/3.6
def north(p,m): return (p[0]+math.degrees(m/6371008.8),p[1])

def solve(pp,start,target,radius=100,walk=5.,**kw):
    return solve_profiles(pp,[start,target],['car','stationary'],[CAP,0.],radius,
                          optimize_car_snaps=True,connector_speeds=(walk/3.6,0.),**kw)

class CarSnapRecoveryTests(unittest.TestCase):
    def test_disconnected_nearest_start_recovers_and_pays_walk(self):
        # Nearest road is an isolated cul-de-sac. A farther parallel road
        # actually reaches the target.
        a=BASE;b=east(a,400);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,east(a,25),c,d],[((1,2),{}),((3,4),{'maxspeed':'36'})]))
        nearest,_=solve_profiles(pp,[a,d],['car','stationary'],[CAP,0.],100)
        self.assertIsNone(nearest)
        result,_=solve(pp,a,d,walk=6.)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['car_start_walk_seconds'][0],distance(a,c)/(6/3.6),places=4)
        self.assertAlmostEqual(result['car_drive_seconds'][0],distance(c,d)/10.,places=4)
        self.assertAlmostEqual(result['travel_seconds'],sum(result[k][0] for k in ('car_start_walk_seconds','car_drive_seconds','car_target_walk_seconds')))
        self.assertGreater(result['snap_candidate_counts'][0],1)

    def test_faster_farther_start_even_when_nearest_is_connected(self):
        a=BASE;b=east(a,1000);c=north(a,30);d=north(b,30)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'10'}),((3,4),{'maxspeed':'100'}),((2,4),{'maxspeed':'10'})]))
        nearest,_=solve_profiles(pp,[a,d],['car','stationary'],[CAP,0.],100)
        r,_=solve(pp,a,d)
        self.assertLess(r['travel_seconds'],nearest['travel_seconds']/2)
        self.assertGreater(r['car_start_walk_seconds'][0],0)
        self.assertGreater(r['car_drive_seconds'][0],0)

    def test_target_zone_expanded_radius_walk_at_drivers_speed(self):
        a=BASE;b=east(a,1000);target=north(b,220)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        with self.assertRaises(SnapError):
            solve(pp,a,target)
        r,_=solve(pp,a,target,walk=6.,snap_radii=(100.,500.))
        self.assertEqual((r['latitude'],r['longitude']),target)
        self.assertAlmostEqual(r['car_target_walk_seconds'][0],distance(b,target)/(6/3.6),places=3)
        self.assertAlmostEqual(r['car_drive_seconds'][0],distance(a,b)/10.,delta=.01)
        self.assertEqual(r['individual_seconds'][1],0)
        self.assertEqual(r['snap_domain_m'],[100.,500.])

    def test_closure_and_directed_attachment(self):
        a=BASE;b=east(a,1000);c=north(a,60);d=north(b,60)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36','oneway':'yes'}),((4,3),{'maxspeed':'36','oneway':'yes'})]))
        r,_=solve(pp,b,a)
        self.assertIsNotNone(r)
        self.assertGreater(r['car_start_walk_seconds'][0],0)
        self.assertGreater(r['car_target_walk_seconds'][0],0)
        self.assertTrue(all(f for _,f,_,_ in r['route_paths'][0]))
        # Blocking both ways cannot be bypassed by a stale snap hint.
        costs={(arc.edge,arc.forward):math.inf for arc in pp['car'].arcs}
        with self.assertRaises(SnapError):
            solve(pp,b,a,car_times=costs,snap_hints={(0,False):d})

    def test_traffic_bounds_use_selected_attachments_and_same_walk_cost(self):
        a=BASE;b=east(a,1000);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36'}),((3,4),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0.],max_snap=100,
                  optimize_car_snaps=True,connector_speeds=(5./3.6,0.))
        prof=pp['car']
        costs={k:v for k,v in prof.base_times.items()}
        # All costs known except on the unused parallel street.
        obs={k:Observation(v,v,v,'vector') for k,v in costs.items() if k[0]==0}
        nominal,nb=solve_profiles(**args,car_times=costs,traffic_sources={0})
        upper,lower,_,relaxed=bounds_and_incumbent(args,prof,obs,costs,{}, {0},nominal,nb)
        self.assertIsNotNone(upper);self.assertIsNotNone(lower)
        self.assertFalse(relaxed)
        self.assertAlmostEqual(upper['travel_seconds'],lower['travel_seconds'])
        self.assertEqual(upper['traffic_snap_edges'][0],[0])

    def test_history_is_revalidated_and_cannot_cross_barrier(self):
        a=BASE;b=east(a,1000);c=north(a,50);d=north(b,50)
        w=north(east(a,-100),25);e=north(east(b,100),25)
        pp=profiles(raw([a,b,c,d,w,e],[((1,2),{}),((3,4),{}),((5,6),{'highway':'path','barrier':'fence'})]))
        choices=car_attachment_choices(pp['car'],a,100,hint=c)
        self.assertTrue(choices)
        self.assertTrue(all(j==0 for j,f,off in choices))

    def test_a_star_agrees_with_unpruned_multi_source_reference(self):
        import random
        rng=random.Random(332)
        pts=[north(east(BASE,65*(i%5)),65*(i//5)) for i in range(25)]
        for trial in range(80):
            ways=[((i+1,j+1),{'oneway':rng.choice(['yes','no','-1']),'maxspeed':str(rng.choice([15,30,60,100]))})
                  for i in range(25) for j in range(i+1,25) if j-i==5 or (j-i==1 and i//5==j//5)]
            pp=profiles(raw(pts,ways))
            a,b=rng.sample(pts,2);walk=rng.choice([1.,5.,12.])
            r,_=solve(pp,a,b,walk=walk)
            reference,_=solve(pp,a,b,walk=walk,fixed_astar=False)
            self.assertEqual(r is None,reference is None)
            if r:
                self.assertAlmostEqual(r['travel_seconds'],reference['travel_seconds'],places=7)
                self.assertAlmostEqual(r['travel_seconds'],sum(r[k][0] for k in ('car_start_walk_seconds','car_drive_seconds','car_target_walk_seconds')),places=7)


class RecoveryCoordinatorTests(unittest.IsolatedAsyncioTestCase):
    async def test_expanded_gps_and_target_domain_and_budget(self):
        import tempfile
        from test_mode_switches import init_modes
        import test_tiles as fixtures
        from tile_test.tiles import tile_bbox
        key=point_tile(BASE);south,west,n,e=tile_bbox(key)
        a=((south+n)/2,(west+e)/2);b=east(a,600)
        start=north(a,155);target=north(b,210)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw([a,b],[((1,2),{'maxspeed':'36'})]),limit=100)
            init_modes(c,2);c.set_mode(0,'car',True);c.set_mode(1,'stationary',True)
            c.settings['speed_1']=6.;c.gps_accuracy=[100.,0.]
            r,checked,reason=await c.search_tiles([start,target])
            self.assertIsNotNone(r,reason)
            self.assertTrue(r['snap_recovery_expanded'])
            self.assertEqual(r['snap_domain_m'],[200.,500.])
            self.assertAlmostEqual(r['car_start_walk_seconds'][0],155/ (6./3.6),delta=.1)
            self.assertAlmostEqual(r['car_target_walk_seconds'][0],210/ (6./3.6),delta=.1)
            self.assertEqual((r['latitude'],r['longitude']),target)
            self.assertEqual(len(c.calls),1)

    async def test_zone_only_expansion_does_not_imply_gps_uncertainty(self):
        import tempfile
        from test_mode_switches import init_modes
        import test_tiles as fixtures
        from tile_test.tiles import tile_bbox
        key=point_tile(BASE);south,west,n,e=tile_bbox(key)
        a=((south+n)/2,(west+e)/2);b=east(a,600);target=north(b,210)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw([a,b],[((1,2),{'maxspeed':'36'})]),limit=100)
            init_modes(c,2);c.trackers=['person.driver','zone.target']
            c.settings.update(tracker_1='person.driver',tracker_2='zone.target',car_target_recovery_m=250)
            c.set_mode(0,'car',True)
            c.gps_accuracy=[0.,0.]
            r,_,reason=await c.search_tiles([a,target])
            self.assertIsNotNone(r,reason)
            self.assertTrue(r['snap_recovery_expanded'])
            self.assertFalse(r['snap_recovery_uncertain'])
            self.assertEqual(r['snap_domain_m'],[100.,250.])
            self.assertEqual(r['car_connector_speed_kmh'],[5.,None])
