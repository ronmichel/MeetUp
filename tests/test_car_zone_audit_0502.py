"""Regression tests for fixed-zone car egress and reverse traffic routing."""
import math
import unittest
from test_car_profile import BASE,east,raw,profiles,restriction,CAR_CAP_KMH
from test_car_snap_recovery_0332 import north
from tile_test.driving import solve_profiles,strict_gps_choices,target_attachment_choices,CostOverlay
from tile_test.fixed_car_sensitivity import reverse_costs
from tile_test.routing import distance,interpolate

CAP=CAR_CAP_KMH/3.6
FOOT=5/3.6

def solve(pp,start,target,radius=100,**kwargs):
    return solve_profiles(pp,[start,target],['car','stationary'],[CAP,0.],radius,
        optimize_car_snaps=True,connector_speeds=(FOOT,0.),car_start_walk=(False,False),
        optimize_zone_target=True,zone_walking_graph=pp['walking'].graph,**kwargs)

class FixedZoneAudit(unittest.TestCase):
    def test_follow_real_footpath_then_snap_to_exact_center(self):
        a=BASE;b=east(a,600);c=north(b,30);d=east(c,50);e=north(d,30);zone=north(e,5)
        pp=profiles(raw([a,b,c,d,e],[((1,2),{'maxspeed':'36'}),((2,3,4,5),{'highway':'footway'})]))
        r,_=solve(pp,a,zone,capture_route=True)
        self.assertIsNotNone(r)
        self.assertEqual((r['latitude'],r['longitude']),zone)
        self.assertEqual(r['car_start_walk_seconds'][0],0.)
        self.assertAlmostEqual(r['car_drive_seconds'][0],distance(a,b)/10.,places=4)
        walking=sum(distance(x,y) for x,y in zip((b,c,d,e),(c,d,e,zone)))
        self.assertAlmostEqual(r['car_target_walk_seconds'][0],walking/FOOT,places=4)
        self.assertAlmostEqual(r['travel_seconds'],distance(a,b)/10.+walking/FOOT,places=4)
        self.assertEqual(r['snap_connector_model'],'mapped_walking_zone_egress')
        self.assertTrue(any(f['properties'].get('purpose')=='walking_egress' for f in r['route_geometry'][0]))
        self.assertTrue(any(f['properties'].get('purpose')=='zone_walking_snap' for f in r['route_geometry'][0]))

    def test_reverse_batch_matches_forward_with_turn_restriction_and_partial_closure(self):
        a=BASE;b=east(a,300);c=east(b,300);d=north(b,250);e=north(c,250);zone=north(c,15)
        pp=profiles(raw([a,b,c,d,e],[
            ((1,2),{'maxspeed':'36','oneway':'yes'}),
            ((2,3),{'maxspeed':'36','oneway':'yes'}),
            ((2,4,5,3),{'maxspeed':'36','oneway':'yes'})],
            [restriction(100,101,2)]))
        car=pp['car']
        starts=[interpolate(a,b,f) for f in (.1,.25,.5,.75,.9)]
        snaps=[strict_gps_choices(car,p,5)[0][0] for p in starts]
        k=(1,True);base=car.arc_by_key[k].base_time_s
        overlay=CostOverlay(car,{k:math.inf},{k:((0.,.3,base),(.3,.7,math.inf),(.7,1.,base))})
        from tile_test.driving import position_allowed
        targets=target_attachment_choices(car,zone,100,zone_walking_graph=pp['walking'].graph,
                                         position_filter=position_allowed(car,overlay.times,overlay.pieces))
        costs,work,status=reverse_costs(car,snaps,targets,FOOT,CAP,overlay=overlay)
        self.assertEqual(status,'estimated');self.assertGreater(work,0)
        for p,snap in zip(starts,snaps):
            r,_=solve(pp,p,zone,overlay=overlay,snap_radii=(5.,100.))
            self.assertIsNotNone(r)
            self.assertAlmostEqual(costs[snap],r['travel_seconds'],places=6)

    def test_reverse_closure_check_is_not_global_proof(self):
        pts=[east(BASE,30*i) for i in range(30)]
        pp=profiles(raw(pts,[((i,i+1),{'maxspeed':'36'}) for i in range(1,len(pts))]))
        r,b=solve(pp,pts[0],pts[-1],radius=5,car_times={(26,True):math.inf})
        self.assertIsNone(r)
        self.assertTrue(b.get('traffic_reverse_disconnected'))
        self.assertIsNone(solve(pp,pts[0],pts[-1],radius=5,car_times={(26,True):math.inf},reverse_disconnect_check=False)[0])

    def test_static_potential_preserves_forward_result(self):
        pts=[east(BASE,8*i) for i in range(1100)]
        pp=profiles(raw(pts,[((i,i+1),{'maxspeed':'36'}) for i in range(1,len(pts))]))
        k=(500,True);base=pp['car'].arc_by_key[k].base_time_s
        kw=dict(radius=5,car_times={k:base*3})
        a,_=solve(pp,pts[0],pts[-1],**kw)
        b,_=solve(pp,pts[0],pts[-1],reverse_potential=False,**kw)
        self.assertIsNotNone(a)
        self.assertAlmostEqual(a['travel_seconds'],b['travel_seconds'],places=6)

    def test_pedestrian_zone_uses_nearest_snap_not_shortcut(self):
        from tile_test.routing import solve_zone
        a=BASE;b=east(a,50);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,b,c,d],[((1,3,4,2),{'highway':'footway'})]))
        r=solve_zone(pp['walking'].graph,[a,b],[FOOT,0.],100,100,prefer_nearest_target=True)
        self.assertAlmostEqual(r['travel_seconds'],(distance(a,c)+distance(c,d)+distance(d,b))/FOOT,places=5)
        self.assertEqual(r['zone_target_walk_seconds'][0],0.)
        self.assertEqual((r['latitude'],r['longitude']),b)
