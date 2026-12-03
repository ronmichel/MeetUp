"""Static reference speeds are not automatically legal maxima."""
import unittest
from test_car_profile import raw,profiles
from test_local_snap_recovery import xy
from tile_test.driving import CAR_CAP_KMH,traffic_speed_cap_kmh,speed_kmh
from tile_test.multimodal_split import SplitTopology


class TrafficSpeedCeilingTests(unittest.TestCase):
    def test_explicit_and_unresolved_limits(self):
        for tags,direction,base,cap in (
            ({'highway':'residential'},'forward',30.,CAR_CAP_KMH),
            ({'highway':'residential','maxspeed':'50'},'forward',50.,50.),
            ({'highway':'residential','maxspeed':'50','maxspeed:backward':'20'},'backward',20.,20.),
            ({'highway':'primary','maxspeed':'30 mph'},'forward',48.28032,48.28032),
            ({'highway':'motorway','maxspeed':'none'},'forward',120.,CAR_CAP_KMH),
            ({'highway':'primary','maxspeed':'unknown'},'forward',80.,80.),
            ({'highway':'residential','maxspeed:conditional':'20 @ (wet)'},'forward',30.,30.),
            ({'highway':'living_street'},'forward',10.,10.)):
            with self.subTest(tags=tags,direction=direction):
                self.assertAlmostEqual(speed_kmh(tags,direction),base)
                self.assertAlmostEqual(traffic_speed_cap_kmh(tags,direction),cap)

    def test_ceiling_survives_splitting_and_profile_generation(self):
        pp=profiles(raw([xy(0),xy(100),xy(200)],[((1,2),{}),
                    ((2,3),{'maxspeed:forward':'40','maxspeed:backward':'20'})]))
        car=pp['car']
        self.assertEqual(set(car.speedup_floor_times),{(0,True),(0,False)})
        self.assertEqual(car.arc_by_key[1,True].traffic_cap_kmh,40.)
        self.assertEqual(car.arc_by_key[1,False].traffic_cap_kmh,20.)
        view=SplitTopology(pp,{(1,2):(.25,.75)}).profiles['car']
        children=[a for a in view.arcs if a.way==car.arc_by_key[0,True].way]
        self.assertTrue(children)
        self.assertTrue(all(a.traffic_cap_kmh==CAR_CAP_KMH for a in children))
        self.assertAlmostEqual(sum(a.traffic_floor_s for a in children if a.forward),
                               car.arc_by_key[0,True].traffic_floor_s)
