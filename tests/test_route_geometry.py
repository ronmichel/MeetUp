"""Route distance and geometry must be derived from the same model witness."""
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import test_tiles as fixtures
from test_car_profile import raw, profiles, CAR_CAP_KMH
from test_local_snap_recovery import xy, KEY
from test_mode_switches import init_modes
from test_second_audit import load_ui
from test_static_departure_plan import route as published_route
from test_traffic import FakeClient, Tile, Run, route as traffic_route, Matcher, xyz
from test_joint_traffic import detours
from tile_test.routing import from_osm, solve, solve_zone, distance
from tile_test.driving import solve_profiles
from tile_test.presentation import publication_data
from tile_test.bounds import select_time_result
from tile_test.route_geometry import local_features


def coords(feature):
    return [(lat,lon) for lon,lat in feature['geometry']['coordinates']]


def length(features,charged_only=True):
    return sum(distance(a,b) for f in features
               if not charged_only or f['properties']['charged']
               for a,b in zip(coords(f),coords(f)[1:]))


class GeometryTests(unittest.TestCase):
    def assert_witness(self,result,points):
        self.assertIsNotNone(result)
        for i,features in enumerate(result['route_geometry']):
            self.assertIsNotNone(features)
            self.assertAlmostEqual(length(features),result['individual_m'][i],delta=.02)
            if features:
                self.assertLess(distance(coords(features[0])[0],points[i]),.02)
                self.assertLess(distance(coords(features[-1])[-1],(result['latitude'],result['longitude'])),.02)
                for a,b in zip(features,features[1:]):
                    self.assertLess(distance(coords(a)[-1],coords(b)[0]),.02)

    def test_mobile_walking_and_held_previous_point(self):
        points=[xy(-200,10),xy(200,20)]
        g=from_osm(raw([xy(-200),xy(0),xy(200)], [((1,2,3),{})]))
        result=solve(g,points,100,speeds=[1.,1.],preferred=xy(20),preference_extra_seconds=60,capture_route=True)
        self.assert_witness(result,points)
        self.assert_witness(result['preferred'],points)
        held=select_time_result(result,points,{'checked':True,'snap_covered':True},60,[1.,1.])
        self.assertTrue(held['held_previous_point'])
        self.assertEqual(held['route_geometry'],result['preferred']['route_geometry'])
        self.assert_witness(held,points)

    def test_directed_fixed_and_zone_with_connectors(self):
        g=from_osm(raw([xy(-200),xy(0),xy(200)], [((1,2,3),{'oneway:foot':'yes'})]))
        points=[xy(-150,10),xy(180,20)]
        for result in (solve(g,points,100,speeds=[1.,0.],capture_route=True),
                       solve_zone(g,points,[1.,0.],100,100,capture_route=True)):
            self.assert_witness(result,points)
            self.assertEqual(result['route_geometry'][1],[])
            self.assertEqual(result['route_geometry'][0][0]['properties']['mode'],'snap')
            self.assertEqual(result['route_geometry'][0][-1]['properties']['purpose'],'walking_egress')

    def test_mixed_and_strict_gps_correction(self):
        pp=profiles(raw([xy(-300),xy(0),xy(300)], [((1,2,3),{})]))
        points=[xy(-250,20),xy(-150,10),xy(250,30)]
        for enabled in (False,True):
            result,_=solve_profiles(pp,points,['car','walking','stationary'],[CAR_CAP_KMH/3.6,1.,0.],
                100,optimize_car_snaps=True,car_start_walk=(enabled,False,False),
                optimize_zone_target=True,capture_route=True)
            self.assert_witness(result,points)
            car=result['route_geometry'][0]
            self.assertEqual(car[0]['properties']['mode'],'snap')
            self.assertEqual(car[0]['properties']['charged'],enabled)
            self.assertEqual(car[0]['properties']['purpose'],'walking_access' if enabled else 'gps_correction')
            self.assertTrue(any(f['properties']['mode']=='car' for f in car))
            self.assertTrue(any(f['properties']['mode']=='foot' for f in result['route_geometry'][1]))
            self.assertEqual(result['route_geometry'][2],[])

    def test_opposing_car_starts_on_same_segment(self):
        pp=profiles(raw([xy(-300),xy(300)], [((1,2),{})]))
        points=[xy(-200,10),xy(200,10)]
        result,_=solve_profiles(pp,points,['car','car'],[CAR_CAP_KMH/3.6]*2,100,
                 optimize_car_snaps=True,car_start_walk=(False,False),capture_route=True)
        self.assert_witness(result,points)
        for features in result['route_geometry']:
            self.assertEqual(features[0]['properties']['purpose'],'gps_correction')
            self.assertEqual(features[-1]['properties']['mode'],'car')

    def test_incomplete_route_geometry_retained_and_pending_removed(self):
        data=published_route([20.,30.],travel_modes=['car','walking'],
            traffic_enabled=[True,False],route_geometry=[[],[]],traffic_status='unavailable')
        out=publication_data(data)
        self.assertTrue(out['route_available'])
        self.assertTrue(out['traffic_data_incomplete'])
        self.assertEqual(out['route_geometry'],data['route_geometry'])
        out=publication_data({**data,'traffic_enabled':[False,False],'mode_change_pending':True})
        self.assertNotIn('route_geometry',out)

    def test_sensor_attributes_and_stationary(self):
        _,sensor,_=load_ui()
        c=SimpleNamespace(trackers=['person.a','zone.b'],data={})
        e=SimpleNamespace(entry_id='fixture',title='MeetUp')
        a=sensor.IndividualRoute(c,e,0);b=sensor.IndividualRoute(c,e,1)
        features=local_features(xy(0),xy(10))
        c.data={'route_available':True,'travel_modes':['walking','stationary'],'individual_m':[10.,0.],
                'route_geometry':[features,[]],'routing_groups':[[1,2]]}
        self.assertEqual(a.native_value,.01)
        self.assertTrue(a.available)
        self.assertEqual(a.extra_state_attributes['geojson']['features'],features)
        self.assertEqual(a.extra_state_attributes['geojson_snap']['features'],features)
        self.assertEqual(a.extra_state_attributes['geojson_foot']['features'],[])
        self.assertTrue(a.extra_state_attributes['grouped_start'])
        self.assertFalse(b.available)
        self.assertEqual(b.extra_state_attributes,{})
        self.assertIn('*',a._unrecorded_attributes)
        c.data.update(travel_modes=['car','stationary'],mixed_routing_enabled=[True,False])
        self.assertEqual(a.extra_state_attributes['travel_mode'],'taxi')
        self.assertEqual(a.icon,'mdi:taxi')
        time_sensor=sensor.IndividualTime(c,e,0)
        self.assertEqual(time_sensor.icon,'mdi:taxi')
        self.assertEqual(time_sensor.extra_state_attributes['travel_mode'],'taxi')
        self.assertIsNone(time_sensor.extra_state_attributes['speed_kmh'])
        c.data['mode_change_pending']=True
        self.assertTrue(a.available)
        self.assertIsNone(a.native_value)
        self.assertEqual(a.extra_state_attributes,{})
        self.assertFalse(b.available)


class IntegrationGeometryTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_coordinator_uses_geometry(self):
        points=[xy(-200),xy(200)]
        data=raw([xy(-200),xy(0),xy(200)],[((1,2,3),{})])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=1000)
            init_modes(c,2);c.trackers=['person.a','person.b'];c.gps_accuracy=[5.,5.]
            await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
            result,checked=await c.run_solver(points)
            self.assertTrue(checked)
            GeometryTests().assert_witness(result,points)

    async def test_traffic_witness_matches_published_detour(self):
        args,a,b,c,slow=detours()
        args['capture_route']=True
        initial,bb=solve_profiles(**args)
        client=FakeClient({('vector',a):(slow,)})
        async def execute(fn,*values): return fn(*values)
        result,_,meta,_=await traffic_route(client,{},Run.start(),Matcher(args['profiles']['car']),
                                          execute,args,initial,bb,{0})
        GeometryTests().assert_witness(result,args['points'])
        self.assertTrue(meta['traffic_path_model_complete'])
