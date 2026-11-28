"""Regression tests for fixed-target certificates and schedule publication."""
from datetime import datetime, timedelta, timezone
from itertools import permutations
import math
import random
import tempfile
import time
import types
import unittest
from unittest.mock import AsyncMock

import test_tiles as fixtures
from test_proximity import BASE, east
import test_stationary as stationary
from test_stationary import reference_fixed
from test_second_audit import load_ui
from tile_test.bounds import fixed_side_bounds, fixed_individual_lower, select_time_result
from tile_test.proximity import group_positions, anchor_groups
from tile_test.routing import distance, from_osm
from tile_test.search import Candidate, TileCoverage, point_tile, relevant_candidates, SAFETY_M
from tile_test.tiles import tile_bbox
from tile_test.uncertainty import offset_point


class FixedCertificateTests(unittest.TestCase):
    def test_audit_example_independent_bounds_and_priority(self):
        points = [BASE, offset_point(BASE, 2200, 0), offset_point(BASE, 20, 0)]
        speeds = (0., 5/3.6, 5/3.6)
        result = {'travel_seconds': 2000., 'optimal_travel_seconds': 2000.,
                  'individual_seconds': [0., 2000., 16.], 'snap_m': [0., 0., 0.]}
        # The low scalar bound of c1 comes entirely from the fast arrival.
        c1 = Candidate((1, 1), 158., (100.,)*3, (math.inf, 1728., 158.))
        c2 = Candidate((1, 2), 100., (100.,)*3, (math.inf, 3000., 100.))
        coverage = TileCoverage(frozenset(map(point_tile, points)))
        detail = coverage.certificate(points, result, [c1, c2], speeds=speeds)
        self.assertFalse(detail['checked'])
        self.assertAlmostEqual(detail['fixed_lower_seconds'], 1728 - SAFETY_M/min(speeds[1:]))
        self.assertAlmostEqual(detail['fixed_individual_lower_seconds'][2], 16.)
        ordered = relevant_candidates([c2, c1], result, speeds, 0.)
        self.assertEqual([c.key for c in ordered], [c1.key])
        self.assertEqual(ordered[0].lower_cost, 1728.)

    def test_one_critical_route_certifies_max_even_if_other_route_can_improve(self):
        points = [BASE, east(1000), east(20)]
        speeds = (0., 1., 1.)
        result = {'latitude':BASE[0], 'longitude':BASE[1], 'distance_m':1200.,
                  'travel_seconds':1200., 'optimal_travel_seconds':1200.,
                  'individual_seconds':[0.,1200.,100.], 'snap_m':[0.]*3}
        c = Candidate((1,1),30.,(50.,)*3,(math.inf,1500.,30.))
        coverage=TileCoverage(frozenset(map(point_tile, points)))
        details=coverage.certificate(points,result,[c],speeds=speeds)
        self.assertTrue(details['checked'])
        self.assertLess(details['fixed_individual_lower_seconds'][2],100.)
        selected=select_time_result(result,points,details,0.,speeds)
        self.assertEqual(selected['lower_bound_seconds'],1200.)
        self.assertEqual(selected['optimality_gap_seconds'],0.)
        self.assertTrue(selected['within_tolerance'])
        self.assertFalse(relevant_candidates([c],result,speeds,0.))

    def test_snap_repair_not_pruned_by_fixed_time(self):
        result={'optimal_travel_seconds':100., 'individual_seconds':[0.,100.,10.], 'snap_m':[10.,0.,0.]}
        c=Candidate((1,1),200.,(5.,100.,100.),(math.inf,500.,200.))
        self.assertEqual([r.key for r in relevant_candidates([c],result,(0.,1.,1.),0.)],[c.key])

    def test_per_source_lipschitz_bound_against_dense_samples(self):
        rng=random.Random(29)
        for _ in range(30):
            pts=[offset_point(BASE,rng.uniform(20,2000),rng.uniform(0,360)) for i in range(3)]
            speeds=[rng.uniform(.3,3.) for i in range(3)]; anchor=rng.randrange(3); speeds[anchor]=0.
            a,b=-.02,.02
            samples=[(48.,11+a+(b-a)*i/40) for i in range(41)]
            # Along a parallel use arc-length spacing, not chord length.
            from tile_test.routing import R
            spacing=R*math.cos(math.radians(48))*math.radians(b-a)/40
            bounds,clearances=fixed_side_bounds(samples,spacing,pts,speeds)
            for i,v in enumerate(speeds):
                if not v:
                    self.assertTrue(math.isinf(bounds[i]));continue
                self.assertGreaterEqual(bounds[i],distance(pts[i],pts[anchor])/v)
                dense=min((distance(pts[i],(48.,11+a+(b-a)*j/500))+
                           distance(pts[anchor],(48.,11+a+(b-a)*j/500)))/v for j in range(501))
                self.assertLessEqual(bounds[i],dense+1e-7)

    def test_permuted_stationary_source(self):
        pts=[BASE,east(20),east(1000)]; speeds=[0.,1.,2.]
        times=[0.,30.,600.]; outside=[math.inf,40.,700.]
        ref=fixed_individual_lower(pts,speeds,times,outside,(2.,)*3)
        for order in permutations(range(3)):
            vals=fixed_individual_lower(*([x[i] for i in order] for x in (pts,speeds,times,outside)),(2.,)*3)
            self.assertEqual(vals,tuple(ref[i] for i in order))


class FixedCoordinatorTests(unittest.IsolatedAsyncioTestCase):
    async def test_no_unnecessary_tile_for_fast_noncritical_person(self):
        k=point_tile(BASE); s,w,n,e=tile_bbox(k)
        anchor=(s+.001,(w+e)/2)
        pts=[anchor,offset_point(anchor,2200,0),offset_point(anchor,20,0)]
        self.assertEqual(set(map(point_tile,pts)),{k})
        # A slight dogleg prevents the geometric floor alone from proving
        # the answer, while still allowing the critical route to be certified.
        dogleg = offset_point(offset_point(anchor, 1100, 0), 300, 90)
        raw=fixtures.CoordinatorTests.road(pts+[dogleg],[(1,3),(3,4),(4,2)])
        speeds=(0.,5/3.6,5/3.6)
        expected=reference_fixed(from_osm(raw),pts,speeds)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.stationary_modes=[True,False,False]
            c.settings.update(speed_1=5,speed_2=5,speed_3=5,optimization_tolerance=0)
            result,checked,reason=await c.search_tiles(pts)
            self.assertTrue(checked,reason)
            self.assertTrue(result['within_tolerance'])
            self.assertAlmostEqual(result['travel_seconds'],max(expected),places=6)
            self.assertEqual(len(c.calls),1)
            self.assertLess(c.boundary_details['geometric_escape_lower_seconds'],result['travel_seconds'])
            geometric=c.coverage().certificate(pts,result,speeds=speeds)
            self.assertTrue(geometric['checked'])
            self.assertEqual(c.boundary_details['fixed_lower_seconds'],result['travel_seconds'])

    async def test_conflict_loads_budget_without_map(self):
        with tempfile.TemporaryDirectory() as td:
            c=stationary.StationaryCoordinatorTests().make(td,[BASE,east(100),east(300)],(0,0,5))
            c.budget_store.data={'endpoint':'endpoint','fetch_times':[time.time()], 'downloads':[], 'fetch_failures':2,'next_fetch':0.}
            c.load_cache=AsyncMock(side_effect=AssertionError('no graph needed'))
            r=await c._calculate()
            self.assertEqual(r['status'],'stationary_conflict')
            self.assertEqual(r['overpass_budget_remaining_requests'],23)
            self.assertEqual(r['fetch_failures'],2)
            self.assertEqual(r['tile_cache_total'],0)
            c.load_cache.assert_not_awaited()

    async def test_invalid_fixed_region_not_published(self):
        with tempfile.TemporaryDirectory() as td:
            c=stationary.StationaryCoordinatorTests().make(td,[(86.,11.),(84.,11.),(84.,12.)],(0,5,5))
            c.load_cache=AsyncMock(side_effect=AssertionError('invalid region'))
            r=await c._calculate()
            self.assertEqual(r['status'],'not_available')
            self.assertNotIn('latitude',r); self.assertNotIn('longitude',r)
            self.assertIn('Polar',r['reason'])
            c.load_cache.assert_not_awaited()

    async def test_zero_movement_threshold_tracks_stationary_jitter(self):
        with tempfile.TemporaryDirectory() as td:
            pts=[east(100),east(400),east(700)]
            raw=fixtures.CoordinatorTests.road([BASE,east(1000)],[(1,2)])
            c=stationary.StationaryCoordinatorTests().make(td,pts,(5,0,5),raw=raw)
            c.settings['movement']=0
            await c._calculate()
            pts[1]=east(400.2)
            r=await c._calculate()
            self.assertEqual((r['latitude'],r['longitude']),pts[1])

    async def test_event_filter_stationary_and_exhausted(self):
        c=object.__new__(fixtures.get_coordinator().MeetingCoordinator)
        c.settings={'person_count':3,'movement':5,'speed_1':5,'speed_2':5,'speed_3':5}; c.stationary_modes=[True,False,False]
        c.trackers=['a','b','c']; c.log=lambda *args:None
        c.last_points=[BASE,east(100),east(200)]; c.last_accuracy=[10]*3
        c.last_result={'within_tolerance':False,'search_exhausted':True,'search_pending':False,
                       'routing_groups':[[1],[2],[3]],'speeds_kmh':[0,5,5]}
        def state(p): return types.SimpleNamespace(state='home',attributes={'latitude':p[0],'longitude':p[1],'gps_accuracy':10})
        c.hass=types.SimpleNamespace(states=dict(zip(c.trackers,map(state,c.last_points))))
        requests=[]
        def schedule(hass,coro,name): requests.append(name);coro.close()
        c.config_entry=types.SimpleNamespace(async_create_background_task=schedule)
        async def refresh(): pass
        c.async_request_refresh=refresh
        def event(p): return types.SimpleNamespace(data={'entity_id':'a','old_state':state(BASE),'new_state':state(p)})
        c._changed(event(east(.2)));self.assertFalse(requests)
        c._changed(event(east(6)));self.assertEqual(len(requests),1)


class ScheduleAuditTests(unittest.TestCase):
    def setUp(self):
        self.mod=fixtures.get_coordinator()
        self.now=datetime(2026,11,24,22,0,23,123456,tzinfo=timezone.utc)
        self.data={'individual_seconds':[600.,900.,0.], 'speeds_kmh':[5.,4.,0.]}

    def test_five_minute_throttle_and_immediate_changed_duration(self):
        a=self.mod.add_schedule(self.data,self.now)
        self.assertIsNone(a['departure_timestamps'][2])
        self.assertIsNone(a['departure_timestamps'][1])
        for delay in (1,20,60,299.99):
            self.assertEqual(self.mod.add_schedule(self.data,self.now+timedelta(seconds=delay),a),a)
        b=self.mod.add_schedule(self.data,self.now+timedelta(seconds=300),a)
        self.assertNotEqual(a['meeting_timestamp'],b['meeting_timestamp'])
        changed={**self.data,'individual_seconds':[500.,900.,0.]}
        instant=self.mod.add_schedule(changed,self.now+timedelta(seconds=1),a)
        self.assertEqual(instant['schedule_reference_timestamp'],(self.now+timedelta(seconds=1)).isoformat())
        self.assertNotIn('meeting_timestamp',self.mod.add_schedule({},self.now,a))

    def test_change_mobility_and_clock_rollback(self):
        a=self.mod.add_schedule(self.data,self.now)
        b=self.mod.add_schedule({**self.data,'speeds_kmh':[5.,4.,5.]},self.now+timedelta(seconds=1),a)
        self.assertEqual(b['departure_timestamps'][2],b['meeting_timestamp'])
        past=self.mod.add_schedule(self.data,self.now-timedelta(seconds=10),a)
        self.assertNotEqual(past['schedule_reference_timestamp'],a['schedule_reference_timestamp'])

    def test_unrecorded_attributes_and_stationary_departure_entity(self):
        _,sensor,tracker=load_ui()
        c=types.SimpleNamespace(data=self.mod.add_schedule(self.data,self.now),trackers=['a','b','c'])
        e=types.SimpleNamespace(entry_id='e',title='meeting')
        self.assertFalse(sensor.DepartureTimestamp(c,e,2).available)
        self.assertIsNone(sensor.DepartureTimestamp(c,e,2).native_value)
        self.assertIn('*', sensor.MeetingTime._unrecorded_attributes)
        self.assertIn('*',tracker.MeetingTracker._unrecorded_attributes)

    def test_publication_rounds_only_copy_outward(self):
        raw={'lower_bound_seconds':1.12349,'upper_bound_seconds':2.23451,'optimality_gap_seconds':1.11102,
             'boundary_escape_lower_seconds':math.inf,'travel_seconds':2.23451,'individual_seconds':[1.0,2.23451,0.]}
        out=self.mod.publication_data(raw)
        self.assertLessEqual(out['lower_bound_seconds'],raw['lower_bound_seconds'])
        self.assertGreaterEqual(out['upper_bound_seconds'],raw['upper_bound_seconds'])
        self.assertGreaterEqual(out['optimality_gap_seconds'],raw['optimality_gap_seconds'])
        self.assertIsNone(out['boundary_escape_lower_seconds'])
        self.assertEqual(out['travel_seconds'],max(out['individual_seconds']))
        self.assertEqual(raw['individual_seconds'][1],2.23451)

    def test_radius_includes_both_gps_discs_at_hysteresis_limit(self):
        pts=[BASE,east(14),east(100)]; a=[10.,20.,30.]
        g=group_positions(pts,a,((0,1),(2,)))
        self.assertAlmostEqual(g.accuracy[0],27.,places=5)
        for i in (0,1): self.assertGreaterEqual(g.accuracy[0]+1e-7,distance(pts[i],g.points[0])+a[i])
        g=anchor_groups(pts,a,g,(0.,0.,5.),((0,1),(2,)))
        self.assertAlmostEqual(g.accuracy[0],27.,places=5)
