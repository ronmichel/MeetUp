"""Local mode changes must not activate hundreds of irrelevant cached cells."""
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import test_tiles as fixtures
from test_local_snap_recovery import KEY, CENTER, xy
from test_car_profile import raw
from test_mode_switches import init_modes
from tile_test.search import point_tile, TileCoverage
from tile_test.routing import from_osm, solve_zone


def record(key,elements=()):
    return {**fixtures.record(key,elements,when=time.time()),'source':'pbf','pbf_version':'fixture'}


def configure(c):
    init_modes(c,2)
    c.trackers=['person.a','zone.target']
    c.car_modes=[True,False];c.stationary_modes=[False,True]
    c.settings.update(pbf_max_area=4000,max_area=4000,optimization_tolerance=0)
    c._pbf_ready=True;c._pbf_version='fixture';c._pbf_source_available=True
    c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:[True]*len(boxes),probe=lambda:'fixture',status='ready')
    return c


class ShortSwitch(unittest.IsolatedAsyncioTestCase):
    async def test_cached_376_car_211_walking_tiles_reduced_to_one(self):
        points=[xy(0),xy(23.358)]
        data=raw([xy(-300),xy(300)],[((1,2),{'maxspeed':'36'})])
        records={KEY:record(KEY,data['elements'])}
        for row in range(-9,10):
            for col in range(-10,10):
                key=(KEY[0]+row,KEY[1]+col)
                if key not in records and len(records)<376:records[key]=record(key)
        self.assertEqual(len(records),376)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=4000)
            configure(c)
            # Keep the old working set and old mode hint as in the field log.
            for k,v in records.items():c.tile_disk.write(k,v)
            await c.activate(records)
            c._mode_windows={'walking,stationary':frozenset(list(records)[:211])}
            c.last_result={'travel_modes':['car','stationary']}
            c._local_window_anchor=tuple(points)
            c._local_window_peak_span=24.
            c.car_modes=[False,False]
            result,checked,reason=await c.search_tiles(points)
            self.assertTrue(checked,reason)
            self.assertTrue(result['within_tolerance'])
            self.assertEqual(c.coverage().keys,{KEY})
            self.assertEqual(c.tile_progress['search_evaluations'],1)
            self.assertEqual(len(c.tile_disk.read_many(records)),376)
            self.assertEqual(c.calls,[])
            self.assertIsNone(c._open_node_index)
            expected=solve_zone(from_osm(data),points,[5/3.6,0.],100,100)
            self.assertAlmostEqual(result['travel_seconds'],expected['travel_seconds'],places=6)
            self.assertAlmostEqual(result['travel_seconds'],16.81776,places=3)
            c.last_result={'travel_modes':['walking','stationary']}
            old=c.graph
            again,_,_=await c.search_tiles(points)
            self.assertIs(c.graph,old)
            self.assertEqual(again['travel_seconds'],result['travel_seconds'])

    async def test_short_mode_window_is_seed_hint_not_route_limit(self):
        # Both starts are close to a tile boundary. A complete route must
        # leave the seed and return via the neighboring tile.
        from tile_test.tiles import tile_bbox
        from tile_test.uncertainty import offset_point
        s,w,n,e=tile_bbox(KEY)
        a=(CENTER[0],e-.0001);b=offset_point(a,50.,0)
        neighbor=(KEY[0],KEY[1]+1)
        outside_a=(a[0],e+.0003);outside_b=(b[0],e+.0003)
        full=raw([a,b,outside_a,outside_b],[((1,3),{}),((3,4),{}),((4,2),{})])
        from test_tiles import subset_raw
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=4000)
            configure(c)
            old={KEY:record(KEY,subset_raw(full,tile_bbox(KEY))['elements'])}
            for j in range(1,20):old[(KEY[0],KEY[1]-j)]=record((KEY[0],KEY[1]-j))
            extra=record(neighbor,subset_raw(full,tile_bbox(neighbor))['elements'])
            for k,v in {**old,neighbor:extra}.items():c.tile_disk.write(k,v)
            await c.activate(old)
            c._mode_windows={'walking,stationary':frozenset(old)}
            c.last_result={'travel_modes':['car','stationary']}
            c.car_modes=[False,False]
            result,checked,reason=await c.search_tiles([a,b])
            self.assertTrue(checked,reason)
            self.assertTrue(result['within_tolerance'])
            self.assertIn(neighbor,c.coverage().keys)
            self.assertEqual(c.calls,[])
            expected=solve_zone(from_osm(full),[a,b],[5/3.6,0.],100,100,prefer_nearest_target=True)
            self.assertAlmostEqual(result['travel_seconds'],expected['travel_seconds'],places=6)
            # Both positions lie ON the walking network: no straight-line
            # shortcut is permitted in lieu of the actual boundary detour.
            from tile_test.routing import distance
            self.assertAlmostEqual(result['travel_seconds'],sum(distance(x,y) for x,y in ((a,outside_a),(outside_a,outside_b),(outside_b,b)))/(5/3.6),places=6)

    async def test_car_and_taxi_keep_distinct_certified_snapshots_and_windows(self):
        points=[xy(0),xy(300)]
        data=raw([xy(-300),xy(300)],[((1,2),{'maxspeed':'36'})])
        records={KEY:record(KEY,data['elements'])}
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=4000)
            configure(c)
            await c.activate(records)
            groups=SimpleNamespace(members=((0,),(1,)))
            c.uncertainty_key=c.uncertainty_result=None
            car=c.static_mode_key(points,[5.,0.],groups)
            c.remember_mode_snapshot(car,{'boundary_checked':True,'travel_seconds':11.})
            c.remember_mode_window({KEY})
            prev={'travel_modes':['car','stationary'],'mixed_routing_enabled':[False,False]}
            c.set_travel_mode(0,'taxi')
            self.assertTrue(c.mode_changed_since(prev))
            taxi=c.static_mode_key(points,[5.,0.],groups)
            self.assertNotEqual(car,taxi)
            c.remember_mode_snapshot(taxi,{'boundary_checked':True,'travel_seconds':22.})
            c.remember_mode_window({KEY,(KEY[0],KEY[1]+1)})
            self.assertEqual(set(c._mode_snapshots),{car,taxi})
            self.assertEqual(set(c._mode_windows),{'car,stationary','taxi,stationary'})
            self.assertEqual(len(c.mode_window({KEY})),2)
            c.set_travel_mode(0,'car')
            self.assertEqual(c.mode_window({KEY}),frozenset({KEY}))
            self.assertEqual(c.restore_mode_snapshot(car)[1]['travel_seconds'],11.)
            c.set_travel_mode(0,'taxi')
            self.assertEqual(c.restore_mode_snapshot(taxi)[1]['travel_seconds'],22.)

    async def test_short_switch_outside_pbf_preserves_old_cache_window(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            configure(c)
            c.pbf_provider.coverage_mask=lambda boxes:[False]*len(boxes)
            keys={(KEY[0],KEY[1]+j) for j in range(-12,13)}
            self.assertEqual(await c.local_working_set(keys,[xy(0),xy(24)],mode_changed=True),keys)

    async def test_short_trip_trims_large_window_without_mode_change_or_contraction(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            configure(c)
            pts=[xy(0),xy(10)]
            c._local_window_anchor=tuple(pts)
            c._local_window_peak_span=10.
            keys={(KEY[0],KEY[1]+j) for j in range(-20,21)}
            self.assertEqual(await c.local_working_set(keys,pts),{KEY})
            # A large legitimate detour can still be found. Do not discard
            # that footprint again on each refresh in the same seed cell.
            self.assertEqual(await c.local_working_set(keys,pts),keys)
