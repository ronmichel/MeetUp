"""Mode transitions, restore ordering and concurrent refresh regressions."""
import asyncio
import itertools
import tempfile
import types
import unittest
from unittest.mock import AsyncMock

import test_tiles as fixtures
import test_ninth_audit as gps_tests
from test_proximity import BASE, east
from test_second_audit import load_ui
from tile_test.driving import CAR_CAP_KMH


def init_modes(c, count=3, default=None):
    c.settings['person_count'] = count
    c.car_modes = [False] * count
    c.stationary_modes = list(default or (False,) * count)
    c._mode_defaults = tuple(c.stationary_modes)
    c._mode_listeners = set()
    c._explicit_modes = set()
    c._restored_modes = {}
    c._mode_snapshot = None
    c._mode_refresh_task = None
    c._mode_started = False
    c._mode_generation = 0
    c._maintenance_lock = asyncio.Lock()
    c.config_entry = types.SimpleNamespace(async_create_background_task=lambda hass, coro, name: asyncio.create_task(coro))
    return c


class ModeTests(unittest.IsolatedAsyncioTestCase):
    def test_modes_independent_and_mutually_exclusive(self):
        for n in (2, 3, 4):
            with tempfile.TemporaryDirectory() as td:
                c, _ = fixtures.CoordinatorTests().make(td)
                init_modes(c, n)
                c.settings.update({f'speed_{i+1}': 1 + i for i in range(n)})
                notifications = []
                remove = c.add_mode_listener(lambda: notifications.append(c.requested_modes()))
                for i in range(n):
                    c.set_mode(i, 'stationary', True)
                    self.assertEqual(c.model_speeds()[i], 0)
                    c.set_mode(i, 'car', True)
                    self.assertEqual(c.model_speeds()[i], CAR_CAP_KMH)
                    self.assertFalse(c.stationary_modes[i])
                    c.set_mode(i, 'stationary', False)  # no-op, do not turn off car
                    self.assertTrue(c.car_modes[i])
                    c.set_mode(i, 'stationary', True)
                    self.assertFalse(c.car_modes[i])
                    c.set_mode(i, 'car', False)  # no-op, do not turn off stationary
                    self.assertTrue(c.stationary_modes[i])
                    c.set_mode(i, 'stationary', False)
                    self.assertEqual(c.model_speeds()[i], i+1)
                self.assertEqual(len(notifications), 4*n)
                self.assertEqual(c.requested_modes(), ('walking',)*n)
                remove(); c.set_mode(0, 'car', True)
                self.assertEqual(len(notifications), 4*n)

    def test_restore_order_independence_and_old_zero_default(self):
        for default, car, stationary in itertools.product((False, True), (None, False, True), (None, False, True)):
            for order in itertools.permutations(('car', 'stationary')):
                with tempfile.TemporaryDirectory() as td:
                    c, _ = fixtures.CoordinatorTests().make(td)
                    init_modes(c, default=(default, False, False))
                    values = {'car': car, 'stationary': stationary}
                    for mode in order:
                        c.restore_mode(0, mode, values[mode])
                    expected = 'stationary' if stationary is True else 'car' if car is True else 'stationary' if default and stationary is None else 'walking'
                    self.assertEqual(c.requested_modes()[0], expected)
                    self.assertFalse(c.car_modes[0] and c.stationary_modes[0])
                    c.set_mode(0, 'car', True)
                    c.restore_mode(0, 'stationary', True)  # late restoration cannot undo command
                    self.assertEqual(c.requested_modes()[0], 'car')

    async def test_switch_does_not_wait_for_maintenance_lock(self):
        with tempfile.TemporaryDirectory() as td:
            c, _ = fixtures.CoordinatorTests().make(td)
            init_modes(c)
            c._mode_started = True
            started = asyncio.Event(); release = asyncio.Event(); seen = []
            async def refresh():
                async with c._maintenance_lock:
                    seen.append(c.requested_modes()); started.set()
                    await release.wait()
            c.async_refresh = refresh
            async with c._maintenance_lock:
                c.set_mode(0, 'car', True)
                task = c._mode_refresh_task
                c.set_mode(0, 'stationary', True)
                self.assertEqual(c.requested_modes()[0], 'stationary')
                self.assertIs(c._mode_refresh_task, task)
                self.assertFalse(started.is_set())
            await started.wait()
            c.set_mode(1, 'car', True)
            self.assertEqual(c.requested_modes(), ('stationary','car','walking'))
            release.set(); await task
            self.assertEqual(seen[-1], c.requested_modes())
            self.assertEqual(len(seen), 2)

    async def test_inflight_download_uses_frozen_modes_discards_old_route(self):
        with tempfile.TemporaryDirectory() as td:
            pts = [east(100), east(300), east(600)]
            c = init_modes(gps_tests.GPSTests().make(td, pts, [5]*3))
            c._mode_started = True
            started = asyncio.Event(); release = asyncio.Event(); published = []
            orig = c.download_tile
            async def download(b):
                started.set(); await release.wait()
                self.assertEqual(c.physical_modes(), ('walking',)*3)
                self.assertEqual(c.requested_modes(), ('walking','walking','stationary'))
                return await orig(b)
            c.download_tile = download
            async def refresh():
                result = await c._async_update_data(); published.append(result); return result
            c.async_refresh = refresh
            old = asyncio.create_task(refresh())
            await started.wait()
            c.set_mode(2, 'stationary', True)
            task = c._mode_refresh_task
            self.assertEqual(c.requested_modes()[2], 'stationary')
            release.set(); await old; await task
            self.assertEqual(published[0]['status'], 'initializing')
            self.assertFalse(published[0]['route_available'])
            self.assertEqual(published[-1]['travel_modes'], ['walking','walking','stationary'])
            self.assertEqual(published[-1]['individual_seconds'][2], 0)
            self.assertEqual((published[-1]['latitude'], published[-1]['longitude']), pts[2])
            self.assertEqual(len(c.calls), 1)
            self.assertIsNone(c._mode_snapshot)

    def test_walking_range_strict(self):
        flow, _, _ = load_ui()
        d={'person_count':2, 'tracker_1':'person.a','tracker_2':'person.b','endpoint':'https://example.org/api'}
        for value in (0, .99, -1, 12.01, True, float('inf'), float('nan')):
            self.assertEqual(flow.validate({**d, 'speed_1':value}), {'speed_1':'invalid_speed'})
        for value in (1, 5.5, 12):
            self.assertEqual(flow.validate({**d, 'speed_1':value}), {})

    def test_existing_zero_speed_becomes_stationary_default(self):
        with tempfile.TemporaryDirectory() as td:
            c, _ = fixtures.CoordinatorTests().make(td)
            c.person_count = 3
            c.settings['speed_1'] = 0
            c.settings['speed_2'] = 7
            c._init_modes()
            self.assertEqual(c.requested_modes(), ('stationary','walking','walking'))
            self.assertEqual(c.speed_metadata()['walking_speeds_kmh'], [5.,7,5])
            c.restore_mode(0, 'stationary', False)
            self.assertEqual(c.model_speeds(), (5.,7,5))

    async def test_aba_change_during_refresh_still_requests_latest_result(self):
        with tempfile.TemporaryDirectory() as td:
            c, _ = fixtures.CoordinatorTests().make(td)
            init_modes(c); c._mode_started = True
            started = asyncio.Event(); release = asyncio.Event(); calls = []
            async def refresh():
                calls.append(c.requested_modes()); started.set(); await release.wait()
            c.async_refresh = refresh
            c.set_mode(0, 'car', True)
            await started.wait(); task = c._mode_refresh_task
            c.set_mode(0, 'stationary', True)
            c.set_mode(0, 'car', True)
            release.set(); await task
            self.assertEqual(calls, [('car','walking','walking')]*2)

    async def test_stationary_conflict_and_release_without_map(self):
        with tempfile.TemporaryDirectory() as td:
            pts = [BASE, east(100), east(600)]
            c = init_modes(gps_tests.GPSTests().make(td, pts, [5]*3))
            c.set_mode(0,'stationary',True); c.set_mode(2,'stationary',True)
            data = await c._async_update_data()
            self.assertEqual(data['status'],'stationary_conflict')
            self.assertEqual(data['stationary_persons'],[1,3])
            self.assertEqual(c.calls,[])
            c.set_mode(2,'stationary',False)
            data = await c._async_update_data()
            self.assertEqual(data['stationary_persons'],[1])
            self.assertEqual((data['latitude'],data['longitude']),pts[0])
            self.assertEqual(data['individual_seconds'][0],0)

class SnapDiagnosticTests(unittest.IsolatedAsyncioTestCase):
    async def test_grouped_snap_diagnostics_success_and_failure(self):
        from test_local_snap_recovery import island, xy, KEY
        import time
        from test_variable_people import CoordinatorTests
        for gap in (25,150):
            with tempfile.TemporaryDirectory() as td:
                raw, points = island(gap)
                pts = [points[0], xy(-299), points[1], points[2]]
                c = CoordinatorTests().make(td, pts, [4]*4, raw)
                c.tile_disk.write(KEY, fixtures.record(KEY,raw['elements'],when=time.time()))
                data = await c._calculate()
                self.assertEqual(data['routing_groups'],[[1,2],[3],[4]])
                self.assertEqual(len(data['snap_original_m']),4)
                self.assertEqual(data['snap_original_m'][0],data['snap_original_m'][1])
                self.assertEqual(len(c.tile_progress['snap_original_m']),4)
                self.assertEqual(c.calls,[])
                self.assertEqual(data['status']=='optimal_model',gap==25)

class RemovalAndMetadataTests(unittest.IsolatedAsyncioTestCase):
    async def test_remove_only_this_entries_storage(self):
        import importlib
        import sys
        from pathlib import Path
        from unittest.mock import patch
        from tile_test.tile_grid import CACHE_SCHEMA
        mod=fixtures.load_integration()
        removed=[]
        class Store:
            def __init__(self,hass,version,key): self.key=key
            async def async_remove(self): removed.append(self.key)
        storage=types.ModuleType('homeassistant.helpers.storage');storage.Store=Store
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'.storage';path.mkdir()
            own=path/'meetup.mine.tiles';own.mkdir();(own/'one').write_text('a')
            other=path/'meetup.other.tiles';other.mkdir()
            shared=path/'meetup.shared.tiles';shared.mkdir();(shared/'one').write_text('a')
            entries=[types.SimpleNamespace(entry_id='mine'),types.SimpleNamespace(entry_id='other')]
            async def executor(fn): fn()
            hass=types.SimpleNamespace(config=types.SimpleNamespace(path=lambda *p:str(Path(td).joinpath(*p))),async_add_executor_job=executor,data={},config_entries=types.SimpleNamespace(async_entries=lambda _:entries))
            with patch.dict(sys.modules,{'homeassistant.helpers.storage':storage}):
                await mod.async_remove_entry(hass,types.SimpleNamespace(entry_id='mine'))
            self.assertEqual(set(removed),{f'meetup.mine.{CACHE_SCHEMA}','meetup.mine','meetup.mine.xyz13','meetup.mine.budget'})
            self.assertFalse(own.exists());self.assertTrue(other.exists());self.assertTrue(shared.exists())
            entries.pop(0)
            with patch.dict(sys.modules,{'homeassistant.helpers.storage':storage}):
                await mod.async_remove_entry(hass,entries[0])
            self.assertFalse(other.exists());self.assertFalse(shared.exists())

    def test_individual_travel_icon_matches_mode(self):
        _,sensor,_=load_ui()
        c=types.SimpleNamespace(trackers=['a','b'],data={'travel_modes':['stationary','car'],'speeds_kmh':[0,160]})
        entry=types.SimpleNamespace(entry_id='e',title='MeetUp')
        first=sensor.IndividualTime(c,entry,0);second=sensor.IndividualTime(c,entry,1)
        self.assertEqual(first.icon,'mdi:map-marker');self.assertEqual(second.icon,'mdi:car')
        self.assertEqual(first.extra_state_attributes['speed_kmh'],0)
        self.assertIsNone(second.extra_state_attributes['speed_kmh'])
