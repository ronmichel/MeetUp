"""Budget diagnostics, startup recovery and applicable timestamps (0.2.6)."""
import asyncio
from datetime import datetime, timedelta, timezone
from pathlib import Path
import json
import tempfile
import time
import types
import unittest
from unittest.mock import AsyncMock, patch

import test_tiles as fixtures
import test_tenth_audit as movement_fixtures
from test_second_audit import load_ui
from test_static_departure_plan import route, NOW
from test_proximity import BASE, east
from tile_test.const import DEFAULTS, MIB, STATUSES, entry_settings
from tile_test.search import point_tile
from tile_test.tiles import tile_bbox


class BudgetTests(unittest.IsolatedAsyncioTestCase):
    def test_default_preserves_explicit_limit(self):
        self.assertEqual(DEFAULTS['daily_requests'], 24)
        for n in (2,3,4):
            self.assertEqual(entry_settings({'person_count':n},{})['daily_requests'],24)
            self.assertEqual(entry_settings({'person_count':n,'daily_requests':12},{})['daily_requests'],12)
            self.assertEqual(entry_settings({'person_count':n},{'daily_requests':36})['daily_requests'],36)

    async def test_all_constraints_and_exact_rolling_release(self):
        mod=fixtures.get_coordinator()
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            t=1_800_000_000.
            c.settings.update(daily_requests=2,daily_mib=1)
            c.fetch_times=[t-86401,t-20,t-50,t-100]  # unsorted, over current limit
            c.downloads=[[t-10,MIB//2],[t-90,MIB//2],[t-100,MIB//2]]
            c.next_fetch=t+300
            expected={'request_budget':t-50+86400,'download_budget':t-90+86400,'cooldown':t+300}
            self.assertEqual(c.http_blockers(t),expected)
            with patch.object(mod.time,'time',return_value=t):
                meta=c.map_metadata()
            self.assertEqual(meta['overpass_next_fetch_at'],datetime.fromtimestamp(expected['request_budget'],timezone.utc).isoformat())
            self.assertEqual(meta['overpass_block_reason'],'request_budget')
            self.assertEqual(set(meta['overpass_block_reasons']),set(expected))
            self.assertEqual(meta['overpass_budget_limit_requests'],2)
            self.assertTrue(c.http_blocked(expected['request_budget']-.001))
            self.assertFalse(c.http_blocked(expected['request_budget']))
            self.assertEqual(c.http_blockers(expected['request_budget']),{})
            # A server Retry-After may be later than both budget expirations.
            c.next_fetch=t+86400
            with patch.object(mod.time,'time',return_value=t):
                self.assertEqual(c.map_metadata()['overpass_block_reason'],'cooldown')

    async def test_request_and_byte_deferral_do_not_charge_or_call_network(self):
        for kind in ('request_budget','download_budget','cooldown'):
            with self.subTest(kind=kind):
                c,mod=fixtures.DownloadTests().make(200,b'{"elements":[]}')
                now=time.time()
                c.settings.update(daily_requests=2,daily_mib=1)
                if kind=='request_budget': c.fetch_times=[now]*2
                elif kind=='download_budget': c.downloads=[[now,MIB]]
                else: c.next_fetch=now+60
                before=list(c.fetch_times)
                with self.assertRaises(mod.FetchDeferred):
                    await c.download_tile(tile_bbox(point_tile(BASE)))
                self.assertEqual(c.session.calls,0)
                self.assertEqual(c.fetch_times,before)
                self.assertEqual(c.fetch_failures,0)

    async def test_missing_seed_and_release_retry(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=movement_fixtures.MovementRegressionTests().make(td)
            mod=fixtures.get_coordinator()
            c.settings['daily_requests']=2
            c.fetch_times=[time.time()-10,time.time()-20]
            c.bookkeeping_loaded=True
            original=c.download_tile
            c.download_tile=type(c).download_tile.__get__(c)
            # Missing seed, no HTTP call can happen; no session is needed.
            out=await c._refresh_locked()
            self.assertEqual(out['status'],'waiting_for_request_budget')
            self.assertEqual(out['tiles_missing_start'],1)
            self.assertFalse(out['route_available'])
            self.assertTrue(out['search_pending'])
            self.assertEqual(out['overpass_block_reason'],'request_budget')
            self.assertIsNotNone(out['overpass_next_fetch_at'])
            # Unchanged locations must reuse while blocked, then resume.
            orig_search=c.search_tiles
            c.search_tiles=AsyncMock(wraps=orig_search)
            await c._refresh_locked()
            c.search_tiles.assert_not_awaited()
            c.fetch_times=[time.time()-86401]*2
            c.download_tile=original
            out=await c._refresh_locked()
            c.search_tiles.assert_awaited_once()
            self.assertTrue(out['route_available'])
            self.assertEqual(out['tiles_missing_start'],0)
            self.assertIsNone(out['overpass_block_reason'])

    def test_status_sensor_and_diagnostics_keep_valid_route_status(self):
        mod=fixtures.get_coordinator();_,sensor,_=load_ui()
        c=types.SimpleNamespace(trackers=['a','b'],data={})
        entry=types.SimpleNamespace(entry_id='e',title='MeetUp')
        ent=sensor.MeetingStatus(c,entry)
        for block,expected in [('request_budget','waiting_for_request_budget'),('download_budget','waiting_for_download_budget'),('cooldown','waiting_for_overpass')]:
            raw={'status':'not_available','reason':'Daily Overpass request budget reached','search_pending':True,'overpass_block_reason':block,'overpass_next_fetch_at':NOW.isoformat()}
            c.data=mod.publication_data(raw)
            self.assertEqual(ent.native_value,expected)
            self.assertEqual(ent.extra_state_attributes['reason'],raw['reason'])
            self.assertEqual(ent.extra_state_attributes['overpass_next_fetch_at'],NOW.isoformat())
            c.data=mod.publication_data({**raw,'status':'provisional','individual_seconds':[90,120]})
            self.assertEqual(ent.native_value,expected)
            c.data=mod.publication_data({**raw,'status':'no_common_path','search_pending':False})
            self.assertEqual(ent.native_value,'no_common_path')
        c.data=mod.publication_data({**raw,'reason':'Invalid GPS coordinate'})
        self.assertEqual(ent.native_value,'not_available')


class StartupTests(unittest.IsolatedAsyncioTestCase):
    async def test_immediate_once_when_last_tracker_ready(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=movement_fixtures.MovementRegressionTests().make(td)
            saved=dict(c.hass.states);c.hass.states.clear()
            c.data={'status':'waiting_for_gps'}
            c._maintenance_lock=asyncio.Lock()
            c._gps_ready_refresh_pending=False
            pending=[]
            c.config_entry=types.SimpleNamespace(async_create_background_task=lambda hass,coro,name:pending.append((coro,name)))
            c.async_refresh=AsyncMock();c.async_request_refresh=AsyncMock()
            for i,t in enumerate(c.trackers):
                c.hass.states[t]=saved[t]
                event=types.SimpleNamespace(data={'entity_id':t,'old_state':None,'new_state':saved[t]})
                c._changed(event)
                self.assertEqual(len(pending),int(i==len(c.trackers)-1))
            c._changed(event) # burst while immediate refresh is queued
            self.assertEqual(len(pending),1)
            await pending.pop()[0]
            c.async_refresh.assert_awaited_once();c.async_request_refresh.assert_not_awaited()
            self.assertFalse(c._gps_ready_refresh_pending)
            # Regular tracking still uses the standard debouncer.
            c.data={'status':'optimal_model'}
            c._changed(event)
            await pending.pop()[0]
            c.async_request_refresh.assert_awaited_once()

    async def test_gps_ready_does_not_bypass_age_or_active_refresh(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=movement_fixtures.MovementRegressionTests().make(td)
            c.data={'status':'waiting_for_gps'};c.settings['max_gps_age_seconds']=30
            c._maintenance_lock=asyncio.Lock();c._gps_ready_refresh_pending=True
            c.async_refresh=AsyncMock();c.async_request_refresh=AsyncMock()
            state=c.hass.states[c.trackers[-1]]
            state.last_updated=now-timedelta(seconds=60)
            self.assertFalse(c.gps_ready())
            self.assertEqual(c.gps_readiness(),{'gps_ready_count':2,'gps_missing_sources':[],'gps_stale_sources':[3]})
            await c.refresh_gps_ready()
            c.async_refresh.assert_not_awaited()
            state.last_updated=now
            self.assertTrue(c.gps_ready())
            async with c._maintenance_lock:
                await c.refresh_gps_ready()
            c.async_request_refresh.assert_awaited_once();c.async_refresh.assert_not_awaited()
            self.assertFalse(c._gps_ready_refresh_pending)

    async def test_expected_missing_gps_without_traceback_and_quiet_recheck(self):
        with tempfile.TemporaryDirectory() as td:
            c,now=movement_fixtures.MovementRegressionTests().make(td)
            mod=fixtures.get_coordinator()
            c.log=types.MethodType(type(c).log,c)
            c.entry_tag='test';c.run_number=0
            saved=c.hass.states.pop(c.trackers[0])
            with self.assertLogs(mod._LOGGER,level='DEBUG') as log:
                out=await c._refresh_locked()
            self.assertEqual(out['status'],'waiting_for_gps')
            self.assertEqual(out['gps_ready_count'],2)
            self.assertEqual(out['gps_missing_sources'],[1])
            self.assertEqual(out['gps_stale_sources'],[])
            self.assertTrue(any('status=waiting_for_gps' in r.getMessage() and 'gps_missing=[1]' in r.getMessage() for r in log.records))
            self.assertFalse(any(r.exc_info for r in log.records))
            c.hass.states[c.trackers[0]]=saved
            with self.assertLogs(mod._DETAIL_LOGGER.logger,level='DEBUG') as log:
                out=await c._refresh_locked()
            self.assertTrue(out['route_available'])
            self.assertEqual(sum(' accepted:' in r.getMessage() for r in log.records),len(c.trackers))
            self.assertFalse(c._quiet_gps_read)


class TimestampStatusTests(unittest.TestCase):
    def test_native_timestamps_only_available_when_applicable(self):
        mod=fixtures.get_coordinator();_,sensor,_=load_ui()
        c=types.SimpleNamespace(trackers=['a','b','c','d'],data={})
        e=types.SimpleNamespace(entry_id='e',title='MeetUp')
        meeting=sensor.MeetingTimestamp(c,e)
        departures=[sensor.DepartureTimestamp(c,e,i) for i in range(4)]
        for duration in (0,8,60):
            c.data=mod.add_schedule(route([duration]*4),NOW)
            self.assertTrue(all(not entity.available and entity.native_value is None for entity in [meeting,*departures]))
        c.data=mod.add_schedule(route([900,1500,1470,0],[5,5,5,0]),NOW)
        self.assertTrue(meeting.available)
        self.assertEqual([d.available for d in departures],[True,False,False,False])
        self.assertTrue(all(not d._attr_entity_registry_enabled_default for d in [meeting,*departures]))
        c.data={'meeting_timestamp':'bad'}
        self.assertFalse(meeting.available)

    def test_status_translations(self):
        root=Path(__file__).resolve().parents[1]/'custom_components/meetup'
        for path in ('strings.json','translations/en.json','translations/de.json'):
            d=json.loads((root/path).read_text())
            self.assertEqual(set(d['entity']['sensor']['status']['state']),set(STATUSES))
