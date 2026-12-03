"""Regression cases from the v0.3.3 external review, applied to v0.3.4."""
import json
import math
import os
import struct
import time
import types
import unittest
import zlib
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch

import test_tiles as fixtures
from test_traffic import (BASE, CAP, Feature, Matcher, Tile, Session, Response,
                          chunk, east, field, profiles, raw, solve_profiles, xyz)
from test_result_publication import example
from tile_test.routing import interpolate
from tile_test.traffic.client import Client, shared_client, release_client, ttl
from tile_test.traffic.mvt import value
from tile_test.traffic.png import decode
from tile_test.traffic.matching import green_both_sides, green_rows, pixel, raster_green_at
from test_green_raster import straight, GREEN


class ReviewTests(unittest.TestCase):
    def test_speed_cap_ulp_partial_overlay(self):
        # Find a real geodesic length with the reported operation-order ULP.
        for n in range(1,100):
            a,b=BASE,east(BASE,n+.3)
            pp=profiles(raw([a,b],[((1,2),{'maxspeed':'160'})]));arc=pp['car'].arcs[0]
            if arc.base_time_s < arc.length*3.6/160: break
        else: self.fail('no ULP witness')
        t=arc.base_time_s
        args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
        r,_=solve_profiles(**args,car_times={(0,True):1.5*t},car_pieces={(0,True):((0.,.5,t),(.5,1.,2*t))})
        self.assertAlmostEqual(r['travel_seconds'],1.5*t,places=6)
        with self.assertRaises(ValueError): solve_profiles(**args,car_times={(0,True):t*.999})

    def test_buffered_congestion_and_closure_never_disappear(self):
        a,b=BASE,east(BASE,100);p=profiles(raw([a,b],[((1,2),{'maxspeed':'100'})]))['car'];m=Matcher(p)
        tile=xyz(a);z,x,y=tile;other=(z,x+1,y)
        for v,closed in [(10.1,False),(100.,False),(0.,True)]:
            features=[Feature((a,b),'residential',.1,10.,False,True),Feature((a,b),'residential',None,v,closed,True)]
            entries={t:Tile((f,),time.monotonic()+100) for t,f in zip((tile,other),features)}
            for vectors in (entries,dict(reversed(list(entries.items())))):
                obs,_,_,_=m.observations(vectors,{})
                if closed: self.assertEqual(obs[0,True].estimate,math.inf)
                else: self.assertAlmostEqual(obs[0,True].estimate,p.arcs[0].base_time_s*10,places=9)
                self.assertEqual(obs[0,False].estimate,p.arcs[0].base_time_s)
        # Only a short overlap with an open line must not erase a closure.
        entries={tile:Tile((Feature((a,interpolate(a,b,.6)),'residential',0.,0.,True,True),Feature((interpolate(a,b,.59),b),'residential',1.,100.,False,True)),100.)}
        self.assertEqual(m.observations(entries,{})[0][0,True].estimate,math.inf)

    def test_small_junction_gap_is_explicit_osm_fallback_not_observed(self):
        a,b=BASE,east(BASE,100);c=east(b,100);d=(b[0]+.001,b[1]);p=profiles(raw([a,b,c,d],[((1,2,3),{}),((2,4),{})]))['car'];m=Matcher(p)
        f=Feature((a,interpolate(a,b,.98)),'unclassified',.5,15.,False,True)
        o=m.observations({xyz(a):Tile((f,),100.)},{})[0][0,True]
        self.assertEqual(o.state,'vector');self.assertAlmostEqual(sum(h-l for l,h in o.covered),.98,places=4)
        f=Feature((a,interpolate(a,b,.9)),'unclassified',.5,15.,False,True)
        self.assertEqual(m.observations({xyz(a):Tile((f,),100.)},{})[0][0,True].state,'vector_fallback')
        # Similar classes alone do not authorize a closure.
        f=Feature((a,b),'unclassified',0.,0.,True,True)
        self.assertNotEqual(m.observations({xyz(a):Tile((f,),100.)},{})[0][0,True].estimate,math.inf)
        # Small interior holes now use the explicit bounded OSM fallback.
        fs=(Feature((a,interpolate(a,b,.49)),'residential',.5,15.,False,True),Feature((interpolate(a,b,.51),b),'residential',.5,15.,False,True))
        o=m.observations({xyz(a):Tile(fs,100.)},{})[0][0,True]
        self.assertEqual(o.state,'vector')
        self.assertAlmostEqual(sum(h-l for l,h in o.fallback),.02,places=4)
        # Larger internal gaps are also explicit OSM fallback.
        fs=(Feature((a,interpolate(a,b,.45)),'residential',.5,15.,False,True),Feature((interpolate(a,b,.55),b),'residential',.5,15.,False,True))
        self.assertEqual(m.observations({xyz(a):Tile(fs,100.)},{})[0][0,True].state,'vector_fallback')

    def test_legacy_two_way_raster_never_assigns_directional_speed(self):
        a,b=BASE,east(BASE,200);p=profiles(raw([a,b],[((1,2),{})]))['car'];m=Matcher(p)
        for rgb in ((251,45,9,255),(42,229,123,255)):
            obs,pieces,_,_=m.observations({}, {xyz(a):Tile(bytes(rgb)*512*512,100.)})
            self.assertEqual({o.state for o in obs.values()},{'raster_unknown'})
            self.assertEqual(m.cost_overlay(obs,pieces),({},{}))

    def test_green_one_sided_visual_coverage_requires_vector(self):
        args,tile=straight();m=Matcher(args['profiles']['car']);point=args['points'][0]
        px,py=pixel(point,tile);row=int(py)
        image=bytearray(512*512*4)
        for y in (row,row+1,row+2):
            image[y*2048:(y+1)*2048]=GREEN[:2048]
        data=bytes(image);rows={tile:green_rows(data)}
        self.assertTrue(raster_green_at({tile:Tile(data,100.)},tile,point,rows))
        self.assertFalse(green_both_sides(tile,point,(0.,1.),rows))
        obs,_,_,_=m.observations({}, {tile:Tile(data,100.)},green_only=True)
        self.assertEqual({o.state for o in obs.values()},{'raster_needs_vector'})
        obs,_,_,_=m.observations({}, {tile:Tile(GREEN,100.)},green_only=True)
        self.assertEqual({o.state for o in obs.values()},{'raster_green'})

    def test_freeflow_estimate_does_not_publish_false_upper_bound(self):
        mod=fixtures.get_coordinator()
        raw=example(traffic_status='unavailable',traffic_reason='no_api_key',traffic_path_states={'unknown':5},lower_bound_seconds=60.,upper_bound_seconds=120.)
        out=mod.publication_data(raw)
        self.assertTrue(out['traffic_data_incomplete'])
        self.assertTrue(out['route_available'])
        self.assertEqual(out['status'],'traffic_api_key_missing')
        self.assertEqual(out['travel_seconds'],raw['travel_seconds'])
        for k in ('upper_bound_seconds','upper_bound_minutes','optimality_gap_seconds'):
            self.assertIsNone(out.get(k))

    def test_evaluated_vector_fallback_keeps_conditional_certificate(self):
        mod=fixtures.get_coordinator()
        from tile_test.presentation import mark_incomplete_traffic
        for state in ('unmonitored','vector_fallback'):
            out=dict(traffic_enabled=[True],route_available=True,status='provisional',
                     traffic_status='vector_model',traffic_path_states={state:2},
                     traffic_path_osm_gap_fallback_m=2.,traffic_path_model_complete=True,
                     traffic_model_within_tolerance=True,within_tolerance=True,
                     upper_bound_seconds=120.,optimality_gap_seconds=2.)
            mark_incomplete_traffic(out)
            self.assertFalse(out['traffic_data_incomplete'])
            self.assertTrue(out['within_tolerance'])
            self.assertEqual(out['upper_bound_seconds'],120.)
            self.assertEqual(out['optimality_gap_seconds'],2.)

    def test_incomplete_traffic_preserves_actionable_status(self):
        mod=fixtures.get_coordinator()
        for reason,status in (('no_api_key','traffic_api_key_missing'),
                              ('http_401','traffic_auth_failed'),
                              ('budget_exhausted','waiting_for_traffic_budget'),
                              ('backoff','waiting_for_traffic_retry')):
            with self.subTest(reason=reason):
                out=mod.publication_data(example(status='provisional',traffic_status='unavailable',
                    traffic_reason=reason,traffic_path_states={'unknown':5}))
                self.assertTrue(out['traffic_data_incomplete'])
                self.assertEqual(out['status'],status)

    def test_gps_jitter_uses_traffic_map_stability(self):
        mod=fixtures.get_coordinator();c=object.__new__(mod.MeetingCoordinator)
        c.settings={'person_count':3,'movement':5};c.trackers=['a','b','c'];c.last_points=[(0,0),(0,.01),(0,.02)];c.last_accuracy=[4]*3
        c.last_result={'within_tolerance':False,'traffic_map_model_within_tolerance':True,'search_pending':False,'routing_groups':[[1],[2],[3]],'speeds_kmh':[5.,5.,5.]};c.log=lambda *args:None
        calls=[]
        def schedule(hass,coro,name): calls.append(name);coro.close()
        c.config_entry=types.SimpleNamespace(async_create_background_task=schedule)
        async def refresh(): pass
        c.async_request_refresh=refresh
        def state(lon): return types.SimpleNamespace(state='home',attributes={'latitude':0,'longitude':lon,'gps_accuracy':4})
        c.hass=types.SimpleNamespace(states={'b':state(.01),'c':state(.02)})
        def event(lon): return types.SimpleNamespace(data={'entity_id':'a','old_state':state(0),'new_state':state(lon)})
        c._changed(event(.00002));self.assertEqual(calls,[])
        c._changed(event(.00006));self.assertEqual(len(calls),1)
        c.last_result['search_pending']=True;c._changed(event(.00002));self.assertEqual(len(calls),2)

    def test_ttl_remaining_before_local_cap_and_naive_date(self):
        self.assertEqual(ttl({'Cache-Control':'max-age=300','Age':'70'},60),60)
        self.assertEqual(ttl({'Cache-Control':'max-age=300','Age':'270'},60),30)
        now=datetime(2026,11,27,12,1,tzinfo=timezone.utc).timestamp()
        old=os.environ.get('TZ')
        try:
            os.environ['TZ']='Europe/Berlin';time.tzset()
            self.assertEqual(ttl({'Cache-Control':'max-age=300','Date':'Fri, 27 Nov 2026 12:00:00 -0000'},300,now),240)
        finally:
            if old is None: os.environ.pop('TZ',None)
            else: os.environ['TZ']=old
            time.tzset()

    def test_signed_mvt_int64(self):
        for n in (-1,-(1<<63),0,(1<<63)-1):
            self.assertEqual(value(field(4,n% (1<<64),0)),n)
        self.assertEqual(value(field(5,(1<<64)-1,0)),(1<<64)-1)

    def test_grayscale_empty_png_variants(self):
        for depth,ctype,rows,extra,expected in [
            (1,0,(b'\0'+b'\0'*64)*512,chunk(b'tRNS',b'\0\0'),b'\0\0\0\0'),
            (8,0,(b'\0'+b'\x7f'*512)*512,chunk(b'tRNS',b'\0\x7f'),b'\x7f\x7f\x7f\0'),
            (8,4,(b'\0'+b'\x7f\0'*512)*512,b'',b'\x7f\x7f\x7f\0')]:
            h=struct.pack('>IIBBBBB',512,512,depth,ctype,0,0,0)
            data=b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',h)+extra+chunk(b'IDAT',zlib.compress(rows))+chunk(b'IEND',b'')
            self.assertEqual(decode(data),expected*512*512)

    def test_translation_options(self):
        p=Path(__file__).resolve().parents[1]/'custom_components/meetup'
        for name in ('strings.json','translations/en.json','translations/de.json'):
            d=json.loads((p/name).read_text());self.assertEqual(set(d['selector']['traffic_strategy']['options']),{'hybrid','vector','raster','raster_first'})


class SharedClientReviewTests(unittest.IsolatedAsyncioTestCase):
    async def test_live_shared_limits_and_reset_day_change(self):
        hass=types.SimpleNamespace(data={});store=fixtures.FakeStore();wall=datetime(2026,11,20,tzinfo=timezone.utc).timestamp()
        def attach(entry,limit,day): return shared_client(hass,None,'key',lambda _:store,{'traffic_vector_limit':limit,'traffic_reset_day':day},entry_id=entry)
        c=attach('a',3,1);self.assertIs(c,attach('b',1,1));c.wall=lambda:wall
        self.assertTrue(await c.reserve('vector',3,1));self.assertFalse(await c.reserve('vector',3,1))
        release_client(hass,c,'b');self.assertEqual(c.limits['vector'],3)
        attach('b',5,10)
        with self.assertRaises(ValueError): await c.reserve('vector',3,1)
        release_client(hass,c,'a');attach('a',5,10)
        self.assertTrue(await c.reserve('vector',5,10));self.assertEqual(c.used['vector'],2);self.assertEqual(store.data['day'],10)
        c.disabled=True;release_client(hass,c,'a');attach('a',5,10);self.assertFalse(c.disabled)
        release_client(hass,c,'a');release_client(hass,c,'b');self.assertEqual(hass.data['meetup_traffic_clients'],{})
        self.assertEqual(store.data['used']['vector'],2)

    async def test_shared_http_cache_retains_longer_validity(self):
        c=Client(Session([Response(b'',headers={'Cache-Control':'max-age=300','Age':'70'})]),fixtures.FakeStore(),'key')
        t=xyz(BASE)
        try:
            entry,status=await c.fetch('vector',t,{'traffic_ttl':60});self.assertEqual(status,'downloaded')
            self.assertAlmostEqual(entry.expires-entry.received,60)
            longer=c.get('vector',t,300);self.assertAlmostEqual(longer.expires-longer.received,230)
        finally:
            if c._purge_handle: c._purge_handle.cancel()
