"""v0.3.0 traffic fixtures; no credentials or network needed."""
import asyncio
import json
import math
import struct
import tempfile
import time
import unittest
import zlib
from datetime import datetime, timezone
from functools import partial
from types import SimpleNamespace
from unittest.mock import patch

import test_tiles as fixtures
from test_car_profile import raw, profiles, east, BASE
from test_mode_switches import init_modes
from tile_test.driving import solve_profiles, CAR_CAP_KMH
from tile_test.routing import distance, interpolate
from tile_test.tile_grid import xyz, pixel_to_latlon
from tile_test.traffic.client import Client, Tile, period, ttl, shared_client
from tile_test.traffic.mvt import decode, Feature
from tile_test.traffic.png import decode as png_decode
from tile_test.traffic.matching import Matcher, vector_factor, segment_overlap, raster_class
from tile_test.traffic.lazy import Run, route, needed
CAP=CAR_CAP_KMH/3.6


def vi(n):
    a=bytearray()
    while n>=128: a.append((n&127)|128);n>>=7
    a.append(n);return bytes(a)


def field(n,v,wire=2):
    return vi(n*8+wire)+(vi(len(v))+v if wire==2 else vi(v) if wire==0 else v)


def zz(n): return n*2 if n>=0 else -2*n-1


def mvt(features):
    keys=[];values=[];out=[]
    for coords,props in features:
        tags=[]
        for k,v in props.items():
            if k not in keys: keys.append(k)
            tags.extend((keys.index(k),len(values)))
            values.append(field(7,int(v),0) if isinstance(v,bool) else field(3,struct.pack('<d',v),1) if isinstance(v,float) else field(1,v.encode()))
        commands=[9,zz(coords[0][0]),zz(coords[0][1]),((len(coords)-1)<<3)|2]
        for a,b in zip(coords,coords[1:]): commands.extend((zz(b[0]-a[0]),zz(b[1]-a[1])))
        out.append(field(2,field(2,b''.join(map(vi,tags)))+field(3,2,0)+field(4,b''.join(map(vi,commands)))))
    layer=field(1,b'Traffic flow')+b''.join(out)+b''.join(field(3,k.encode()) for k in keys)+b''.join(field(4,v) for v in values)+field(5,4096,0)+field(15,2,0)
    return field(3,layer)


def chunk(kind,body): return struct.pack('>I',len(body))+kind+body+struct.pack('>I',zlib.crc32(kind+body)&0xffffffff)


def png(rgb=(42,229,123,255),palette=False):
    if palette:
        head=struct.pack('>IIBBBBB',512,512,1,3,0,0,0)
        rawrows=(b'\0'+b'\0'*64)*512
        extra=chunk(b'PLTE',bytes(rgb[:3])+b'\x00\x00\x00')+chunk(b'tRNS',bytes((rgb[3],0)))
    else:
        head=struct.pack('>IIBBBBB',512,512,8,6,0,0,0)
        rawrows=(b'\0'+bytes(rgb)*512)*512;extra=b''
    return b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',head)+extra+chunk(b'IDAT',zlib.compress(rawrows))+chunk(b'IEND',b'')


class DecodeTests(unittest.TestCase):
    def test_mvt_margin_direction_absolute_and_openlr(self):
        tile=xyz((47.95,56.36))
        data=mvt([([(-409,100),(2048,200),(4505,300)],{'road_category':'primary','absolute_speed':48.,'relative_speed':.96,'road_closure':True,'part_of_two_way_road':True,'openlr':'test'})])
        f,=decode(data,tile)
        self.assertEqual(f.points[0],pixel_to_latlon(*tile,-409,100));self.assertEqual(f.points[-1],pixel_to_latlon(*tile,4505,300))
        self.assertEqual(f.absolute,48);self.assertEqual(f.relative,.96);self.assertTrue(f.closed);self.assertTrue(f.two_way);self.assertEqual(f.openlr,'test')
        self.assertEqual(decode(b'',tile),())
        for bad in (data[:-1],b'\xff'*11,b'\x1a\x01\x00'):
            with self.assertRaises(ValueError): decode(bad,tile)
    def test_png_rgba_and_packed_palette(self):
        for color in ((42,229,123,255),(251,45,9,255),(0,0,0,0)):
            for palette in (False,True): self.assertEqual(png_decode(png(color,palette)),bytes(color)*512*512)
        corrupted=bytearray(png());corrupted[-1]^=1
        with self.assertRaises(ValueError): png_decode(corrupted)
    def test_raster_transparency_and_closure_not_free_flow(self):
        tile=xyz(BASE);p=pixel_to_latlon(*tile,2048,2048)
        for color,expected in (((42,229,123,255),(.75,1.)),((255,193,5,255),(.35,.75)),((251,45,9,255),(.15,.35)),((173,0,0,255),(0.,.15)),((239,244,246,255),None),((42,229,123,128),None)):
            self.assertEqual(raster_class(bytes(color)*512*512,tile,p),expected)
    def test_abs_speed_capped_monotonically(self):
        self.assertAlmostEqual(vector_factor(Feature((),'',.96,48,False,False),80),80/48)
        self.assertEqual(vector_factor(Feature((),'',.96,120,False,False),80),1)
        self.assertEqual(vector_factor(Feature((),'',0.,0.,True,False),80),math.inf)
        self.assertGreater(vector_factor(Feature((),'',0.,0.,False,False),80),1)


class PiecewiseTests(unittest.TestCase):
    def test_partial_forward_and_backward_fixed_target(self):
        a,b=BASE,east(BASE,1000);p=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]));length=p['car'].arcs[0].length;base=length/10
        pieces={(0,True):((0.,.5,base),(.5,1.,base*3)),(0,False):((0.,.5,base*4),(.5,1.,base))}
        totals={(0,True):2*base,(0,False):2.5*base}
        for start,target,expected in ((.25,.75,base),(.75,.25,1.25*base),(.6,.9,.9*base)):
            r,_=solve_profiles(p,[interpolate(a,b,start),interpolate(a,b,target)],['car','stationary'],[CAP,0],10,car_times=totals,car_pieces=pieces)
            self.assertAlmostEqual(r['travel_seconds'],expected,places=4)
    def test_continuous_optimum_uses_piecewise_slope(self):
        a,b=BASE,east(BASE,1000);p=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]));base=p['car'].arcs[0].base_time_s
        # First half slow forward, latter half normal. Both people drive,
        # but only the first uses traffic. Exact equality at x=1/4.
        r,_=solve_profiles(p,[a,b],['car','car'],[CAP,CAP],10,car_times={(0,True):2*base},car_pieces={(0,True):((0.,.5,3*base),(.5,1.,base))},traffic_sources={0})
        self.assertAlmostEqual(r['travel_seconds'],.75*base,places=5)
        self.assertAlmostEqual(distance(a,(r['latitude'],r['longitude']))/p['car'].arcs[0].length,.25,places=5)
    def test_reject_piece_total_and_speed_errors(self):
        a,b=BASE,east(BASE,100);p=profiles(raw([a,b],[((1,2),{})]));base=p['car'].arcs[0].base_time_s
        for pieces in (((0.,.3,base),(.4,1.,base)),((0.,1.,base*2),),((0.,1.,math.nan),)):
            with self.assertRaises(ValueError): solve_profiles(p,[a,b],['car','stationary'],[CAP,0],20,car_times={(0,True):base},car_pieces={(0,True):pieces})
    def test_match_partial_and_direction_isolation(self):
        a,b=BASE,east(BASE,500);p=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))['car'];matcher=Matcher(p);tile=xyz(a)
        entry=Tile((Feature((interpolate(a,b,.25),interpolate(a,b,.75)),'residential',.5,18.,False,True),),time.monotonic()+100)
        obs,pieces,counts,_=matcher.observations({tile:entry},{})
        base=p.arcs[0].base_time_s
        self.assertAlmostEqual(obs[0,True].estimate,base*1.5,places=3);self.assertEqual(obs[0,True].state,'vector_fallback')
        self.assertAlmostEqual(obs[0,False].estimate,base);self.assertEqual(obs[0,False].state,'unmonitored')
        self.assertEqual(len(pieces[0,True]),3)
    def test_parallel_ambiguity_does_not_apply_closure(self):
        a,b=BASE,east(BASE,300);c,d=(a[0]+.00006,a[1]),(b[0]+.00006,b[1])
        p=profiles(raw([a,b,c,d],[((1,2),{}),((3,4),{})]))['car'];m=Matcher(p)
        middle=lambda x,y:((x[0]+y[0])/2,(x[1]+y[1])/2)
        obs,_,_,_=m.observations({xyz(a):Tile((Feature((middle(a,c),middle(b,d)),'residential',0.,0.,True,True),),time.monotonic()+100)},{})
        self.assertEqual(obs[0,True].state,'ambiguous');self.assertEqual(obs[1,True].state,'ambiguous');self.assertTrue(math.isfinite(obs[0,True].estimate))
    def test_closure_endpoint_sliver_at_confirmed_junction_is_not_a_block(self):
        a,b,c=BASE,east(BASE,100),east(BASE,200)
        car=profiles(raw([a,b,c],[((1,2),{}),((2,3),{})]))['car']
        for overhang in (.05,4.):
            end=east(b,overhang)
            # Multiple short segments must be combined before thresholding.
            feature=Feature((a,b,east(b,overhang/2),end),'residential',0.,0.,True,False)
            obs,_,_,_=Matcher(car).observations({xyz(a):Tile((feature,),time.monotonic()+100)},{})
            self.assertEqual(obs[0,True].estimate,math.inf)
            if overhang<3.:
                self.assertEqual(obs[1,True].state,'unmonitored')
                self.assertTrue(math.isfinite(obs[1,True].estimate))
                self.assertTrue(math.isfinite(obs[1,True].hi))
                from tile_test.traffic.optimization import known_arc
                self.assertTrue(known_arc(obs[1,True]))
            else:self.assertEqual(obs[1,True].estimate,math.inf)

    def test_isolated_endpoint_closure_sliver_stays_uncertain(self):
        a,b=BASE,east(BASE,100)
        car=profiles(raw([a,b],[((1,2),{})]))['car']
        feature=Feature((a,east(a,1)),'residential',0.,0.,True,False)
        obs,_,_,_=Matcher(car).observations({xyz(a):Tile((feature,),time.monotonic()+100)},{})
        self.assertEqual(obs[0,True].state,'ambiguous')
        self.assertEqual(obs[0,True].hi,math.inf)

    def test_real_short_interior_closure_is_not_filtered(self):
        a,b=BASE,east(BASE,100)
        car=profiles(raw([a,b],[((1,2),{})]))['car']
        feature=Feature((east(a,40),east(a,41)),'residential',0.,0.,True,False)
        obs,_,_,_=Matcher(car).observations({xyz(a):Tile((feature,),time.monotonic()+100)},{})
        self.assertEqual(obs[0,True].estimate,math.inf)

    def test_raster_fallback_estimate_not_certified(self):
        a,b=BASE,east(BASE,200);p=profiles(raw([a,b],[((1,2),{'oneway':'yes'})]))['car'];m=Matcher(p)
        obs,_,_,_=m.observations({}, {xyz(a):Tile(bytes((251,45,9,255))*512*512,time.monotonic()+100)})
        self.assertEqual(obs[0,True].state,'raster_estimate');self.assertEqual(obs[0,True].hi,math.inf);self.assertGreater(obs[0,True].estimate,obs[0,True].lo)


class Response:
    def __init__(self,data,status=200,headers=None): self.data=data;self.status=status;self.headers=headers or {'Cache-Control':'max-age=120'};self.content=self
    async def __aenter__(self): return self
    async def __aexit__(self,*args): pass
    async def iter_chunked(self,n):
        for i in range(0,len(self.data),n): yield self.data[i:i+n]

class Session:
    def __init__(self,items): self.items=list(items);self.calls=[]
    def get(self,url,**kw):
        self.calls.append((url,kw));return self.items.pop(0)

class ClientTests(unittest.IsolatedAsyncioTestCase):
    def test_ttl_and_period(self):
        self.assertEqual(ttl({'Cache-Control':'public, max-age=120','Age':'20'}),100)
        self.assertEqual(ttl({'Cache-Control':'max-age=999'}),300)
        for h in ({},{'Cache-Control':'no-store,max-age=100'},{'Cache-Control':'max-age=100','Age':'nan'},{'Cache-Control':'max-age=100','Age':'120'}): self.assertEqual(ttl(h),0)
        self.assertEqual(period(datetime(2026,1,3,tzinfo=timezone.utc).timestamp(),5),'2025-12-05')
    async def test_shared_budget_cache_only_restart_and_header(self):
        store=fixtures.FakeStore();session=Session([Response(b'')]);key='secret-test-credential';c=Client(session,store,key);tile=xyz(BASE)
        try:
            a,status=await c.fetch('vector',tile,{'traffic_vector_limit':1});self.assertEqual(status,'downloaded');self.assertIsNotNone(a)
            b,status=await c.fetch('vector',tile,{});self.assertIs(a,b);self.assertEqual(status,'cache_hit')
            url,kw=session.calls[0];self.assertNotIn(key,url);self.assertEqual(kw['headers']['TomTom-Api-Key'],key);self.assertFalse(kw['allow_redirects'])
            self.assertEqual(store.data['used']['vector'],1);self.assertNotIn(key,json.dumps(store.data))
            d=Client(session,store,key)
            self.assertEqual((await d.fetch('vector',tile,{'traffic_vector_limit':1}))[1],'budget_exhausted')
            self.assertEqual((await d.fetch('raster',tile,{},cache_only=True))[1],'cache_only');self.assertEqual(len(session.calls),1)
            hass=SimpleNamespace(data={});self.assertIs(shared_client(hass,session,key,lambda _:store),shared_client(hass,session,key,lambda _:fixtures.FakeStore()))
        finally:
            if c._purge_handle: c._purge_handle.cancel()
    async def test_errors_count_and_redaction(self):
        c=Client(Session([Response(b'private credential',403)]),fixtures.FakeStore(),'private credential')
        with self.assertLogs('tile_test.traffic.client',level='WARNING') as captured:
            self.assertEqual((await c.fetch('vector',xyz(BASE),{}))[1],'http_403')
        self.assertNotIn('private credential',' '.join(captured.output));self.assertEqual(c.used['vector'],1)
        self.assertEqual((await c.fetch('raster',xyz(BASE),{}))[1],'auth_disabled')
    async def test_raster_has_own_budget_and_no_store_rejected(self):
        c=Client(Session([Response(png()),Response(b'',headers={'Cache-Control':'no-store'})]),fixtures.FakeStore(),'key');tile=xyz(BASE)
        try:
            r,status=await c.fetch('raster',tile,{'traffic_vector_limit':0,'traffic_raster_limit':1});self.assertEqual(status,'downloaded');self.assertEqual(len(r.data),512*512*4)
            self.assertEqual(c.used,{'vector':0,'raster':1})
            self.assertEqual((await c.fetch('vector',tile,{}))[1],'cache_not_permitted');self.assertIsNone(c.get('vector',tile));self.assertEqual(c.used['vector'],1)
        finally:
            if c._purge_handle: c._purge_handle.cancel()
    async def test_month_reset_and_corrupt_store_fail_closed(self):
        clock=[datetime(2026,11,30,23,59,tzinfo=timezone.utc).timestamp()];s=fixtures.FakeStore();c=Client(None,s,'key',wall=lambda:clock[0])
        self.assertTrue(await c.reserve('vector',1,1));self.assertFalse(await c.reserve('vector',1,1))
        clock[0]+=120;self.assertTrue(await c.reserve('vector',1,1));self.assertEqual(c.used['vector'],1)
        clock[0]-=120;self.assertFalse(await c.reserve('vector',1,1))
        s.data={'invalid':True};d=Client(None,s,'key')
        with self.assertRaises(ValueError):await d.reserve('vector',1,1)


class FakeClient:
    def __init__(self,tiles,vector_block=False): self.cache={};self.tiles=tiles;self.used={'vector':0,'raster':0};self.calls=[];self.disabled=False;self.backoff={};self.clock=time.monotonic;self.vector_block=vector_block
    def purge(self): pass
    async def fetch(self,kind,tile,settings,**kw):
        if kind=='vector' and self.vector_block:return None,'budget_exhausted'
        self.calls.append((kind,tile));self.used[kind]+=1
        e=Tile(self.tiles.get((kind,tile),bytes(256*256*4) if kind=='raster' else ()),time.monotonic()+120);self.cache[kind,tile]=e;return e,'downloaded'

class LazyTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)
    async def test_lazy_route_follows_congestion_and_skips_other_tiles(self):
        # Start/target in one tile; a detour leaves it. A closure forces a new
        # route and an additional tile, but no unrelated tile is downloaded.
        tile=xyz(BASE);_,x,y=tile
        a=pixel_to_latlon(*tile,3200,2000);b=pixel_to_latlon(*tile,3700,2000)
        c=pixel_to_latlon(*tile,3300,4300);d=pixel_to_latlon(*tile,3700,4300)
        p=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36'}),((1,3,4,2),{'maxspeed':'36'})]))
        args=dict(profiles=p,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=10)
        initial,bounds=solve_profiles(**args);m=Matcher(p['car'])
        feature=Feature((a,b),'residential',0,0,True,True)
        client=FakeClient({('vector',tile):(feature,)})
        r,_,meta,_=await route(client,{},Run.start(),m,self.execute,args,initial,bounds,{0})
        self.assertIsNotNone(r);self.assertGreater(r['travel_seconds'],initial['travel_seconds']);self.assertGreaterEqual(len(client.calls),2)
        self.assertIn(('vector',(13,x,y+1)),client.calls);self.assertFalse(meta['traffic_verified']);self.assertTrue(all(j!=0 for j,_,_,_ in r['route_paths'][0]))
    async def test_confirmed_blocked_start_recovery_is_bounded_and_not_certified(self):
        from test_car_snap_recovery_0332 import north
        a=BASE;b=east(a,100);c=north(a,25);d=north(b,25);start=interpolate(a,b,.5);zone=d
        pp=profiles(raw([a,b,c,d],[((1,2),{'foot':'no','maxspeed':'36'}),((1,3,4,2),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[start,zone],modes=['car','stationary'],speeds=[CAP,0.],max_snap=100,
                  optimize_car_snaps=True,car_start_walk=(False,False),connector_speeds=(5/3.6,0.),
                  optimize_zone_target=True,zone_walking_graph=pp['walking'].graph)
        initial,bounds=solve_profiles(**args)
        self.assertIsNotNone(initial)
        # TomTom direction is determined by the feature orientation;
        # two_way describes the underlying road, not both observations.
        features=(Feature((a,b),'residential',0.,0.,True,True),
                  Feature((b,a),'residential',0.,0.,True,True))
        for accuracy in (5.,60.):
            client=FakeClient({('vector',xyz(a)):features,('vector',xyz(b)):features})
            # Pin the closure before evaluating to isolate the recovery.
            client.cache['vector',xyz(a)]=Tile(features,time.monotonic()+120)
            client.cache['vector',xyz(b)]=Tile(features,time.monotonic()+120)
            r,bb,meta,_=await route(client,{},Run.start(),Matcher(pp['car']),self.execute,args,initial,bounds,{0},
                full_snap_coverage=True,gps_accuracy=(accuracy,0.))
            self.assertTrue(meta['traffic_start_blocked_confirmed'])
            if accuracy<25.:
                self.assertIsNone(r)
                self.assertEqual(meta['traffic_reason'],'traffic_no_route')
            else:
                self.assertIsNotNone(r)
                self.assertTrue(r['traffic_gps_recovery_assumed'])
                self.assertEqual(r['traffic_gps_recovery_sources'],[1])
                self.assertLessEqual(r['snap_m'][0],accuracy+1e-6)
                self.assertFalse(meta['traffic_model_complete'])
                self.assertTrue(all(j!=0 or x==y for j,_,x,y in r['route_paths'][0]))

    async def test_recovery_with_missing_traffic_tile_can_request_evidence(self):
        # The closed strict start and its confirmed-open alternative
        # are in the first tile. The only route to the zone crosses a
        # second tile whose vector observations have not been loaded.
        from test_car_snap_recovery_0332 import north
        z,x,y=xyz(BASE)
        a=pixel_to_latlon(z,x,y,3600,2000)
        b=east(a,100);c=north(a,25);d=north(b,25);e=pixel_to_latlon(z,x,y,4300,1960)
        start=interpolate(a,b,.5)
        pp=profiles(raw([a,b,c,d,e],[((1,2),{'foot':'no','maxspeed':'36'}),((1,3,4,2),{'maxspeed':'36'}),((4,5),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[start,e],modes=['car','stationary'],speeds=[CAP,0.],max_snap=100,
                  optimize_car_snaps=True,car_start_walk=(False,False),connector_speeds=(5/3.6,0.),
                  optimize_zone_target=True,zone_walking_graph=pp['walking'].graph)
        initial,bb=solve_profiles(**args)
        self.assertIsNotNone(initial)
        features=(Feature((a,b),'residential',0.,0.,True,True),Feature((b,a),'residential',0.,0.,True,True))
        client=FakeClient({})
        client.cache['vector',xyz(a)]=Tile(features,time.monotonic()+120)
        calls=[]
        async def gate(candidate,bounds,obs,rasters):
            calls.append(dict(bounds))
            return bool(bounds.get('traffic_gate_recovery'))
        r,bb,meta,_=await route(client,{'traffic_strategy':'vector'},Run.start(),Matcher(pp['car']),self.execute,args,initial,bb,{0},
                full_snap_coverage=True,gps_accuracy=(60.,0.),before_fetch=gate)
        self.assertIsNotNone(r)
        self.assertTrue(r['traffic_gps_recovery_assumed'])
        self.assertTrue(calls)
        self.assertTrue(all(v.get('traffic_gate_recovery') for v in calls))
        self.assertIn(('vector',xyz(e)),client.calls)
        self.assertNotEqual(meta['traffic_reason'],'osm_first')
        self.assertFalse(meta['traffic_model_complete'])

    async def test_wide_terminal_egress_precedes_alternative_gps_hypothesis(self):
        a=BASE;b=east(a,300);start=interpolate(a,b,.5);zone=b
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[start,zone],modes=['car','stationary'],speeds=[CAP,0.],max_snap=100,
                  optimize_car_snaps=True,car_start_walk=(False,False),connector_speeds=(5/3.6,0.),
                  optimize_zone_target=True,zone_walking_graph=pp['walking'].graph)
        initial,bounds=solve_profiles(**args)
        features=(Feature((a,b),'residential',0.,0.,True,True),Feature((b,a),'residential',0.,0.,True,True))
        client=FakeClient({})
        for tile in {xyz(a),xyz(b)}:client.cache['vector',tile]=Tile(features,time.monotonic()+120)
        r,bb,meta,_=await route(client,{},Run.start(),Matcher(pp['car']),self.execute,args,initial,bounds,{0},
                full_snap_coverage=True,gps_accuracy=(100.,0.),zone_recovery_radius=500.)
        self.assertIsNotNone(r)
        self.assertTrue(meta['traffic_zone_egress_radius_recovered'])
        self.assertFalse(r.get('traffic_gps_recovery_assumed',False))
        self.assertEqual(r['car_drive_seconds'][0],0.)
        self.assertAlmostEqual(r['travel_seconds'],distance(start,zone)/(5/3.6),places=5)
        self.assertEqual(r['snap_domain_m'],[100,500.])

    async def test_mobile_target_can_recover_blocked_strict_car_start(self):
        from test_car_snap_recovery_0332 import north
        a=BASE;b=east(a,100);c=north(a,25);d=north(b,25);start=interpolate(a,b,.5)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36'}),((1,3,4,2),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[start,d],modes=['car','walking'],speeds=[CAP,5/3.6],max_snap=100,
                  optimize_car_snaps=True,car_start_walk=(False,False),connector_speeds=(5/3.6,5/3.6))
        initial,bounds=solve_profiles(**args)
        self.assertIsNotNone(initial)
        features=(Feature((a,b),'residential',0.,0.,True,True),Feature((b,a),'residential',0.,0.,True,True))
        client=FakeClient({})
        for tile in {xyz(a),xyz(b)}:client.cache['vector',tile]=Tile(features,time.monotonic()+120)
        r,bb,meta,_=await route(client,{},Run.start(),Matcher(pp['car']),self.execute,args,initial,bounds,{0},
                full_snap_coverage=True,gps_accuracy=(60.,0.))
        self.assertIsNotNone(r)
        self.assertTrue(r['traffic_gps_recovery_assumed'])
        self.assertFalse(meta['traffic_model_complete'])
        self.assertTrue(all(j!=0 or x==y for j,_,x,y in r['route_paths'][0]))

    async def test_unmonitored_cached_no_extra_fetch_and_no_requests_in_retry(self):
        a,b=BASE,east(BASE,200);p=profiles(raw([a,b],[((1,2),{})]));args=dict(profiles=p,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=10)
        r,bounds=solve_profiles(**args);m=Matcher(p['car']);client=FakeClient({})
        rr,_,meta,_=await route(client,{},Run.start(),m,self.execute,args,r,bounds,{0},cache_only=True)
        self.assertEqual(client.calls,[]);self.assertEqual(rr['travel_seconds'],r['travel_seconds']);self.assertFalse(meta['traffic_model_complete'])
        rr,_,meta,_=await route(client,{},Run.start(),m,self.execute,args,r,bounds,{0})
        self.assertEqual(len(client.calls),1);self.assertEqual(meta['traffic_status'],'vector_model');self.assertEqual(meta['traffic_path_states']['unmonitored'],2);self.assertFalse(meta['traffic_data_incomplete'])
        await route(client,{},Run.start(),m,self.execute,args,r,bounds,{0});self.assertEqual(len(client.calls),1)
    async def test_budget_fallback_raster(self):
        a,b=BASE,east(BASE,200);p=profiles(raw([a,b],[((1,2),{'oneway':'yes'})]));args=dict(profiles=p,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=10)
        r,bounds=solve_profiles(**args);m=Matcher(p['car']);client=FakeClient({('raster',xyz(a)):bytes((251,45,9,255))*512*512},True)
        rr,_,meta,_=await route(client,{'traffic_vector_limit':0},Run.start(),m,self.execute,args,r,bounds,{0})
        self.assertEqual(client.calls,[('raster',xyz(a))]);self.assertAlmostEqual(rr['travel_seconds'],r['travel_seconds']);self.assertFalse(meta['traffic_model_complete']);self.assertEqual(meta['traffic_raster_tiles_used'],1);self.assertIn('raster_needs_vector',meta['traffic_path_states'])
    async def test_superseded_mode_stops_new_requests(self):
        a,b=BASE,east(BASE,200);p=profiles(raw([a,b],[((1,2),{})]));args=dict(profiles=p,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=10)
        r,bounds=solve_profiles(**args);client=FakeClient({})
        await route(client,{},Run.start(),Matcher(p['car']),self.execute,args,r,bounds,{0},allow_network=lambda:False)
        self.assertEqual(client.calls,[])


class TrafficModeTests(unittest.IsolatedAsyncioTestCase):
    def test_switch_gated_and_independent(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td);init_modes(c)
            c.set_traffic(0,True);self.assertFalse(c.requested_traffic()[0]);c.set_mode(0,'car',True);c.set_traffic(0,True)
            self.assertEqual(c.requested_traffic(),(True,False,False));c.set_mode(0,'stationary',True);self.assertEqual(c.requested_traffic(),(False,False,False))
            c.set_mode(0,'car',True);self.assertTrue(c.requested_traffic()[0]);c.set_traffic(0,False);self.assertFalse(c.requested_traffic()[0])
    def test_secret_not_exported_or_route_paths_published(self):
        mod=fixtures.get_coordinator();out=mod.publication_data({'status':'provisional','traffic_snap_edges':[[1],[]],'route_paths':[[],[]]});self.assertNotIn('traffic_snap_edges',out);self.assertNotIn('route_paths',out)

class FinalHardeningTests(unittest.IsolatedAsyncioTestCase):
    async def test_changed_reset_day_retains_usage(self):
        wall=datetime(2026,11,20,tzinfo=timezone.utc).timestamp();store=fixtures.FakeStore()
        first=Client(None,store,'key',wall=lambda:wall)
        self.assertTrue(await first.reserve('vector',1,1))
        second=Client(None,store,'key',wall=lambda:wall)
        self.assertFalse(await second.reserve('vector',1,10))
        self.assertEqual(store.data['used']['vector'],1)
        self.assertEqual(store.data['day'],10)

    def test_shared_cache_stricter_ttl(self):
        c=Client(None,fixtures.FakeStore(),'key',clock=lambda:180.)
        t=xyz(BASE);c.cache['vector',t]=Tile((),300.,100.)
        self.assertIsNone(c.get('vector',t,60))
        self.assertEqual(c.get('vector',t,120).expires,220.)
        self.assertEqual(c.get('vector',t).expires,300.)

    async def test_coordinator_traffic_fixed_target_and_static_toggle(self):
        from test_variable_people import CoordinatorTests
        a,b=BASE,east(BASE,200)
        with tempfile.TemporaryDirectory() as td:
            c=CoordinatorTests().make(td,[a,b],[5,5],raw([a,b],[((1,2),{'maxspeed':'36'})]));init_modes(c,2)
            c.set_mode(0,'car',True);c.set_mode(1,'stationary',True)
            f=Feature((a,b),'residential',.25,9.,False,True)
            client=FakeClient({('vector',xyz(a)):(f,)})
            c.traffic_client=client
            static=await c._calculate()
            self.assertEqual(client.calls,[])
            c.set_traffic(0,True)
            dynamic=await c._calculate()
            self.assertGreater(dynamic['travel_seconds'],static['travel_seconds']*3.9)
            self.assertEqual(dynamic['status'],'provisional');self.assertFalse(dynamic['traffic_verified'])
            self.assertEqual(dynamic['individual_seconds'][1],0)
            self.assertEqual(dynamic['traffic_enabled'],[True,False])
            self.assertEqual(client.calls,[('vector',xyz(a))])
            c.set_traffic(0,False)
            again=await c._calculate()
            self.assertAlmostEqual(again['travel_seconds'],static['travel_seconds'],places=5)
            self.assertEqual(len(client.calls),1)
