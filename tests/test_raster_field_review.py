"""v0.3.6 raster review: native resolution, colour, seam and scheduler."""
import math
import struct
import tempfile
import time
import unittest
import zlib
from unittest.mock import patch
from pathlib import Path
import json

from test_traffic import (BASE, CAP, FakeClient, Matcher, Run, Tile, chunk,
                          east, pixel_to_latlon, profiles, raw, route, solve_profiles, xyz)
from tile_test.traffic.png import decode
from tile_test.traffic.matching import green_colour, green_rows, raster_green_at, pixel, raster_class
from test_green_raster import straight, GREEN, SETTINGS
from test_traffic_refresh import ClockClient
from test_mode_switches import init_modes
from test_result_publication import example
import test_tiles as fixtures
import test_variable_people as people_tests


def png_rgba(size, data):
    return (b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',size,size,8,6,0,0,0))
            +chunk(b'IDAT',zlib.compress(b''.join(b'\0'+data[y*size*4:(y+1)*size*4] for y in range(size))))
            +chunk(b'IEND',b''))


def seam_route():
    t=xyz(BASE);z,x,y=t
    a=pixel_to_latlon(*t,4091,2000);b=pixel_to_latlon(*t,4091,2020)
    pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    return dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=5),t,(z,x+1,y)


class RasterReviewTests(unittest.TestCase):
    def test_native_png_and_pixel_geometry(self):
        args,tile=straight();p=args['points'][0]
        for size in (256,512):
            with self.subTest(size=size):
                data=bytes((42,229,123,255))*size*size
                self.assertEqual(decode(png_rgba(size,data)),data)
                masks=green_rows(data);self.assertEqual(masks[2],size)
                self.assertEqual(pixel(p,tile,size),tuple(v*size/512 for v in pixel(p,tile)))
                self.assertEqual(raster_class(data,tile,p),(.75,1.))
                obs=Matcher(args['profiles']['car']).observations({}, {tile:Tile(data,100.)},green_only=True)[0]
                self.assertEqual({v.state for v in obs.values()},{'raster_green'})
        with self.assertRaises(ValueError): decode(png_rgba(128,b'\0'*(128*128*4)))

    def test_real_palette_samples_and_unsafe_mixtures(self):
        for rgba in [(42,229,123,255),(40,197,108,255),(41,213,115,255),(38,165,94,128),(36,163,92,64),(32,159,96,16)]:
            with self.subTest(rgba=rgba): self.assertGreater(green_colour(*rgba),0)
        for rgba in [(255,193,5,255),(251,45,9,255),(173,0,0,255),(169,131,14,128),(170,130,13,96),(239,244,246,255),(148,31,10,255),(125,211,70,255),(42,229,50,255)]:
            with self.subTest(rgba=rgba): self.assertEqual(green_colour(*rgba),-1)
        self.assertEqual(green_colour(255,0,0,0),0)
        self.assertEqual(green_colour(42,229,123,128),1)
        self.assertEqual(green_colour(40,197,108,255),2)

    def test_junction_allows_green_but_parallel_road_and_red_still_rejected(self):
        a,b=straight()[0]['points'];c=east(b,200);d=(b[0]+.001,b[1]);tile=xyz(a)
        # distinct way IDs at an ordinary junction
        p=profiles(raw([a,b,c,d],[((1,2),{}),((2,3),{}),((2,4),{})]))['car'];m=Matcher(p)
        obs=m.observations({}, {tile:Tile(GREEN,100)},green_only=True)[0]
        self.assertEqual({v.state for v in obs.values()},{'raster_green'})
        self.assertFalse(m.raster_clear(0,b)) # legacy stricter policy preserved
        self.assertTrue(m.raster_clear(0,b,allow_junctions=True))
        image=bytearray(GREEN);x,y=map(math.floor,pixel(b,tile));i=(y*512+x)*4;image[i:i+4]=bytes((251,45,9,255))
        obs=m.observations({}, {tile:Tile(bytes(image),100)},green_only=True)[0]
        self.assertEqual(obs[0,True].state,'raster_needs_vector')
        # Nearby but topologically separate road must not qualify.
        p=profiles(raw([a,b,(a[0]+.00008,a[1]),(b[0]+.00008,b[1])],[((1,2),{}),((3,4),{})]))['car']
        self.assertFalse(Matcher(p).raster_clear(0,a,allow_junctions=True))

    def test_seam_hint_never_certifies_missing_or_mixed_resolution(self):
        args,t,n=seam_route();m=Matcher(args['profiles']['car']);p=args['points'][0]
        r={t:Tile(GREEN,100)};rows={t:green_rows(GREEN)};missing=set()
        self.assertFalse(raster_green_at(r,t,p,rows));self.assertTrue(raster_green_at(r,t,p,rows,missing));self.assertEqual(missing,{n})
        obs=m.observations({},r,green_only=True)[0];self.assertEqual(obs[0,True].state,'raster_needs_vector');self.assertEqual(obs[0,True].raster_halo,(n,))
        r[n]=Tile(bytes((42,229,123,255))*256*256,100)
        self.assertEqual(m.observations({},r,green_only=True)[0][0,True].state,'raster_needs_vector')
        r[n]=Tile(GREEN,100)
        self.assertEqual(m.observations({},r,green_only=True)[0][0,True].state,'raster_green')

    def test_publication_partial_green_and_rounding(self):
        mod=fixtures.get_coordinator()
        out=mod.publication_data(example(traffic_status='partial',traffic_path_states={'raster_green':4,'unknown':1},traffic_green_nominal_individual_seconds=[12.123456,20.00001],traffic_green_upper_individual_seconds=[16.0001,20.00001]))
        self.assertTrue(out['route_available']);self.assertEqual(out['traffic_green_nominal_individual_seconds'],[12.123,20.]);self.assertEqual(out['traffic_green_upper_individual_seconds'],[16.001,20.001])
        unknown=mod.publication_data(example(traffic_status='partial',traffic_path_states={'raster_needs_vector':4}))
        self.assertTrue(unknown['route_available'])
        self.assertTrue(unknown['traffic_data_incomplete'])

    def test_translation_parity(self):
        p=Path(__file__).resolve().parents[1]/'custom_components'/'meetup';s=json.loads((p/'strings.json').read_text());de=json.loads((p/'translations'/'de.json').read_text())
        self.assertEqual(set(s['entity']['sensor']['status']['state']),set(de['entity']['sensor']['status']['state']))
        self.assertEqual(set(s['selector']['traffic_strategy']['options']),set(de['selector']['traffic_strategy']['options']))
        self.assertIn('raster_first',de['selector']['traffic_strategy']['options']);self.assertTrue((p/'traffic'/'__init__.py').exists())


class RasterSchedulerReviewTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)

    async def test_halo_download_only_when_needed_and_green(self):
        args,t,n=seam_route();r,b=solve_profiles(**args);m=Matcher(args['profiles']['car'])
        c=FakeClient({('raster',t):GREEN,('raster',n):GREEN})
        _,_,meta,_=await route(c,SETTINGS,Run.start(),m,self.execute,args,r,b,{0})
        self.assertEqual(c.calls,[('raster',t),('raster',n)]);self.assertEqual(meta['traffic_status'],'green_interval_model')
        c=FakeClient({('raster',t):GREEN,('raster',n):bytes((251,45,9,255))*512*512})
        _,_,meta,_=await route(c,SETTINGS,Run.start(),m,self.execute,args,r,b,{0})
        self.assertEqual(c.calls,[('raster',t),('raster',n),('vector',t)]);self.assertEqual(meta['traffic_status'],'vector_model')

    async def test_batch_seven_mandatory_vector_tiles(self):
        z,x,y=xyz(BASE);tiles=[(z,x+i,y) for i in range(7)]
        points=[pixel_to_latlon(*t,2048,2048) for t in tiles]
        pp=profiles(raw(points,[(tuple(range(1,len(points)+1)),{'maxspeed':'36','oneway':'yes'})]))
        args=dict(profiles=pp,points=[points[0],points[-1]],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
        m=Matcher(pp['car']);initial,b=solve_profiles(**args)
        c=FakeClient({('raster',t):bytes((251,45,9,255))*256*256 for t in tiles});run=Run.start()
        _,_,meta,_=await route(c,SETTINGS,run,m,self.execute,args,initial,b,{0})
        self.assertEqual(len(c.calls),14);self.assertEqual([k for k,t in c.calls],['raster']*7+['vector']*7)
        self.assertEqual(run.iterations,2);self.assertEqual(meta['traffic_status'],'vector_model')

    async def test_fake_clock_budget_is_in_client_clock_domain(self):
        args,tile=straight();r,b=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=ClockClient({('raster',tile):GREEN});run=Run.start()
        async def late(fn,*args):
            out=fn(*args);c.now=116.;return out
        _,_,meta,_=await route(c,SETTINGS,run,m,late,args,r,b,{0})
        self.assertEqual(run.deadline,131.);self.assertEqual(c.calls,[('raster',tile)])
        self.assertEqual(run.remaining,15.);self.assertNotEqual(meta['traffic_reason'],'refresh_limit')

    async def test_green_car_model_and_expiry_before_publish(self):
        args,tile=straight();a,b=args['points'];data=raw([a,b],[((1,2),{'maxspeed':'36'})])
        with tempfile.TemporaryDirectory() as td:
            c=init_modes(people_tests.CoordinatorTests().make(td,[a,b],[5,5],data),2)
            c.run_number=0;c.entry_tag='test';c._mode_started=True;c._queue_mode_refresh=lambda:None;c.data={}
            c.settings.update(SETTINGS,max_snap=5);c.set_mode(0,'car',True);c.set_mode(1,'stationary',True)
            c.data=await c._async_update_data();c.traffic_client=FakeClient({('raster',tile):GREEN});c.set_traffic(0,True)
            original=c._calculate_checked
            async def expire_after_calculation():
                result=await original();self.assertEqual(result['traffic_status'],'green_interval_model');self.assertEqual(result['car_model'],'osm_traffic_estimate')
                c._traffic_expiry=time.monotonic()-1
                return result
            c._calculate_checked=expire_after_calculation
            result=await c._async_update_data()
            self.assertTrue(result['route_available']);self.assertFalse(result['traffic_snapshot_expired']);self.assertTrue(result['traffic_refresh_due']);self.assertNotEqual(result['traffic_reason'],'snapshot_expired')
