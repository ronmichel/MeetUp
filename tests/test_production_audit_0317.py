"""Independent randomized models and fault-injection at I/O boundaries."""
import asyncio
import gzip
import itertools
import math
import random
import sqlite3
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from aiohttp import ClientError

import test_tiles as fixtures
from test_pbf_sources import BOX, KEY, fixture
from test_travel_time import graph, reference
from test_stationary import reference_fixed
from test_car_profile import profiles, raw, BASE, east, CAR_CAP_KMH
CAP=CAR_CAP_KMH/3.6
from test_traffic import field, vi, mvt, png, chunk, Response
from tile_test import pbf, pbf_binary
from tile_test.routing import solve, interpolate, distance
from tile_test.driving import solve_profiles
from tile_test.tile_grid import xyz
from tile_test.traffic.client import shared_client, release_client, Tile
from tile_test.traffic.mvt import decode, Feature
from tile_test.traffic.png import decode as png_decode
from tile_test.traffic.matching import Matcher
from tile_test.traffic.optimization import bounds_and_incumbent


class IOFaults(unittest.IsolatedAsyncioTestCase):
    async def test_overpass_private_error_never_escapes(self):
        marker='private-token-xyz'
        for status,body in [(503,marker.encode()),(200,('{"remark":"'+marker+'","elements":[]}').encode())]:
            c,mod=fixtures.DownloadTests().make(status,body)
            c.settings['endpoint']='https://example.invalid/'+marker+'?secret='+marker
            log=[];c.log=lambda msg,*args:log.append(msg%args)
            with self.assertRaisesRegex(ValueError,'OSM download failed') as err:
                await c.download_tile(BOX)
            self.assertNotIn(marker,str(err.exception));self.assertNotIn(marker,' '.join(log))
            self.assertEqual(c.fetch_failures,1)
        c,mod=fixtures.DownloadTests().make(200,b'')
        c.session.post=lambda *a,**kw: (_ for _ in ()).throw(ClientError(marker))
        with self.assertRaisesRegex(ValueError,'OSM download failed') as err: await c.download_tile(BOX)
        self.assertNotIn(marker,str(err.exception))

    async def test_deep_json_is_backoff_not_uncaught_error(self):
        c,mod=fixtures.DownloadTests().make(200,b'['*15000+b']'*15000)
        # Python versions differ in whether the decoder rejects nesting or
        # returns an object that fails the OSM response schema.
        with self.assertRaisesRegex(ValueError,'Invalid Overpass JSON|Incomplete or invalid OSM response'):
            await c.download_tile(BOX)
        self.assertEqual(c.fetch_failures,1);self.assertGreater(c.next_fetch,time.time())
        with tempfile.TemporaryDirectory() as td:
            d=fixtures.TileDisk(td,'https://example.invalid')
            d.write(KEY,fixtures.record(KEY));d.path(KEY).write_bytes(gzip.compress(b'['*15000+b']'*15000))
            self.assertIsNone(d.read(KEY))

    async def test_traffic_reload_keeps_ledger_owner_during_request(self):
        hass=SimpleNamespace(data={});store=fixtures.FakeStore();started=asyncio.Event();resume=asyncio.Event()
        class Slow(Response):
            async def __aenter__(self):
                started.set();await resume.wait();return self
        calls=[]
        def get(*args,**kw): calls.append(args);return Slow(b'')
        session=SimpleNamespace(get=get);settings={'traffic_vector_limit':1}
        client=shared_client(hass,session,'secret',lambda _:store,settings,entry_id='a')
        t=xyz(BASE);task=asyncio.create_task(client.fetch('vector',t,settings))
        try:
            await asyncio.wait_for(started.wait(),2)
            release_client(hass,client,'a')
            self.assertIs(client,shared_client(hass,session,'secret',lambda _:store,settings,entry_id='b'))
            pending=asyncio.create_task(client.fetch('vector',(t[0],t[1]+1,t[2]),settings))
        finally:
            resume.set();await task
        self.assertEqual((await pending)[1],'budget_exhausted');self.assertEqual(len(calls),1)
        release_client(hass,client,'b')
        if client._release_task is not None: await client._release_task
        self.assertFalse(hass.data['meetup_traffic_clients']);self.assertIsNone(client._purge_handle)
        self.assertEqual((await client.fetch('vector',t,settings))[1],'cache_only')

    async def test_traffic_unload_without_reload_finishes_cleanup(self):
        hass=SimpleNamespace(data={});store=fixtures.FakeStore();client=shared_client(hass,None,'key',lambda _:store,entry_id='a')
        async with client.lock:
            release_client(hass,client,'a');self.assertTrue(hass.data['meetup_traffic_clients'])
        await client._release_task
        self.assertFalse(hass.data['meetup_traffic_clients'])


class PbfFaults(unittest.TestCase):
    def make(self,td):
        path=Path(td)/'bayern-latest.osm.pbf';poly=fixture(path);provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
        with patch.object(pbf,'stream_pbf',pbf_binary.stream): self.assertTrue(provider.prepare())
        return provider,poly

    def test_sidecar_disappearance_and_restoration(self):
        with tempfile.TemporaryDirectory() as td:
            provider,poly=self.make(td);original=poly.read_bytes();v=provider.probe()
            self.assertTrue(provider.ready());self.assertTrue(provider.covers(BOX))
            poly.unlink();self.assertIsNone(provider.probe());self.assertFalse(provider.ready());self.assertFalse(provider.covers(BOX));self.assertEqual(provider.coverage_mask([BOX]),[False]);self.assertTrue(provider.index.exists())
            poly.write_bytes(original);self.assertEqual(provider.probe(),v);self.assertTrue(provider.ready())
            poly.write_text('malformed');self.assertIsNone(provider.probe());self.assertFalse(provider.ready())

    def test_transient_sqlite_fault_does_not_delete_index(self):
        for code in (sqlite3.SQLITE_BUSY,sqlite3.SQLITE_LOCKED,sqlite3.SQLITE_IOERR):
            with self.subTest(code=code),tempfile.TemporaryDirectory() as td:
                provider,_=self.make(td);before=provider.index.stat().st_ino
                exc=sqlite3.OperationalError('simulated transient error');exc.sqlite_errorcode=code
                with patch.object(pbf,'extract_tile',side_effect=exc): self.assertIsNone(provider.tile(BOX,1000000,False))
                self.assertEqual(provider.index.stat().st_ino,before);self.assertTrue(provider.ready())
                self.assertIsNotNone(provider.tile(BOX,1000000))

    def test_corruption_not_unlink_new_replacement(self):
        for replace in (False,True):
            with self.subTest(replace=replace),tempfile.TemporaryDirectory() as td:
                provider,_=self.make(td)
                def corrupt(*args):
                    if replace:
                        new=provider.index.with_suffix('.new');new.write_bytes(provider.index.read_bytes());new.replace(provider.index)
                    exc=sqlite3.DatabaseError('simulated corrupt page');exc.sqlite_errorcode=sqlite3.SQLITE_CORRUPT;raise exc
                with patch.object(pbf,'extract_tile',side_effect=corrupt):self.assertIsNone(provider.tile(BOX,1000000,False))
                self.assertEqual(provider.index.exists(),replace)
                if replace:self.assertTrue(provider.ready())


class DecoderFaults(unittest.TestCase):
    def test_invalid_mvt_line_not_empty_valid_tile(self):
        layer=lambda f:field(3,field(1,b'Traffic flow')+field(2,f)+field(5,4096,0)+field(15,2,0))
        for bad in (field(3,2,0),field(3,2,0)+field(4,b''),field(3,2,0)+field(4,b'\x09\x00\x00\x0a\x00\x00'),field(3,2,0)+field(4,b'\x09\x00\x00\x0a\x02\x00')+field(2,b'xxxx',5),field(4,b'\x09\x00\x00')):
            with self.subTest(bad=bad),self.assertRaises(ValueError):decode(layer(bad),xyz(BASE))
        self.assertEqual(decode(b'',xyz(BASE)),())
        self.assertEqual(decode(field(3,field(1,b'Traffic flow')+field(15,2,0)),xyz(BASE)),())

    def test_mvt_malformed_fields_not_unmonitored(self):
        layer=lambda extra:field(3,field(1,b'Traffic flow')+extra+field(15,2,0))
        for bad in (layer(field(2,1,0)),layer(field(3,2,0)),layer(field(5,b'bad')),layer(b'')+layer(b''),layer(b'')+field(3,1,0),mvt([([(10,20),(30,40)],{'road_closure':'true'})]),mvt([([(10,20),(30,40)],{'absolute_speed':float('nan')})]),mvt([([(10,20),(30,40)],{'relative_speed':'0.5'})])):
            with self.subTest(bad=bad),self.assertRaises(ValueError):decode(bad,xyz(BASE))

    def test_png_bad_structure_not_observation(self):
        good=png();end=good[-12:];prefix=good[:-12]
        for bad in (good+b'extra',prefix+chunk(b'IEND',b'x'),prefix+chunk(b'tRNS',b'\x00\x00')+end,good[:33]+chunk(b'PLTE',b'\x00\x00\x00')*2+good[33:]):
            with self.subTest(size=len(bad)),self.assertRaises(ValueError):png_decode(bad)

    def test_seeded_corrupt_payloads(self):
        rng=random.Random(317071);t=xyz(BASE)
        # Prefix truncation of a one-layer valid MVT and CRC-protected PNG.
        v=mvt([([(10,20),(30,40)],{'road_category':'residential','absolute_speed':20.})]);r=png()
        for _ in range(250):
            k=rng.randrange(1,len(v))
            with self.assertRaises(ValueError):decode(v[:k],t)
            k=rng.randrange(len(r));bad=bytearray(r);bad[k]^=1<<rng.randrange(8)
            with self.assertRaises((ValueError,)):png_decode(bad)


class ExpandedSimulation(unittest.TestCase):
    def test_1000_directed_random_graphs_against_independent_reference(self):
        rng=random.Random(31701);finite=0;unreachable=0
        for trial in range(1000):
            nodes={i:(48.+.0006*(i//5),11.+.0007*(i%5)) for i in range(20)}
            links=[(i,j,*rng.choice([(True,True),(True,False),(False,True)])) for i,j in itertools.combinations(nodes,2) if (j-i==5 or j-i==1 and i//5==j//5) and rng.random()<.83]
            available=sorted({i for a,b,*_ in links for i in (a,b)});n=2+trial%3
            self.assertGreaterEqual(len(available),n)
            g=graph(nodes,links);points=[nodes[i] for i in rng.sample(available,n)]
            if trial%3==0:
                a,b,*_=rng.choice(links);points[0]=interpolate(nodes[a],nodes[b],rng.uniform(.1,.9))
            speeds=[rng.uniform(.3,3.3) for _ in points]
            if trial%4==0:
                speeds[rng.randrange(n)]=0.;expected=max(reference_fixed(g,points,speeds))
            else:expected=reference(g,points,speeds)
            got=solve(g,points,speeds=speeds,trace=False)
            if math.isinf(expected):self.assertIsNone(got,trial);unreachable+=1
            else:
                self.assertIsNotNone(got,trial);self.assertAlmostEqual(got['travel_seconds'],expected,places=5,msg=str(trial));finite+=1
        print(f'directed simulation: {finite} finite, {unreachable} unreachable')
        self.assertEqual(finite+unreachable,1000)

    def test_300_piecewise_vector_fallback_against_analytic_integral(self):
        rng=random.Random(31702)
        for trial in range(300):
            a=BASE;b=east(a,rng.uniform(100,400));pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]));m=Matcher(pp['car']);t=xyz(a)
            lo=rng.uniform(.05,.35);hi=rng.uniform(.65,.95);factor=rng.uniform(1.2,6.)
            f=Feature((interpolate(a,b,lo),interpolate(a,b,hi)),'residential',None,36/factor,False,True)
            obs,pieces,_,_=m.observations({k:Tile((f,),100.) for k in m.edge_tiles(0)},{})
            costs,pieces=m.cost_overlay(obs,pieces);base=m.base_times[0,True]
            def left(x):return base*(x+(factor-1)*max(0.,min(hi,x)-lo))
            args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
            if trial%2:
                args.update(modes=['car','car'],speeds=[CAP,CAP]);l,h=0.,1.
                for _ in range(55):
                    mid=(l+h)/2
                    if left(mid)<base*(1-mid):l=mid
                    else:h=mid
                expected=left(h)
            else:expected=left(1.)
            r,bb=solve_profiles(**args,car_times=costs,car_pieces=pieces,traffic_sources={0,1} if trial%2 else {0})
            self.assertIsNotNone(r,trial);self.assertAlmostEqual(r['travel_seconds'],expected,delta=.001,msg=str(trial))
            upper,lower,_,relaxed=bounds_and_incumbent(args,pp['car'],obs,costs,pieces,{0,1} if trial%2 else {0},r,bb)
            self.assertFalse(relaxed,trial);self.assertAlmostEqual(upper['travel_seconds'],lower['travel_seconds'],places=5,msg=str(trial))
