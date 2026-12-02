"""v0.3.10 regression cases: compact index, local area, async I/O and raster."""
import asyncio
import json
import sqlite3
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import test_tiles as fixtures
from test_pbf_sources import BOX, KEY, blob, text, num, pack, delta, fixture
from tile_test import pbf, pbf_binary
from tile_test.tile_grid import point_tile, tile_bbox
from tile_test.tiles import TileDisk
from tile_test.routing import distance
from tile_test.traffic.matching import Matcher, green_colour
from test_traffic import raw, profiles, east
from test_raster_field_review import straight


def write_fixture(path, nodes, ways, *, ways_first=False):
    strings=['']
    def idx(x):
        if x not in strings: strings.append(x)
        return strings.index(x)
    tags=[]
    for _,_,_,t in nodes:
        for k,v in t.items():tags.extend((idx(k),idx(v)))
        tags.append(0)
    dense=pack(1,delta([i for i,_,_,_ in nodes]))+pack(8,delta([round(a*1e7) for _,a,_,_ in nodes]))+pack(9,delta([round(b*1e7) for _,_,b,_ in nodes]))+pack(10,tags)
    ws=b''
    for i,refs,t in ways:
        ws+=text(3,num(1,i)+pack(2,[idx(k) for k in t])+pack(3,[idx(v) for v in t.values()])+pack(8,delta(refs)))
    st=b''.join(text(1,v.encode()) for v in strings)
    groups=[text(2,dense),ws]
    if ways_first:groups.reverse()
    header=text(4,b'OsmSchema-V0.6')+text(4,b'DenseNodes')+num(32,1795536000)
    path.write_bytes(blob(b'OSMHeader',header,False)+blob(b'OSMData',text(1,st)+b''.join(text(2,g) for g in groups)))
    path.with_name(path.name.removesuffix('.osm.pbf')+'.geojson').write_text(json.dumps({'type':'Polygon','coordinates':[[[55,47],[57,47],[57,49],[55,49],[55,47]]]}))


class CompactIndex(unittest.TestCase):
    def test_all_highway_classes_keep_every_reference_and_only_required_nodes(self):
        s,w,n,e=BOX;lat=(s+n)/2;lon=(w+e)/2
        classes=['residential','service','path','footway','track','cycleway','bridleway','steps','motorway','construction','proposed','unclassified','road','living_street','corridor','pedestrian','tertiary','primary_link','secondary','busway','unknown_future_class']
        nodes=[(i,lat+(i%1000)*1e-6,lon,{'name':'irrelevant'} if i>100 else {}) for i in range(1,10001)]
        nodes[70]=(71,lat,lon,{'barrier':'gate','access':'no'})
        ways=[(100+i,[3*i+1,3*i+2,3*i+3],{'highway':cl,'access':'no' if i%2 else 'yes'}) for i,cl in enumerate(classes)]
        ways += [(500,[71,72],{'barrier':'fence'}),(501,[500,501],{'building':'yes'})]
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf';write_fixture(path,nodes,ways,ways_first=True)
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):self.assertTrue(provider.prepare())
            with sqlite3.connect(provider.index) as db:
                self.assertEqual(db.execute('SELECT count(*) FROM nodes').fetchone()[0],3*len(classes)+2)
                self.assertEqual(db.execute('SELECT count(*) FROM ways').fetchone()[0],len(classes)+1)
                self.assertEqual(db.execute("SELECT count(*) FROM sqlite_master WHERE name='needed'").fetchone()[0],0)
            r=provider.tile(BOX,10_000_000,False)
            got={x['id']:x for x in r['raw']['elements'] if x['type']=='way'}
            for i,refs,tags in ways[:-1]:
                self.assertEqual(got[i]['nodes'],refs);self.assertEqual(got[i]['tags'],tags)
            self.assertNotIn(501,got)
            self.assertEqual(pbf.unpack_refs(pbf.pack_refs([123456789012,5,5,99999999999,1])),[123456789012,5,5,99999999999,1])

    def test_geometry_limit_is_segment_not_whole_way_span(self):
        from tile_test.routing import R
        from math import pi
        s,w,n,e=BOX;lat=(s+n)/2;lon=(w+e)/2
        # Repeated references and non-monotone ordering must not change
        # which consecutive pairs are actual OSM segments.
        nodes=[(1,lat,lon-.006,{}),(2,lat,lon-.002,{}),
               (3,lat,lon+.002,{}),(4,lat,lon+.006,{})]
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf'
            write_fixture(path,nodes,[(10,[1,2,2,3,4,3],{'highway':'residential'})])
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):self.assertTrue(provider.prepare())
            limit=provider.geometry_limit(provider.probe())
            inventory=provider.public_network_limit(provider.probe())
            # 1->2, 2->3, 3->4, 4->3; repeat of node 2 is skipped.
            self.assertEqual(inventory.potential_segments,4)
            rounded=[tuple(round(v*1e7)/1e7 for v in node[1:3]) for node in nodes]
            self.assertGreaterEqual(inventory.length_upper_mm,1000*(
                distance(rounded[0],rounded[1])+distance(rounded[1],rounded[2])
                +2*distance(rounded[2],rounded[3])))
            self.assertEqual(limit[1],'segment_span')
            self.assertAlmostEqual(limit[0],R*pi*.004/360+.01,places=5)
            self.assertLess(limit[0],R*pi*.012/360)
            for a,b in zip(nodes,nodes[1:]):
                self.assertGreaterEqual(limit[0],distance(a[1:3],b[1:3])/2)

    def test_cancelled_binary_pass_preserves_published_index(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf';fixture(path)
            target=Path(td)/'index.sqlite'
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):
                pbf.build_index(path,target,'original')
                original=target.read_bytes()
                calls=0
                def cancel():
                    nonlocal calls
                    calls+=1
                    return calls>=4
                with self.assertRaises(pbf.SearchSuperseded):
                    pbf.build_index(path,target,'replacement',cancel)
                self.assertEqual(target.read_bytes(),original)
                self.assertEqual(list(Path(td).glob('.pbf-*.sqlite')),[])
            # Even a pass filtering out all OSMData elements must stop.
            event=threading.Event()
            stream=pbf_binary.stream(path,set(),event.is_set)
            next(stream)
            event.set()
            with self.assertRaises(pbf.SearchSuperseded): next(stream)

    def test_incomplete_way_cannot_certify_unknown_extent(self):
        a=(47.95,56.36);b=(48.2,56.6)
        box_a=tile_bbox(point_tile(a));box_b=tile_bbox(point_tile(b))
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf';write_fixture(path,[(1,*a,{}),(2,*b,{}),(3,b[0]+.0001,b[1],{})],[(10,[1,999],{'highway':'path'}),(11,[2,3],{'highway':'footway'})])
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with self.assertLogs(pbf._LOGGER,level='WARNING') as logs:
                self.assertTrue(provider.prepare())
                self.assertTrue(provider.ready())  # built, do not repeatedly rebuild
                self.assertTrue(provider.prepare())
                self.assertEqual(provider.coverage_mask([box_a,box_b]),[False,False])
            self.assertEqual(len(logs.output),1)
            self.assertEqual(provider.status,'incomplete_extract')
            self.assertIsNone(provider.geometry_limit(provider.probe()))
            self.assertIsNone(provider.public_network_limit(provider.probe()))
            self.assertEqual(provider.tile_many([box_a,box_b],100000),{})
            reopened=pbf.PBFProvider(path,provider.index)
            with self.assertLogs(pbf._LOGGER,level='WARNING'):
                self.assertTrue(reopened.prepare())
            self.assertEqual(reopened.status,'incomplete_extract')
            self.assertIsNone(provider.tile(box_a,100000,False));self.assertIsNone(provider.tile(box_b,100000,False))
            with sqlite3.connect(provider.index) as db:self.assertEqual(db.execute('SELECT count(*) FROM incomplete_space').fetchone()[0],1)

    def test_geojson_multipolygon_and_hole(self):
        outer=[[10,47],[12,47],[12,49],[10,49],[10,47]];hole=[[11,48],[11.1,48],[11.1,48.1],[11,48.1],[11,48]]
        other=[[13,47],[14,47],[14,49],[13,49],[13,47]]
        rings=pbf.parse_geojson(json.dumps({'type':'FeatureCollection','features':[{'type':'Feature','geometry':{'type':'MultiPolygon','coordinates':[[outer,hole],[other]]}}]}))
        self.assertTrue(pbf.covered((47.1,10.1,47.2,10.2),rings));self.assertTrue(pbf.covered((47.1,13.1,47.2,13.2),rings))
        self.assertFalse(pbf.covered((47.9,10.9,48.2,11.2),rings));self.assertFalse(pbf.covered((48.02,11.02,48.04,11.04),rings))
        with self.assertRaises(ValueError):pbf.parse_geojson('{"type":"Point","coordinates":[1,2]}')

    def test_clear_does_not_migrate(self):
        with tempfile.TemporaryDirectory() as td:
            d=TileDisk(td,'endpoint')
            with patch.object(d,'migrate',side_effect=AssertionError('do not migrate to delete')):d.clear()
            self.assertEqual(d.stats()['tile_cache_total'],0)


class AsyncRegression(unittest.IsolatedAsyncioTestCase):
    async def test_21km_local_route_exceeds_old_area_limit(self):
        start=(47.9675,56.36);end=(48.15,56.46)
        pts=[(start[0]+(end[0]-start[0])*i/100,start[1]+(end[1]-start[1])*i/100) for i in range(101)]
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf'
            write_fixture(path,[(i+1,*point,{}) for i,point in enumerate(pts)],[(1000+i,[i,i+1],{'highway':'footway'}) for i in range(1,len(pts))])
            c,mod=fixtures.CoordinatorTests().make(td,limit=64)
            c.settings.update(person_count=2,pbf_max_area=1024,endpoint='https://example.invalid/api')
            c.pbf_provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            self.assertTrue(c.pbf_provider.prepare());c._pbf_ready=True
            c._pbf_version=c.pbf_provider.probe();c.download_tile=type(c).download_tile.__get__(c)
            for _ in range(8):
                result,checked,reason=await c.search_tiles([start,end])
                if result and result['within_tolerance']:break
            self.assertIsNotNone(result,reason);self.assertTrue(result['within_tolerance'],reason)
            self.assertGreater(c.tile_progress['search_area_km2'],64)
            self.assertEqual(c.tile_progress['search_area_limit_km2'],1024)
            self.assertFalse(c.tile_progress['search_exhausted']);self.assertEqual(c.fetch_times,[])
            self.assertTrue(all(r['source']=='pbf' for r in c.active_records.values()))
            self.assertLess(abs(result['travel_seconds']-distance(start,end)/(5/3.6)/2),5)

    async def test_index_worker_does_not_block_refresh_lock(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path)
            c,mod=fixtures.CoordinatorTests().make(td);c.settings['endpoint']='https://example.invalid/api'
            c.pbf_provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            c._pbf_task=None;c._pbf_ready=False;c._legacy_pbf_cleaned=False;c._pbf_version=None
            c._maintenance_lock=asyncio.Lock();c.config_entry=SimpleNamespace(async_create_background_task=lambda h,co,n:asyncio.create_task(co))
            c.hass=SimpleNamespace(async_add_executor_job=lambda f,*a:asyncio.to_thread(f,*a))
            legacy=c.tile_disk.base/'pbf-index.sqlite';legacy.write_bytes(b'obsolete')
            started=threading.Event();release=threading.Event();original=pbf.build_index
            def slow(*a):
                started.set();release.wait(5);return original(*a)
            with patch.object(pbf,'build_index',slow):
                try:
                    async with c._maintenance_lock:
                        self.assertTrue(await asyncio.wait_for(c.check_pbf_version(),1))
                        self.assertFalse(c._pbf_task.done())
                    self.assertTrue(await asyncio.to_thread(started.wait,2))
                    self.assertFalse(c._maintenance_lock.locked());self.assertFalse(legacy.exists())
                    self.assertIsNone(await asyncio.to_thread(c.pbf_provider.tile,BOX,100000,False))
                finally:release.set();await c._pbf_task
            self.assertTrue(await c.check_pbf_version());self.assertTrue(c._pbf_ready)

    async def test_unload_cooperatively_drains_pbf_builder(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path)
            c,mod=fixtures.CoordinatorTests().make(td)
            c.pbf_provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            c._pbf_task=None;c._pbf_ready=False;c._legacy_pbf_cleaned=False;c._pbf_version=None
            c._mode_generation=0;c._maintenance_lock=asyncio.Lock()
            c.config_entry=SimpleNamespace(async_create_background_task=lambda h,co,n:asyncio.create_task(co))
            c.hass=SimpleNamespace(async_add_executor_job=lambda f,*a:asyncio.to_thread(f,*a))
            started=threading.Event();exited=threading.Event()
            def slow(path,target,version,cancel):
                started.set()
                try:
                    for _ in range(200):
                        if cancel(): break
                        time.sleep(.01)
                    pbf.check_cancelled(cancel)
                    raise AssertionError('worker was not cancelled')
                finally: exited.set()
            with patch.object(pbf,'build_index',slow):
                await c.check_pbf_version()
                self.assertTrue(await asyncio.to_thread(started.wait,2))
                await asyncio.wait_for(c.async_stop_sources(),3)
                self.assertTrue(exited.is_set())
                self.assertTrue(c._pbf_task.done())
                self.assertFalse(c.pbf_provider.index.exists())
                self.assertTrue(c.pbf_provider.can_prepare())

    async def test_network_worker_does_not_block_and_clear_generation_discards(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.DownloadTests().make(200,b'{"elements":[]}')
            c.tile_disk=TileDisk(td,'endpoint');c._maintenance_lock=asyncio.Lock();c._http_task=None;c._http_generation=0;c._http_ready_changed=False
            c.config_entry=SimpleNamespace(async_create_background_task=lambda h,co,n:asyncio.create_task(co))
            gate=asyncio.Event();started=asyncio.Event();calls=[]
            async def network(b):
                calls.append(b);started.set();await gate.wait();return fixtures.record(KEY,when=time.time())
            c._download_overpass_pool=network
            async with c._maintenance_lock:
                with self.assertRaisesRegex(mod.FetchDeferred,'Waiting for Overpass'):
                    await c.download_tile(BOX)
            await asyncio.wait_for(started.wait(),1)
            self.assertFalse(c._maintenance_lock.locked())
            with self.assertRaises(mod.FetchDeferred):await c.download_tile(BOX)
            async with c._maintenance_lock:
                c._http_generation+=1;c.tile_disk.clear()
            gate.set();await c._http_task
            self.assertIsNone(c.tile_disk.read(KEY));self.assertEqual(len(calls),1)
            # A new request is allowed, completed tile committed without refresh lock during HTTP.
            with self.assertRaises(mod.FetchDeferred):await c.download_tile(BOX)
            await c._http_task
            self.assertIsNotNone(c.tile_disk.read(KEY));self.assertIsNotNone(await c.download_tile(BOX));self.assertEqual(len(calls),2)

    async def test_fallback_writes_budget_once_per_http_attempt_and_not_on_reload(self):
        c,mod=fixtures.DownloadTests().make(429,b'busy',{'Retry-After':'600'})
        other,_=fixtures.DownloadTests().make(200,b'{"elements":[]}')
        primary=c.settings['endpoint'];backup='https://backup.invalid/api';c.settings['overpass_fallbacks']=backup
        first=c.session;second=other.session
        c.session=SimpleNamespace(post=lambda url,**kw:(first if url==primary else second).post(url,**kw))
        class CountingStore(fixtures.FakeStore):
            writes=0
            async def async_save(self,d):self.writes+=1;await super().async_save(d)
        c.budget_store=CountingStore();await c.download_tile(BOX);self.assertEqual(c.budget_store.writes,2)
        with tempfile.TemporaryDirectory() as td:
            c2,_=fixtures.CoordinatorTests().make(td);c2.settings.update(c.settings);c2.budget_store=c.budget_store
            await c2.load_bookkeeping();self.assertEqual(c.budget_store.writes,2)


class RasterReview(unittest.TestCase):
    def test_dense_same_way_vertices_and_hairpin(self):
        a,b=straight()[0]['points'];p=[a,east(a,10),east(a,20),east(a,30)]
        m=Matcher(profiles(raw(p,[((1,2,3,4),{})]))['car'])
        self.assertTrue(m.raster_clear(0,p[1]));self.assertTrue(m.raster_clear(0,p[1],allow_junctions=True))
        b=east(a,200);c=(b[0]+.00009,b[1]);d=(a[0]+.00009,a[1])
        m=Matcher(profiles(raw([a,b,c,d],[((1,2,3,4),{})]))['car'])
        self.assertFalse(m.raster_clear(0,a));self.assertFalse(m.raster_clear(0,a,allow_junctions=True))

    def test_very_low_alpha_never_certifies_green(self):
        for alpha in range(1,8):
            self.assertEqual(green_colour(0,255,0,alpha),0)
            self.assertEqual(green_colour(255,0,0,alpha),0)
        self.assertEqual(green_colour(255,0,0,255),-1)
