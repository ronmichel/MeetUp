"""v0.3.9: binary fixtures, cache migration, geographic safety and HTTP fallback."""
import gzip
import json
import struct
import tempfile
import time
import unittest
import zlib
from hashlib import sha256
from pathlib import Path
from unittest.mock import patch

import test_tiles as fixtures
from test_tiles import record, get_coordinator
from tile_test import pbf, pbf_binary
from tile_test.osm_sources import fallback_endpoints, PUBLIC_ENDPOINTS
from tile_test.search import point_tile
from tile_test.tiles import TileDisk, merge_records
from tile_test.tile_grid import CACHE_SCHEMA, tile_bbox
from tile_test.routing import from_osm
from tile_test.driving import driving_profile

KEY=point_tile((47.95,56.36))
BOX=tile_bbox(KEY)
TS='2026-11-24T16:00:00Z'


def vint(x):
    x &= (1<<64)-1
    out=bytearray()
    while x>=128:
        out.append((x&127)|128);x>>=7
    out.append(x);return bytes(out)


def num(n,v): return vint(n*8)+vint(v)
def text(n,b): return vint(n*8+2)+vint(len(b))+b
def zz(x): return (x<<1)^(x>>63)
def pack(n,values): return text(n,b''.join(vint(x) for x in values))
def delta(seq): return [zz(x-y) for x,y in zip(seq,[0,*seq[:-1]])]


def blob(kind,data,compressed=True):
    payload=num(2,len(data))+text(3,zlib.compress(data)) if compressed else text(1,data)
    header=text(1,kind)+num(3,len(payload))
    return struct.pack('>I',len(header))+header+payload


def fixture(path,*,orphan_via=False):
    """Hand-encoded valid PBF, not a mock of the reader or SQL index."""
    s,w,n,e=BOX;lat=(s+n)/2;lon=(w+e)/2
    # Way 100 crosses the box with neither endpoint inside; 101 has an
    # interior node; 102 is a non-highway; 103 is a physical barrier.
    coords=[(lat,w-.01),(lat,e+.01),(lat,lon),(lat+.001,lon),
            (lat+.002,lon),(lat+.003,lon),(lat+.004,lon),(lat+.005,lon)]
    st=['','highway','residential','barrier','gate','kerb','access','no','fence','building','yes','type','restriction','from','to','via','no_left_turn','name','test']
    string_table=b''.join(text(1,v.encode()) for v in st)
    dense=pack(1,delta(list(range(1,9))))+pack(8,delta([round(a*1e7) for a,b in coords]))+pack(9,delta([round(b*1e7) for a,b in coords]))
    dense+=pack(10,[0,0,3,4,17,18,0,0,3,5,0,3,5,6,7,0,0,0])
    def way(i,refs,k,v): return text(3,num(1,i)+pack(2,[k])+pack(3,[v])+pack(8,delta(refs)))
    ways=way(100,[1,2],1,2)+way(101,[3,4],1,2)+way(102,[5,7],9,10)+way(103,[7,8],3,8)
    rel=text(4,num(1,200)+pack(2,[11,12])+pack(3,[12,16])+pack(8,[13,15,14])+pack(9,delta([100,3,101]))+pack(10,[1,0,1]))
    if orphan_via:
        # A malformed restriction with a via node but no from/to way.
        # The full source's driving_profile can exclude every incident
        # road, but a full-way tile query has no parent link to load it.
        rel+=text(4,num(1,201)+pack(2,[11,12])+pack(3,[12,16])+pack(8,[15])+pack(9,delta([1]))+pack(10,[0]))
    header=text(4,b'OsmSchema-V0.6')+text(4,b'DenseNodes')+num(32,1795536000)
    data=text(1,string_table)+text(2,text(2,dense))+text(2,ways)+text(2,rel)
    path.write_bytes(blob(b'OSMHeader',header,False)+blob(b'OSMData',data))
    poly=path.with_name('bayern.poly')
    poly.write_text(f'Bayern\n1\n {w-.1} {s-.1}\n {e+.1} {s-.1}\n {e+.1} {n+.1}\n {w-.1} {n+.1}\nEND\nEND\n')
    return poly


class LocalPbfTests(unittest.TestCase):
    def test_actual_binary_and_reuse(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path)
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):
                r=provider.tile(BOX,1_000_000)
            self.assertIsNotNone(r)
            from tile_test.routing import distance
            limit=provider.geometry_limit(r['pbf_version'])
            self.assertIsNotNone(limit)
            self.assertEqual(limit[1],'segment_span')
            got={(e['type'],e['id']):e for e in r['raw']['elements']}
            self.assertEqual(set(got),{('way',100),('way',101),('way',103),('relation',200),*(('node',i) for i in (1,2,3,4,6,7,8))})
            self.assertEqual(got['node',3]['tags'],{'barrier':'gate','name':'test'})
            self.assertNotIn('tags',got['node',1]);self.assertNotIn(('node',5),got)
            self.assertEqual(got['way',100]['nodes'],[1,2]);self.assertEqual(got['relation',200]['members'][1],{'type':'node','ref':3,'role':'via'})
            a,b=(tuple(got['node',i][k] for k in ('lat','lon')) for i in (1,2))
            self.assertGreaterEqual(limit[0],distance(a,b)/2)
            self.assertIsNone(provider.geometry_limit('another-version'))
            # Node 3 is a blocked vehicle gate; way 101 does not enter
            # the public graph. The exact unique main contains 1 and 2.
            self.assertEqual(provider.public_main_members(r['pbf_version'],range(1,9)),frozenset({1,2}))
            self.assertEqual(provider.public_main_members(r['pbf_version'],(3,999)),frozenset())
            self.assertIsNone(provider.public_main_members('another-version',(1,2)))
            self.assertIsNotNone(r['raw']['osm3s']['timestamp_osm_base'])
            # Compare to independent fixture for exact elements and both routing profiles.
            s,w,n,e=BOX; lat=(s+n)/2; lon=(w+e)/2
            coords={1:(lat,w-.01),2:(lat,e+.01),3:(lat,lon),4:(lat+.001,lon),6:(lat+.003,lon),7:(lat+.004,lon),8:(lat+.005,lon)}
            expected=[{'type':'node','id':i,'lat':round(a*1e7)/1e7,'lon':round(b*1e7)/1e7} for i,(a,b) in coords.items()]
            expected[2]['tags']={'barrier':'gate','name':'test'}
            expected[4]['tags']={'barrier':'kerb','access':'no'}
            expected.extend([{'type':'way','id':i,'nodes':refs,'tags':tags} for i,refs,tags in [(100,[1,2],{'highway':'residential'}),(101,[3,4],{'highway':'residential'}),(103,[7,8],{'barrier':'fence'})]])
            expected.append({'type':'relation','id':200,'tags':{'type':'restriction','restriction':'no_left_turn'},'members':[{'type':'way','ref':100,'role':'from'},{'type':'node','ref':3,'role':'via'},{'type':'way','ref':101,'role':'to'}]})
            raw={'elements':expected,'osm3s':r['raw']['osm3s']}
            self.assertEqual(got,{(el['type'],el['id']):el for el in expected})
            mod=get_coordinator();parsed=mod.parse_map(json.dumps(raw).encode())
            self.assertEqual(len(from_osm(parsed).edges),len(from_osm(r['raw']).edges))
            self.assertEqual(len(driving_profile(parsed).graph.edges),len(driving_profile(r['raw']).graph.edges))
            second=pbf.PBFProvider(path,provider.index)
            with patch.object(pbf,'build_index',side_effect=AssertionError('must reuse index')):
                self.assertEqual(second.tile(BOX,1_000_000)['raw'],r['raw'])
            self.assertIsNone(second.tile(BOX,10))
            self.assertIsNotNone(second.tile(BOX,1_000_000))
            self.assertIsNone(second.tile((1,1,1.01,1.01),1_000_000))

    def test_legacy_geometry_limit_needs_no_rebuild_or_migration(self):
        import sqlite3
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path)
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):
                r=provider.tile(BOX,1_000_000)
            version=r['pbf_version']
            new=provider.geometry_limit(version)
            with sqlite3.connect(provider.index) as db:db.execute('DROP TABLE geometry_limits')
            reopened=pbf.PBFProvider(path,provider.index)
            original=provider.index.read_bytes()
            with patch.object(pbf,'build_index',side_effect=AssertionError('no migration or rebuild')):
                old=reopened.geometry_limit(version,legacy_seconds=10.)
                self.assertEqual(old[1],'legacy_way_span')
                self.assertGreaterEqual(old[0]+.01,new[0])
                self.assertEqual(reopened.geometry_limit(version),old)
            self.assertEqual(provider.index.read_bytes(),original)

    def test_public_inventory_and_bounded_legacy_read(self):
        import sqlite3
        from tile_test.routing import distance
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path)
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):
                r=provider.tile(BOX,1_000_000)
            version=r['pbf_version']
            new=provider.public_network_limit(version)
            self.assertEqual(new.kind,'indexed_inventory')
            self.assertEqual(new.potential_segments,2)
            self.assertEqual(new.unparented_via,0)
            nodes={e['id']:(e['lat'],e['lon']) for e in r['raw']['elements'] if e['type']=='node'}
            self.assertGreaterEqual(new.length_upper_mm,1000*(distance(nodes[1],nodes[2])+distance(nodes[3],nodes[4])))
            self.assertIsNone(provider.public_network_limit('wrong-version'))
            with sqlite3.connect(provider.index) as db:
                db.execute('UPDATE public_network_limits SET policy=-1')
            self.assertIsNone(provider.public_network_limit(version))
            with sqlite3.connect(provider.index) as db:
                db.execute('DROP TABLE public_network_limits')
            original=provider.index.read_bytes()
            small=pbf.PBFProvider(path,provider.index)
            self.assertIsNone(small.public_network_limit(version,legacy_max_ways=1))
            old=pbf.PBFProvider(path,provider.index)
            with patch.object(pbf,'build_index',side_effect=AssertionError('no migration or rebuild')):
                limit=old.public_network_limit(version,legacy_seconds=10.)
                self.assertEqual(limit.kind,'legacy_inventory')
                self.assertEqual(limit.potential_segments,new.potential_segments)
                self.assertEqual(limit.length_upper_mm,new.length_upper_mm)
                self.assertEqual(limit.unparented_via,new.unparented_via)
                self.assertIs(old.public_network_limit(version),limit)
            self.assertEqual(provider.index.read_bytes(),original)

    def test_unparented_via_restriction_prevents_additive_car_proof(self):
        from tile_test.multimodal_vehicle_proof import certify_main
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path,orphan_via=True)
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):
                r=provider.tile(BOX,1_000_000)
            self.assertIsNotNone(r)
            self.assertFalse(any(e['type']=='relation' and e['id']==201 for e in r['raw']['elements']))
            limit=provider.public_network_limit(r['pbf_version'])
            self.assertEqual(limit.unparented_via,1)
            cert=certify_main(driving_profile(r['raw']),limit)
            self.assertFalse(cert.stable)
            self.assertEqual(cert.reason,'unparented_via_restriction')
            self.assertIsNone(provider.public_main_members(r['pbf_version'],(1,2)))

    def test_optional_component_sqlite_full_keeps_completed_core_index(self):
        import sqlite3
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path)
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            def fail(db,*args,**kwargs):
                db.execute("INSERT INTO public_main_nodes VALUES (0,X'00')")
                db.execute("INSERT INTO public_main_metadata VALUES (1,1,1)")
                exc=sqlite3.OperationalError('database or disk is full')
                exc.sqlite_errorcode=sqlite3.SQLITE_FULL
                raise exc
            with patch.object(pbf,'stream_pbf',pbf_binary.stream),patch('tile_test.pbf_components.build_public_components',side_effect=fail):
                r=provider.tile(BOX,1_000_000)
            self.assertIsNotNone(r)
            self.assertEqual(provider.status,'ready')
            self.assertIsNone(provider.public_main_members(r['pbf_version'],(1,2)))
            self.assertIsNotNone(provider.public_network_limit(r['pbf_version']))
            with sqlite3.connect(provider.index) as db:
                self.assertEqual(db.execute('PRAGMA quick_check').fetchone(),('ok',))
                self.assertEqual(db.execute('SELECT count(*) FROM public_main_nodes').fetchone()[0],0)
                self.assertEqual(db.execute('SELECT count(*) FROM public_main_metadata').fetchone()[0],0)

    def test_version_change_rebuilds_and_invalid_blob_falls_back(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path);provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):
                first=provider.tile(BOX,1_000_000)
                tmp=Path(td)/'new.pbf';fixture(tmp);tmp.replace(path)
                second=provider.tile(BOX,1_000_000)
                self.assertNotEqual(first['pbf_version'],second['pbf_version'])
                self.assertEqual(first['raw'],second['raw'])
                self.assertIsNone(provider.geometry_limit(first['pbf_version']))
                self.assertIsNotNone(provider.geometry_limit(second['pbf_version']))
                self.assertIsNone(provider.public_network_limit(first['pbf_version']))
                self.assertIsNotNone(provider.public_network_limit(second['pbf_version']))
                self.assertIsNone(provider.public_main_members(first['pbf_version'],(1,2)))
                self.assertEqual(provider.public_main_members(second['pbf_version'],(1,2)),frozenset({1,2}))
                path.write_bytes(b'corrupt')
                self.assertIsNone(provider.tile(BOX,1_000_000))
                self.assertEqual(provider.status,'index_failed')
    def test_unknown_boundary_and_polygon_holes(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';poly=fixture(path);provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            poly.unlink();self.assertIsNone(provider.tile(BOX,100000));self.assertFalse(provider.index.exists())
        outer=[(-2,-2),(-2,2),(2,2),(2,-2),(-2,-2)]
        hole=[(-.1,-.1),(-.1,.1),(.1,.1),(.1,-.1),(-.1,-.1)]
        rings=[(False,outer),(True,hole)]
        self.assertFalse(pbf.covered((-.5,-.5,.5,.5),rings))
        self.assertTrue(pbf.covered((.5,.5,1,1),rings))
        self.assertFalse(pbf.covered((1,1,2,1.5),rings))
    def test_binary_plain_nodes_offsets_and_malformed(self):
        st=text(1,b'')+text(1,b'barrier')+text(1,b'gate')
        node=num(1,zz(99))+pack(2,[1])+pack(3,[2])+num(8,zz(20))+num(9,zz(-10))
        b=text(1,st)+text(2,text(1,node))+num(17,1000)+num(19,-1000000)+num(20,1000000)
        result=list(pbf_binary.primitive(b))[0]
        self.assertAlmostEqual(result['lat'],-.00098);self.assertAlmostEqual(result['lon'],.00099)
        self.assertEqual(result['id'],99);self.assertEqual(result['tags'],{'barrier':'gate'})
        with self.assertRaises(ValueError):list(pbf_binary.fields(b'\x0a\x05a'))


class MigrationTests(unittest.TestCase):
    def test_migrate_newest_source_and_no_resurrection(self):
        with tempfile.TemporaryDirectory() as td:
            base=Path(td)
            for host,stamp,when in [('a','2026-11-24T16:00:00Z',10),('b','2026-11-23T16:00:00Z',20)]:
                folder=base/f'{CACHE_SCHEMA}-{sha256(host.encode()).hexdigest()[:24]}';folder.mkdir()
                with gzip.open(folder/f'{KEY[0]}_{KEY[1]}.json.gz','wt') as f:json.dump(record(KEY,stamp=stamp,when=when),f)
            d=TileDisk(base,'new');self.assertEqual(d.read(KEY)['timestamp'],10)
            self.assertEqual(d.stats()['tile_cache_total'],1)
            self.assertEqual(TileDisk(base,'another').read(KEY),d.read(KEY))
            d.clear();self.assertIsNone(TileDisk(base,'new').read(KEY))


class ProviderTests(unittest.IsolatedAsyncioTestCase):
    async def test_local_tile_bypasses_exhausted_http_budget(self):
        c,mod=fixtures.DownloadTests().make(200,b'{"elements":[]}')
        c.fetch_times=[time.time()]*24;c.next_fetch=time.time()+3600
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path)
            c.pbf_provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):
                self.assertTrue(c.pbf_provider.prepare())
                r=await c.download_tile(BOX)
            self.assertEqual(r['source'],'pbf');self.assertEqual(c.session.calls,0);self.assertEqual(len(c.fetch_times),24)
    async def test_local_start_tiles_in_one_refresh(self):
        pts=[(47.940,56.36),(47.967,56.36),(47.965,56.36)]
        raw=fixtures.CoordinatorTests.road(pts,[(1,3),(3,2)])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw)
            original=c.download_tile
            async def local(b):
                return {**await original(b),'source':'pbf','pbf_version':'v1'}
            c.download_tile=local
            result,_,_=await c.search_tiles(pts)
            self.assertIsNotNone(result)
            self.assertGreaterEqual(len(c.calls),2)
            self.assertFalse(c.fetch_times)
            self.assertTrue(all(r.get('source')=='pbf' for r in c.active_records.values()))
    async def test_outside_coverage_falls_back_to_network_without_index(self):
        c,_=fixtures.DownloadTests().make(200,b'{"elements":[]}')
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path)
            c.pbf_provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            r=await c.download_tile(tile_bbox(point_tile((1,1))))
            self.assertEqual(r['source'],'overpass')
            self.assertEqual(c.session.calls,1)
            self.assertFalse(c.pbf_provider.index.exists())
    async def test_fallback_retry_after_and_shared_budget(self):
        c,mod=fixtures.DownloadTests().make(429,b'busy',{'Retry-After':'600'})
        other,_=fixtures.DownloadTests().make(200,b'{"elements":[]}')
        primary=c.settings['endpoint'];secondary='https://backup.invalid/api'
        c.settings['overpass_fallbacks']=secondary
        first=c.session;second=other.session
        class Session:
            def post(self,url,**kw):return (first if url==primary else second).post(url,**kw)
        c.session=Session()
        result=await c.download_tile(BOX)
        self.assertEqual(result['source'],'overpass');self.assertEqual((first.calls,second.calls),(1,1));self.assertEqual(len(c.fetch_times),2)
        self.assertGreater(c._server_retry[primary][0]-time.time(),599)
        self.assertGreater(c.next_fetch-time.time(),14)
        with self.assertRaises(mod.FetchDeferred):await c.download_tile(BOX)
        self.assertEqual((first.calls,second.calls),(1,1))
        self.assertIn('server_retry',c.budget_store.data)
        with tempfile.TemporaryDirectory() as td:
            c2,_=fixtures.CoordinatorTests().make(td);c2.settings.update(c.settings);c2.budget_store=c.budget_store
            await c2.load_bookkeeping()
            self.assertGreater(c2._server_retry[primary][0]-time.time(),599)
            self.assertEqual(len(c2.fetch_times),2)
    async def test_fallback_does_not_bypass_request_budget(self):
        c,mod=fixtures.DownloadTests().make(429,b'busy');c.settings.update(overpass_fallbacks='https://backup.invalid/api',daily_requests=1)
        with self.assertRaises(mod.FetchDeferred):await c.download_tile(BOX)
        self.assertEqual(c.session.calls,1);self.assertEqual(len(c.fetch_times),1)
    async def test_version_invalidates_active_and_disk_local_tiles(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td);c.active_records={KEY:{**record(KEY),'source':'pbf','pbf_version':'old'}}
            c.tile_disk.write(KEY,c.active_records[KEY]);c.cache={'tile_keys':[list(KEY)]};c.graph=object()
            class Provider:
                def probe(self):return 'new'
            c.pbf_provider=Provider();await c.check_pbf_version()
            self.assertIsNone(c.graph);self.assertEqual(await c.read_tiles([KEY]),{})
    def test_default_pool_no_private_leak(self):
        self.assertEqual(fallback_endpoints(PUBLIC_ENDPOINTS[0],'auto'),PUBLIC_ENDPOINTS)
        self.assertEqual(fallback_endpoints('http://local.invalid/api','auto'),('http://local.invalid/api',))
        with self.assertRaises(ValueError):fallback_endpoints(PUBLIC_ENDPOINTS[0],'ftp://invalid')
