import sys, types, tempfile, unittest, random, math, time
from pathlib import Path
from unittest.mock import patch

root=Path(__file__).parents[1]/'custom_components/meetup'
pkg=types.ModuleType('tile_test'); pkg.__path__=[str(root)]; sys.modules[pkg.__name__]=pkg
from tile_test.tiles import TileDisk, tile_bbox, merge_records
from tile_test.tile_grid import ROW_COUNT
from tile_test.routing import R, bbox_area, from_osm, solve
from osm_fixtures import subset_raw, tiles_for
from tile_test.search import TileCoverage


def record(key, elements=(), stamp='2026-11-24T16:00:00Z', when=1000.):
    return {'bbox':list(tile_bbox(key)), 'timestamp':when,'raw':{'osm3s':{'timestamp_osm_base':stamp},'elements':list(elements)}}


class TileTests(unittest.TestCase):
    def test_max_dimensions_every_latitude_band(self):
        for row in range(ROW_COUNT):
            b=tile_bbox((row,0)); s,w,n,e=b
            c=0 if s<=0<=n else min(abs(s),abs(n))
            self.assertLessEqual(R*math.radians(n-s),5000)
            self.assertLessEqual(R*math.cos(math.radians(c))*math.radians(e-w),5000.000001)
            self.assertLessEqual(bbox_area(b),25)

    def test_synthetic_bbox_tile_count(self):
        b=(47.93,56.345,47.98,56.395)
        keys=tiles_for(b)
        self.assertEqual(len(keys),6)
        coverage=TileCoverage(frozenset(keys))
        self.assertTrue(coverage.contains((47.95,56.36)))

    def test_exact_tile_boundary_and_poles(self):
        for row in (0,100,1000,ROW_COUNT-1):
            key=(row,0); self.assertEqual(tiles_for(tile_bbox(key)),[key])

    def test_no_holes_random_coverage(self):
        rng=random.Random(12)
        for _ in range(400):
            lat=rng.uniform(-84,84); lon=rng.uniform(-178,178)
            b=(lat,lon,lat+.07,lon+.07)
            keys=tiles_for(b); active=TileCoverage(frozenset(keys))
            for i in range(10):
                p=(rng.uniform(b[0],b[2]),rng.uniform(b[1],b[3]))
                self.assertTrue(active.contains(p))

    def test_permanent_atomic_storage_and_corruption(self):
        k=tiles_for((47.93,56.345,47.98,56.395))[0]
        with tempfile.TemporaryDirectory() as td:
            d=TileDisk(td,'https://a.invalid/api'); r=record(k)
            d.write(k,r)
            self.assertEqual(TileDisk(td,'https://a.invalid/api').read(k),r)
            self.assertEqual(d.stats()['tile_cache_total'],1);self.assertGreater(d.stats()['tile_cache_size_bytes'],0)
            self.assertEqual(TileDisk(td,'https://b.invalid/api').read(k),r)
            r['timestamp']=2000.; d.write(k,r);self.assertEqual(d.read(k),r)
            d.path(k).write_bytes(b'invalid gzip'); self.assertIsNone(d.read(k))
            d.write(k,r); self.assertEqual(d.read(k),r)

    def test_dedup_connected_graph_across_tile_boundary(self):
        b=(47.93,56.345,47.98,56.395);keys=tiles_for(b)
        nodes=[{'type':'node','id':i,'lat':lat,'lon':56.36} for i,lat in enumerate((47.94,47.95,47.96),1)]
        a={'type':'way','id':100,'nodes':[1,2],'tags':{'highway':'footway'}}
        z={'type':'way','id':101,'nodes':[2,3],'tags':{'highway':'footway'}}
        records={k:record(k) for k in keys};records[keys[0]]=record(keys[0],[*nodes[:2],a]);records[keys[2]]=record(keys[2],[*nodes,z,a])
        merged=merge_records(records,b,'endpoint')
        self.assertEqual(len(merged['raw']['elements']),5)
        self.assertEqual(merged['tile_conflicts'],0)
        g=from_osm(merged['raw']);self.assertEqual(len(g.edges),2)
        result=solve(g,[(47.94,56.36),(47.95,56.36),(47.96,56.36)],100, speeds=(1.,)*len([(47.94,56.36),(47.95,56.36),(47.96,56.36)]))
        self.assertAlmostEqual(result['latitude'],47.95,places=5)
        records.pop(keys[0]);self.assertEqual(merge_records(records,b,'endpoint')['tile_count'],len(records))

    def test_source_dates_and_conflicts(self):
        b=(47.93,56.345,47.98,56.395);keys=tiles_for(b)
        a={'type':'node','id':1,'lat':47.94,'lon':56.36}; z={**a,'lat':47.9401}
        records={k:record(k,stamp='2026-11-24T16:00:00Z',when=2000) for k in keys}
        way={'type':'way','id':100,'nodes':[1,2],'tags':{'highway':'footway'}}
        other={'type':'node','id':2,'lat':47.95,'lon':56.36}
        records[keys[0]]=record(keys[0],[a,other,way],stamp='2026-07-28T02:16:18Z',when=1000)
        records[keys[1]]=record(keys[1],[z,other,way],when=3000)
        r=merge_records(records,b,'endpoint');self.assertEqual(r['timestamp'],1000);self.assertEqual(r['raw']['osm3s']['timestamp_osm_base'],'2026-07-28T02:16:18Z')
        self.assertEqual(r['tile_conflicts'],1);self.assertTrue(r['tile_snapshot_mixed']);self.assertIn(z,r['raw']['elements']);self.assertNotIn(a,r['raw']['elements'])
        records[keys[0]]['raw']['osm3s']={};self.assertIsNone(merge_records(records,b,'endpoint')['raw']['osm3s']['timestamp_osm_base'])

    def test_synthetic_overpass_retains_full_ways(self):
        raw={'elements':[{'type':'node','id':1,'lat':0,'lon':0},{'type':'node','id':2,'lat':0,'lon':2},{'type':'node','id':3,'lat':5,'lon':5},{'type':'node','id':4,'lat':5,'lon':6},{'type':'way','id':10,'nodes':[1,2],'tags':{'highway':'footway'}},{'type':'way','id':11,'nodes':[3,4]}]}
        subset=subset_raw(raw,(-1,.9,1,1.1));self.assertEqual({x['id'] for x in subset['elements']},{1,2,10})


# Minimal HA shims test the real coordinator.fetch orchestration without a running HA.
import importlib
def load_integration():
    """Import the entry-point module with the HA config schema helper stubbed."""
    ha = types.ModuleType('homeassistant')
    helpers = types.ModuleType('homeassistant.helpers')
    cv = types.ModuleType('homeassistant.helpers.config_validation')
    cv.config_entry_only_config_schema = lambda domain: ('config_entry_only', domain)
    ha.helpers = helpers
    helpers.config_validation = cv
    with patch.dict(sys.modules, {
        'homeassistant': ha,
        'homeassistant.helpers': helpers,
        'homeassistant.helpers.config_validation': cv,
        'tile_test.coordinator': get_coordinator(),
    }):
        return importlib.import_module('tile_test.__init__')


class FakeStore:
    def __init__(self,*args): self.data=None
    async def async_load(self): return self.data
    async def async_save(self,d): self.data=d

class FakeHA:
    async def async_add_executor_job(self,fn,*args): return fn(*args)


def get_coordinator():
    modules={n:types.ModuleType(n) for n in ('homeassistant','homeassistant.const','homeassistant.core','homeassistant.helpers','homeassistant.helpers.aiohttp_client','homeassistant.helpers.event','homeassistant.helpers.storage','homeassistant.helpers.update_coordinator')}
    modules['homeassistant.const'].STATE_UNAVAILABLE='unavailable';modules['homeassistant.const'].STATE_UNKNOWN='unknown'
    modules['homeassistant.core'].callback=lambda f:f
    modules['homeassistant.helpers.aiohttp_client'].async_get_clientsession=lambda h:None
    modules['homeassistant.helpers.event'].async_track_state_change_event=lambda *a:None
    modules['homeassistant.helpers.storage'].Store=FakeStore
    modules['homeassistant.helpers.update_coordinator'].DataUpdateCoordinator=object
    with patch.dict(sys.modules,modules): return importlib.import_module('tile_test.coordinator')


class CoordinatorTests(unittest.IsolatedAsyncioTestCase):
    def make(self,td,raw=None,limit=100):
        mod=get_coordinator();c=object.__new__(mod.MeetingCoordinator)
        c.hass=FakeHA();c.tile_disk=TileDisk(td,'endpoint')
        c.settings={'person_count':3,'max_area':limit,'cache_days':7,'endpoint':'endpoint','max_snap':100,
                    'speed_1':5,'speed_2':5,'speed_3':5,'optimization_tolerance':10}
        c.cache=None;c.graph=None;c.store=FakeStore();c.tile_progress={};c.tile_stats={}
        c.active_records={};c._coverage=None;c._saved_active_index=None;c.conflict_attempts={};c.last_result=None;c.boundary_details=None;c.next_fetch=0.
        c.budget_store=FakeStore();c.fetch_times=[];c.downloads=[];c.fetch_failures=0
        c.log=lambda *a:None;c.log_source_age=lambda:None;c.calls=[]
        async def download(b):
            c.calls.append(tuple(b)); key=tiles_for(b)[0]
            elements=subset_raw(raw,b)['elements'] if raw else []
            return record(key,elements,when=time.time())
        c.download_tile=download
        return c,mod

    @staticmethod
    def road(points, links):
        nodes=[{'type':'node','id':i,'lat':p[0],'lon':p[1]} for i,p in enumerate(points,1)]
        ways=[{'type':'way','id':100+i,'nodes':list(link),'tags':{'highway':'footway'}} for i,link in enumerate(links)]
        return {'elements':nodes+ways}

    async def test_direct_solution_no_unnecessary_download(self):
        from tile_test.search import point_tile
        pts=[(47.951,56.366),(47.951,56.367),(47.951,56.368)]
        self.assertEqual(len({point_tile(p) for p in pts}),1)
        raw=self.road(pts,[(1,2),(2,3)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=self.make(td,raw)
            r,checked,_=await c.search_tiles(pts)
            self.assertTrue(checked);self.assertTrue(r['within_tolerance']);self.assertEqual(len(c.calls),1)
            old=c.graph;r,checked,_=await c.search_tiles(pts)
            self.assertIs(c.graph,old);self.assertEqual(len(c.calls),1)
            c,mod=self.make(td,raw) # restart: permanent cache alone is enough
            r,checked,_=await c.search_tiles(pts)
            self.assertTrue(checked);self.assertEqual(c.calls,[])

    async def test_partial_then_restart_and_revisit(self):
        from tile_test.search import point_tile
        pts=[(47.940,56.36),(47.967,56.36),(47.965,56.36)]
        keys={point_tile(p) for p in pts};self.assertEqual(len(keys),2)
        raw=self.road(pts,[(1,3),(3,2)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=self.make(td,raw)
            r,_,_=await c.search_tiles(pts)
            self.assertIsNone(r);self.assertIsNone(c.cache);self.assertEqual(len(c.calls),1)
            c,mod=self.make(td,raw)
            r,_,_=await c.search_tiles(pts)
            self.assertIsNotNone(r);self.assertEqual(len(c.calls),1)
            self.assertTrue(keys<=set(tuple(k) for k in c.cache['tile_keys']))

    async def test_expired_tile_offline_keeps_complete_graph(self):
        from tile_test.search import point_tile
        pts=[(47.951,56.366),(47.951,56.367),(47.951,56.368)]
        raw=self.road(pts,[(1,2),(2,3)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=self.make(td,raw)
            k=point_tile(pts[0]);c.tile_disk.write(k,record(k,raw['elements'],when=time.time()-8*86400))
            async def fail(b): raise mod.FetchDeferred('cooldown')
            c.download_tile=fail;r,checked,reason=await c.search_tiles(pts)
            self.assertTrue(checked);self.assertIsNotNone(r);self.assertEqual(reason,'cooldown')
            self.assertEqual(c.tile_progress['tiles_expired'],1)
            old=c.graph;await c.search_tiles(pts);self.assertIs(c.graph,old)

    async def test_incomplete_new_area_does_not_replace_old_graph(self):
        pts=[(47.951,56.366),(47.951,56.367),(47.951,56.368)]
        new=[(48.1,56.345),(48.16,56.395),(48.11,56.35)]
        raw=self.road(pts,[(1,2),(2,3)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=self.make(td,raw)
            await c.search_tiles(pts);old=c.graph
            r,_,_=await c.search_tiles(new)
            self.assertIsNone(r);self.assertIs(c.graph,old)

    async def test_no_route_expands_until_detour_found(self):
        from tile_test.search import point_tile
        # Two starts on one side, third on the other. A direct crossing
        # does not exist; the connecting segments are north of both starts.
        k=point_tile((47.95,56.36));s,w,n,e=tile_bbox(k)
        mid=(s+n)/2; width=e-w; height=n-s
        pts=[(mid,w+.2*width),(mid,w+1.8*width),(mid+.002,w+.2*width)]
        roadpts=pts+[(n+.2*height,w+.2*width),(n+.2*height,w+1.8*width)]
        raw=self.road(roadpts,[(1,3),(3,4),(4,5),(5,2)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=self.make(td,raw,limit=400)
            seen=[];r=None
            for _ in range(30):
                before=len(c.calls);r,checked,reason=await c.search_tiles(pts)
                self.assertLessEqual(len(c.calls)-before,1)
                seen.append(r is not None)
                if r and r['within_tolerance']: break
            self.assertFalse(seen[0]);self.assertIsNotNone(r)
            self.assertGreater(r['distance_m'],max(tile_test_distance(pts[0],pts[1])/2,0))
            self.assertTrue(r['within_tolerance'],reason)
            self.assertEqual(len(c.calls),len(set(c.calls)))

    async def test_snap_failure_loads_neighbor(self):
        from tile_test.search import point_tile
        k=point_tile((47.95,56.36));s,w,n,e=tile_bbox(k)
        mid=(s+n)/2;pts=[(mid,e-.0001),(mid+.0001,e-.0001),(mid+.0002,e-.0001)]
        roads=[(mid-.0002,e+.0001),(mid+.0004,e+.0001)]
        raw=self.road(roads,[(1,2)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=self.make(td,raw)
            r,_,_=await c.search_tiles(pts);self.assertIsNone(r)
            r,_,_=await c.search_tiles(pts);self.assertIsNotNone(r)
            self.assertEqual(len(c.calls),2)

    async def test_calculate_publishes_result_and_reuses_unchanged(self):
        pts=[(47.951,56.366),(47.951,56.367),(47.951,56.368)]
        raw=self.road(pts,[(1,2),(2,3)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=self.make(td,raw)
            c.settings.update(interval=20,movement=5)
            c.trackers=['a','b','c'];c.last_points=None;c.last_accuracy=None;c.last_compute=0.
            c.gps_accuracy=[4,4,4];c.positions=lambda:pts
            async def load(points=None): pass
            async def uncertainty(*args): return {'time_uncertainty_seconds':3}
            c.load_cache=load;c.uncertainty=uncertainty
            data=await c._calculate()
            self.assertEqual(data['status'],'optimal_model')
            self.assertTrue(data['boundary_checked']);self.assertEqual(data['time_uncertainty_seconds'],3)
            self.assertEqual(data['lower_bound_seconds'],data['upper_bound_seconds'])
            displayed=mod.publication_data(data)
            self.assertLessEqual(displayed['lower_bound_minutes'],data['lower_bound_seconds']/60+1e-10)
            self.assertGreaterEqual(displayed['upper_bound_minutes'],data['upper_bound_seconds']/60-1e-10)
            old=c.graph;data2=await c._calculate()
            self.assertEqual(data['latitude'],data2['latitude']);self.assertIs(c.graph,old)
            self.assertEqual(len(c.calls),1)


def tile_test_distance(a,b):
    from tile_test.routing import distance
    return distance(a,b)


class DownloadTests(unittest.IsolatedAsyncioTestCase):
    """Exercise real HTTP parsing/backoff with a controlled fake response."""

    def make(self, code, body, headers=None):
        mod=get_coordinator()
        c=object.__new__(mod.MeetingCoordinator)
        c.hass=FakeHA();c.settings={'endpoint':'https://example.invalid/api','max_area':100}
        c.fetch_times=[];c.downloads=[];c.next_fetch=0.;c.fetch_failures=0
        c.budget_store=FakeStore();c.log=lambda *a:None
        class Content:
            async def read(self,n): return body[:n]
            async def iter_chunked(self,n):
                for i in range(0,len(body),n):yield body[i:i+n]
        class Response:
            status=code;reason='simulated';content=Content()
            async def __aenter__(self): return self
            async def __aexit__(self,*args): return False
        resp=Response();resp.headers=headers or {}
        class Session:
            calls=0
            def post(self,*args,**kwargs):
                self.calls+=1
                self.kwargs=kwargs
                return resp
        c.session=Session()
        return c,mod

    async def test_http_retry_after_and_cooldown(self):
        c,mod=self.make(429,b'busy',{'Retry-After':'600'})
        b=tile_bbox(tiles_for((47.93,56.345,47.98,56.395))[0])
        with self.assertRaises(ValueError): await c.download_tile(b)
        self.assertGreaterEqual(c.next_fetch-time.time(),599)
        self.assertEqual(c.fetch_failures,1)
        self.assertEqual(c.budget_store.data['fetch_failures'],1)
        with self.assertRaises(mod.FetchDeferred): await c.download_tile(b)
        self.assertEqual(c.session.calls,1)

    async def test_http_valid_and_full_highway_query(self):
        c,mod=self.make(200,b'{"elements":[]}',{'Retry-After':'30'})
        b=tile_bbox(tiles_for((47.93,56.345,47.98,56.395))[0])
        r=await c.download_tile(b)
        self.assertEqual(r['raw']['elements'],[])
        self.assertGreaterEqual(c.next_fetch-time.time(),29)
        self.assertIn('way["highway"]',c.session.kwargs['data']['data'])
        self.assertEqual(c.session.kwargs['timeout'].total,210)
        self.assertEqual(c.session.kwargs['timeout'].connect,30)

    async def test_http_malformed_and_partial_responses(self):
        b=tile_bbox(tiles_for((47.93,56.345,47.98,56.395))[0])
        for body in (b'{"remark":"timeout","elements":[]}',b'{"elements":[{"type":"node","id":1}]}',b'invalid'):
            c,mod=self.make(200,body)
            with self.assertRaises(ValueError): await c.download_tile(b)
            self.assertEqual(c.fetch_failures,1)

    async def test_daily_budget_prevents_network(self):
        c,mod=self.make(200,b'{"elements":[]}')
        c.fetch_times=[time.time()]*24
        b=tile_bbox(tiles_for((47.93,56.345,47.98,56.395))[0])
        with self.assertRaises(mod.FetchDeferred): await c.download_tile(b)
        self.assertEqual(c.session.calls,0)
