"""Regression tests for v0.3.25 audit findings."""
import math
import unittest
import test_optimistic_boundary_and_closures as closure_fixture
from tile_test.driving import choices, position_allowed


class ClosureSnapTests(unittest.TestCase):
    def test_nearest_open_boundary_within_radius(self):
        case=closure_fixture.PartialClosures();case.setUp()
        profile=case.pp['car']
        found=choices(profile,case.p(.41),100,position_filter=position_allowed(profile,case.costs,case.pieces),endpoint_edges={0})
        self.assertEqual(len(found),1)
        self.assertAlmostEqual(found[0][1],.4)
        self.assertAlmostEqual(found[0][2],10,places=3)
        from test_traffic import solve_profiles,CAP
        result,_=solve_profiles(case.pp,[case.p(.1),case.p(.41)],['car','stationary'],[CAP,0],100,car_times=case.costs,car_pieces=case.pieces)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['travel_seconds'],.3*case.base+10/(5/3.6),places=3)


class TrafficDeadlineTests(unittest.IsolatedAsyncioTestCase):
    async def test_slow_decode_stays_pinned_not_shared(self):
        from test_traffic import Client,Session,Response,xyz,BASE
        from test_tiles import FakeStore
        from unittest.mock import patch
        now=[100.]
        c=Client(Session([Response(b'',headers={'Cache-Control':'max-age=1'})]),FakeStore(),'key',clock=lambda:now[0])
        async def decode(*args):
            now[0]+=2
            return ()
        metrics={}
        with patch('tile_test.traffic.client.asyncio.to_thread',side_effect=decode):
            entry,status=await c.fetch('vector',xyz(BASE),{},metrics=metrics)
        self.assertEqual(status,'downloaded')
        self.assertEqual(entry.expires,101.)
        self.assertFalse(c.cache)
        self.assertEqual(metrics['network_seconds'],0.)

    async def test_deadline_before_cooldown_does_not_reserve(self):
        from test_traffic import Client,Session,xyz,BASE
        from test_tiles import FakeStore
        c=Client(Session([]),FakeStore(),'key',clock=lambda:100.)
        c.next_request=110.
        self.assertEqual((await c.fetch('vector',xyz(BASE),{},deadline=101.))[1],'time_limit')
        self.assertFalse(c.used)
        self.assertFalse(c.session.calls)

    async def test_deadline_after_ledger_does_not_start_http(self):
        from test_traffic import Client,Session,xyz,BASE
        from test_tiles import FakeStore
        now=[100.]
        class SlowStore(FakeStore):
            async def async_save(self,data):
                await super().async_save(data)
                now[0]+=2
        c=Client(Session([]),SlowStore(),'key',clock=lambda:now[0])
        self.assertEqual((await c.fetch('vector',xyz(BASE),{},deadline=101.))[1],'time_limit')
        self.assertFalse(c.session.calls)
        self.assertEqual(c.used['vector'],1) # conservative durable reservation


class LongEdgeTests(unittest.TestCase):
    def test_long_edge_and_long_query_never_disappear_from_index(self):
        from test_traffic import profiles,raw,Matcher,Feature,Tile,xyz
        from tile_test.routing import interpolate
        a,b=(48.,11.),(48.2,11.2)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        m=Matcher(pp['car'])
        self.assertEqual(m.long_edges,{0})
        c,d=(48.08,11.08),(48.082,11.082)
        self.assertIn(0,m.candidates(c,d,.0005))
        self.assertIn(0,m.candidates(a,b,.0005))
        f=Feature((c,d),'residential',.5,18.,False,True)
        intervals,_,_=m.vector_intervals({xyz(c):Tile((f,),100.)})
        self.assertIn((0,True),intervals)


class DynamicSourceTests(unittest.TestCase):
    def test_person_reassigned_to_meetup_tracker_rejected(self):
        from test_zone_sources import ZoneRuntime,state
        from test_proximity import BASE,east
        from types import SimpleNamespace,ModuleType
        from unittest.mock import patch
        import sys,tempfile
        with tempfile.TemporaryDirectory() as td:
            c=ZoneRuntime().make(td,[BASE,east(100),east(200)])
            person=state(east(100));person.attributes['source']='device_tracker.meeting'
            helpers=ModuleType('homeassistant.helpers')
            registry=ModuleType('homeassistant.helpers.entity_registry')
            registry.async_get=lambda hass:SimpleNamespace(async_get=lambda entity:SimpleNamespace(platform='meetup'))
            helpers.entity_registry=registry
            with patch.dict(sys.modules,{'homeassistant.helpers':helpers,'homeassistant.helpers.entity_registry':registry}):
                with self.assertRaises(ValueError): c.read_source('person.a',person)
                c.hass.states['person.a']=person
                self.assertIn(2,c.gps_readiness()['gps_missing_sources'])
                registry.async_get=lambda hass:SimpleNamespace(async_get=lambda entity:SimpleNamespace(platform='mobile_app'))
                self.assertEqual(c.read_source('person.a',person)[0],east(100))


class GreenPublicationTests(unittest.TestCase):
    def test_nominal_and_upper_bound_consistent_in_both_publication_paths(self):
        from test_tiles import get_coordinator
        from tile_test.proximity import Groups
        mod=get_coordinator()
        groups=Groups(((48.,11.),(48.1,11.)),(5.,0.),((0,2),(1,)),10.)
        result={'traffic_green_nominal_individual_seconds':[80.,0.], 'traffic_green_upper_individual_seconds':[100.,0.]}
        for expanded in (False,True):
            data={'lower_bound_seconds':90.,'upper_bound_seconds':100.}
            mod.apply_green_eta(data,result,groups,expanded=expanded)
            self.assertEqual(data['individual_seconds'],[80.,0.,80.] if expanded else [80.,0.])
            self.assertEqual(data['travel_seconds'],80.)
            self.assertEqual(data['lower_bound_seconds'],80.)
            self.assertEqual(data['upper_bound_seconds'],100.)
            self.assertEqual(data['optimality_gap_seconds'],20.)


class OverlayTests(unittest.TestCase):
    def test_overlay_is_immutable_profile_scoped_and_equal_to_raw(self):
        from test_traffic import profiles,raw,BASE,east,CAP,solve_profiles
        from tile_test.driving import CostOverlay
        pp=profiles(raw([BASE,east(BASE,100)],[((1,2),{'maxspeed':'36'})]))
        a=pp['car'].arcs[0];key=(a.edge,a.forward);cost=a.base_time_s*2
        times={key:cost};pieces={key:[(0.,1.,cost)]}
        overlay=CostOverlay(pp['car'],times,pieces)
        args=(pp,[BASE,east(BASE,100)],['car','stationary'],[CAP,0],10)
        expected=solve_profiles(*args,car_times=times,car_pieces=pieces)
        times[key]=10000.;pieces[key].clear()
        self.assertEqual(solve_profiles(*args,overlay=overlay),expected)
        with self.assertRaises(TypeError): overlay.times[key]=42.
        with self.assertRaises(AttributeError): overlay.profile=None
        other=profiles(raw([BASE,east(BASE,100)],[((1,2),{'maxspeed':'36'})]))
        with self.assertRaises(ValueError): solve_profiles(other,*args[1:],overlay=overlay)
        self.assertIs(pp['car'].base_times,pp['car'].base_times)


class PBFProbeTests(unittest.TestCase):
    def test_unchanged_sidecar_does_not_get_read_again(self):
        from tile_test import pbf
        from pathlib import Path
        from unittest.mock import patch
        import tempfile
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf';path.write_bytes(b'data')
            side=path.with_name('region.poly');side.write_text('region\n1\n 10 47\n 12 47\n 12 49\n 10 49\n 10 47\nEND\nEND\n')
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            first=provider.probe();self.assertIsNotNone(first)
            with patch.object(Path,'read_bytes',side_effect=AssertionError('unnecessary read')):
                self.assertEqual(provider.probe(),first)
            path.write_bytes(b'changed data')
            self.assertNotEqual(provider.probe(),first)


class IncrementalMergeTests(unittest.TestCase):
    def test_matches_cold_reference_with_append_overlap_and_replacement(self):
        from test_tiles import record
        from tile_test.tiles import MergeBuilder,merge_records
        from tile_test.search import TileCoverage,point_tile
        a=point_tile((48.,11.));b=(a[0],a[1]+1);c=(a[0],a[1]+2)
        n1={'type':'node','id':1,'lat':48.,'lon':11.}
        n2={**n1,'id':2,'lon':11.01};n3={**n1,'id':3,'lon':11.02}
        w1={'type':'way','id':4,'nodes':[1,2],'tags':{'highway':'residential'}}
        w2={**w1,'id':5,'nodes':[2,3]}
        records={a:record(a,[n1,n2,w1],when=1000.)}
        builder=MergeBuilder()
        def compare():
            bbox=TileCoverage(frozenset(records)).bbox
            self.assertEqual(builder.merge(records,bbox,'endpoint'),merge_records(records,bbox,'endpoint'))
        compare();self.assertFalse(builder.incremental)
        records[b]=record(b,[n2,n3,w2],when=1001.)
        compare();self.assertTrue(builder.incremental)
        records[c]=record(c,[n3,w2,n2],when=1002.)
        compare();self.assertTrue(builder.incremental)
        records[b]=record(b,[{**n2,'lon':11.015},n3,w2],when=1003.)
        compare();self.assertFalse(builder.incremental)

    def test_previously_irrelevant_conflict_cannot_become_false_certificate(self):
        from test_tiles import record
        from tile_test.tiles import MergeBuilder,merge_records
        from tile_test.search import TileCoverage,point_tile
        a=point_tile((48.,11.));b=(a[0],a[1]+1);c=(a[0],a[1]+2)
        n={'type':'node','id':1,'lat':48.,'lon':11.}
        changed={**n,'lon':11.001};other={**n,'id':2,'lon':11.01}
        records={a:record(a,[n],when=1000.),b:record(b,[changed],when=1001.)}
        builder=MergeBuilder();bbox=TileCoverage(frozenset(records)).bbox
        self.assertEqual(builder.merge(records,bbox,'endpoint')['tile_conflicts'],0)
        records[c]=record(c,[other,{'type':'way','id':3,'nodes':[1,2],'tags':{'highway':'residential'}}],when=1002.)
        bbox=TileCoverage(frozenset(records)).bbox
        out=builder.merge(records,bbox,'endpoint')
        self.assertEqual(out,merge_records(records,bbox,'endpoint'))
        self.assertEqual(out['tile_conflicts'],1)


class PreparedTrafficTests(unittest.IsolatedAsyncioTestCase):
    async def test_traffic_graph_is_eligible_for_static_prepared_storage(self):
        from test_tiles import get_coordinator
        from types import SimpleNamespace
        from unittest.mock import patch
        from weakref import ref
        import asyncio
        mod=get_coordinator();c=object.__new__(mod.MeetingCoordinator)
        class Graph:
            edges=range(5000)
        graph=Graph()
        c.graph=graph;c.active_records={(1,1):{}};c._profiles_cache=(graph,{'car':SimpleNamespace(graph=graph)},None)
        c.physical_modes=lambda:('car','stationary');c.physical_traffic=lambda:(True,False)
        c.car_only_graph=lambda:True;c.map_conflicting=lambda:False;c.log=lambda *args:None
        saved=[]
        c.prepared_disk=SimpleNamespace(generation=0,save=lambda *args:saved.append(args) or True)
        async def execute(fn,*args):return fn(*args)
        c.hass=SimpleNamespace(async_add_executor_job=execute)
        c.config_entry=SimpleNamespace(async_create_background_task=lambda hass,co,name:asyncio.create_task(co))
        c._prepared_stable=(ref(graph),'car',100.);c._prepared_last={}
        with patch.object(mod.time,'monotonic',return_value=120.):
            c.queue_prepared_snapshot({'calculation_mode':'network','route_available':True,'within_tolerance':False})
            await c._prepared_task
        self.assertEqual(len(saved),1);self.assertEqual(saved[0][1],'car')
        self.assertTrue(c._prepared_last['car'][2])


class IncrementalWalkingTests(unittest.TestCase):
    def test_append_shortcut_decreases_old_labels_and_matches_cold_solver(self):
        from tile_test.routing import from_osm,solve
        from test_traffic import raw
        a,b,c,d=(48.,11.),(48.002,11.001),(48.,11.002),(48.001,11.003)
        pts=[a,b,c,d]
        old=raw(pts,[((1,2,3,4),{'highway':'footway'})])
        new=raw(pts,[((1,2,3,4),{'highway':'footway'}),((1,3),{'highway':'footway'})])
        g=from_osm(old,incremental=True);memo={}
        prior=solve(g,[a,c],speeds=(1.,1.),search_memo=memo)
        self.assertTrue(memo)
        expanded=from_osm(new,g,True)
        got=solve(expanded,[a,c],speeds=(1.,1.),search_memo=memo)
        cold=solve(expanded,[a,c],speeds=(1.,1.))
        self.assertTrue(memo['reused'])
        self.assertLess(got['travel_seconds'],prior['travel_seconds'])
        for k in ('travel_seconds','latitude','longitude','individual_seconds'):
            self.assertEqual(got[k],cold[k])
        # A changed GPS source must force a cold solve.
        solve(expanded,[a,d],speeds=(1.,1.),search_memo=memo)
        self.assertFalse(memo['reused'])


class EnvelopeTests(unittest.TestCase):
    def test_random_envelopes_match_exhaustive_affine_intersections(self):
        from tile_test.driving import minimax_fractions
        from random import Random
        rng=Random(326)
        for _ in range(400):
            groups=[]
            for i in range(rng.randint(2,4)):
                group=[(rng.uniform(1,10),rng.uniform(-5,5),0.,1.)]
                for j in range(rng.randint(5,15)):
                    lo,hi=sorted((rng.randrange(0,11)/10,rng.randrange(0,11)/10))
                    group.append((rng.uniform(1,20),rng.uniform(-10,10),lo,hi))
                groups.append(group)
            lines=[l for group in groups for l in group]
            exhaustive={0.,1.,*(x for l in lines for x in l[2:4])}
            for i,a in enumerate(lines):
                for b in lines[i+1:]:
                    if abs(a[1]-b[1])<1e-12:continue
                    x=(b[0]-a[0])/(a[1]-b[1])
                    if max(a[2],b[2])<=x<=min(a[3],b[3]):exhaustive.add(x)
            def objective(x):return max(min(max(0.,b+m*x) for b,m,l,r in group if l<=x<=r) for group in groups)
            self.assertAlmostEqual(min(map(objective,minimax_fractions(groups))),min(map(objective,exhaustive)),places=8)


class IncrementalTrafficTests(unittest.TestCase):
    def test_added_vector_tile_matches_fresh_overlay_and_leaves_old_unchanged(self):
        from test_traffic_refresh import two_tiles
        from test_traffic import Matcher,Tile
        args,a,b,fs=two_tiles();profile=args['profiles']['car']
        m=Matcher(profile);memo={};first={a:Tile((fs[0],),200.)}
        prior=m.observations(first,{},memo)
        snapshot=(dict(prior[0]),dict(prior[1]),dict(prior[2]),prior[3])
        second={**first,b:Tile((fs[1],),201.)}
        got=m.observations(second,{},memo)
        self.assertIsNotNone(memo['incremental_edges'])
        self.assertEqual(got,Matcher(profile).observations(second,{}))
        self.assertEqual(prior,snapshot)
        # Removing or replacing a tile is deliberately a cold overlay.
        replaced={**second,a:Tile((),202.)}
        got=m.observations(replaced,{},memo)
        self.assertIsNone(memo['incremental_edges'])
        self.assertEqual(got,Matcher(profile).observations(replaced,{}))


class TrafficMemoryTests(unittest.TestCase):
    def test_shared_cache_eviction_is_byte_limited_and_keeps_pin_alive(self):
        from test_traffic import Client,Tile,Run,BASE,xyz
        from test_tiles import FakeStore
        from unittest.mock import patch
        z,x,y=xyz(BASE);a=(z,x,y);b=(z,x+1,y)
        c=Client(None,FakeStore(),'key',clock=lambda:10.)
        t=Tile(bytes(1024),100.);other=Tile(bytes(1024),100.)
        c.cache['raster',a]=t
        run=Run.for_refresh(c,{})
        c.cache['raster',b]=other
        with patch('tile_test.traffic.client.MAX_CACHE_BYTES',1500): c.trim_cache()
        self.assertNotIn(('raster',a),c.cache)
        self.assertIs(run.snapshot['raster',a],t)
        self.assertIn(('raster',b),c.cache)


class FingerprintTests(unittest.TestCase):
    def test_disk_fingerprint_reused_and_mutations_cannot_make_stale_key(self):
        from test_tiles import record
        from tile_test.tiles import TileDisk,record_fingerprint
        from tile_test.prepared import source_key
        from tile_test.search import point_tile
        from unittest.mock import patch
        import tempfile
        key=point_tile((48.,11.));plain=record(key,[{'type':'node','id':1,'lat':48.,'lon':11.}])
        with tempfile.TemporaryDirectory() as td:
            disk=TileDisk(td,'endpoint');written=disk.write(key,plain);loaded=disk.read(key)
            self.assertEqual(source_key({key:plain},'walking'),source_key({key:loaded},'walking'))
            self.assertEqual(written.fingerprint,loaded.fingerprint)
            with patch('tile_test.tiles.json.dumps',side_effect=AssertionError('repeat JSON serialization')):
                self.assertEqual(record_fingerprint(loaded),loaded.fingerprint)
            with self.assertRaises(TypeError):loaded['raw']['elements'][0]['lat']=49.
            before=source_key({key:loaded},'walking');loaded['timestamp']+=1
            self.assertNotEqual(before,source_key({key:loaded},'walking'))


class PreparedMetadataTests(unittest.IsolatedAsyncioTestCase):
    async def test_warm_graph_does_not_merge_raw_records_again(self):
        from test_tiles import CoordinatorTests,record
        from test_traffic import raw,BASE,east
        from tile_test.search import point_tile,TileCoverage
        from tile_test.tiles import merge_records
        from tile_test.prepared import PreparedDisk
        from tile_test.driving import driving_profile
        from pathlib import Path
        from unittest.mock import patch
        import tempfile
        pts=[BASE,east(BASE,100)];r=raw(pts,[((1,2),{})]);key=point_tile(BASE)
        records={key:record(key,r['elements'])};coverage=TileCoverage(frozenset(records))
        meta=merge_records(records,coverage.bbox,'endpoint');meta['osm3s']=meta.pop('raw')['osm3s']
        with tempfile.TemporaryDirectory() as td:
            c,mod=CoordinatorTests().make(td)
            c.settings.update(person_count=2);c.trackers=['person.a','zone.b']
            c.car_modes=[True,False];c.stationary_modes=[False,True];c.traffic_modes=[False,False]
            c.prepared_disk=PreparedDisk(Path(td)/'prepared-v1')
            profile=driving_profile(r)
            self.assertTrue(c.prepared_disk.save(records,'car',profile.graph,{'car':profile},0,meta))
            with patch.object(mod,'merge_records',side_effect=AssertionError('warm graph must not merge')):
                await c.activate(records)
            self.assertEqual(c.graph.edges,profile.graph.edges)
            self.assertEqual(c.cache['tile_signature'],meta['tile_signature'])


class SharedOSMTests(unittest.TestCase):
    def test_compatible_sources_share_and_other_active_tiles_survive_clear(self):
        from test_tiles import record
        from tile_test.tiles import shared_tile_disk
        from tile_test.search import point_tile
        from types import SimpleNamespace
        from pathlib import Path
        import tempfile
        a=point_tile((48.,11.));b=(a[0],a[1]+1)
        with tempfile.TemporaryDirectory() as td:
            h=SimpleNamespace(data={},config=SimpleNamespace(path=lambda *p:str(Path(td,*p))))
            from tile_test.osm_sources import PUBLIC_ENDPOINTS
            a_url,b_url=PUBLIC_ENDPOINTS
            disk=shared_tile_disk(h,{'endpoint':a_url})
            second=shared_tile_disk(h,{'endpoint':b_url})
            self.assertIs(disk,second)
            self.assertIsNot(disk,shared_tile_disk(h,{'endpoint':a_url,'pbf_path':'bayern.pbf'}))
            self.assertIs(shared_tile_disk(h,{'endpoint':a_url,'pbf_path':'bayern.pbf'}),shared_tile_disk(h,{'endpoint':b_url,'pbf_path':'./bayern.pbf'}))
            custom=shared_tile_disk(h,{'endpoint':'https://private.invalid/api'})
            self.assertIsNot(disk,custom)
            self.assertIsNot(custom,shared_tile_disk(h,{'endpoint':'https://other.invalid/api'}))
            self.assertIsNot(custom,shared_tile_disk(h,{'endpoint':'https://private.invalid/api','overpass_fallbacks':a_url}))
            self.assertIs(custom,shared_tile_disk(h,{'endpoint':'https://private.invalid/api'}))
            disk.write(a,record(a));disk.write(b,record(b));disk.protect('first',{a});second.protect('second',{b})
            disk.clear_for('first')
            self.assertIsNone(disk.read(a));self.assertIsNotNone(second.read(b))
            self.assertEqual(second.stats()['tile_cache_total'],1)
            second.release('second');disk.clear();self.assertIsNone(disk.read(b))


class NominalReuseTests(unittest.IsolatedAsyncioTestCase):
    async def test_unmonitored_tile_addition_does_not_repeat_nominal_solve(self):
        from test_traffic_refresh import two_tiles,ClockClient
        from test_traffic import Matcher,Tile,Run,route,solve_profiles
        from unittest.mock import patch
        args,a,b,fs=two_tiles()
        initial,bounds=solve_profiles(**args)
        matcher=Matcher(args['profiles']['car'])
        client=ClockClient({('vector',b):()})
        client.cache['vector',a]=Tile((fs[0],),300.,100.)
        async def execute(fn,*args):return fn(*args)
        with patch('tile_test.traffic.lazy.solve_profiles',wraps=solve_profiles) as nominal:
            result,_,meta,_=await route(client,{'traffic_strategy':'vector'},Run.start(),matcher,execute,args,initial,bounds,{0})
            self.assertEqual(nominal.call_count,1)
        self.assertEqual(client.calls,[('vector',b)])
        self.assertIsNotNone(result)
        self.assertTrue(meta['traffic_path_model_complete'])
        self.assertGreater(result['travel_seconds'],initial['travel_seconds'])


class DirectedReferenceTests(unittest.TestCase):
    def test_fixed_target_against_independent_all_pairs_reference(self):
        """Directed grids with asymmetric costs, unreachable routes, 2–4 sources.

        Floyd–Warshall over the explicit road vertices is independent of the
        production search, pruning, A*, state queue and route reconstruction.
        No turn restrictions or mid-edge snaps in this specific fixture.
        """
        import os,random
        from test_car_profile import raw,CAR_CAP_KMH
        from tile_test.driving import driving_profile,solve_profiles
        from tile_test.routing import distance
        rng=random.Random(326025)
        pts=[(48.+.001*(i//3),11.+.001*(i%3)) for i in range(6)]
        segments=[(0,1),(1,2),(3,4),(4,5),(0,3),(1,4),(2,5)]
        trials=int(os.environ.get('MEETUP_REFERENCE_TRIALS','300'))
        for trial in range(trials):
            matrix=[[0. if i==j else math.inf for j in range(6)] for i in range(6)]
            ways=[]
            for i,j in segments:
                direction=rng.choice(('yes','-1','no','no'))
                f,b=rng.choice((15,30,60,90)),rng.choice((15,30,60,90))
                ways.append(((i+1,j+1),{'oneway':direction,'maxspeed:forward':str(f),'maxspeed:backward':str(b)}))
                length=distance(pts[i],pts[j])
                if direction!='-1': matrix[i][j]=length*3.6/f
                if direction!='yes': matrix[j][i]=length*3.6/b
            for k in range(6):
                for i in range(6):
                    for j in range(6): matrix[i][j]=min(matrix[i][j],matrix[i][k]+matrix[k][j])
            count=rng.randint(2,4);sources=rng.sample(range(6),count);target=sources[-1]
            pp={'car':driving_profile(raw(pts,ways))}
            expected=[matrix[i][target] for i in sources]
            result,_=solve_profiles(pp,[pts[i] for i in sources],['car']*(count-1)+['stationary'],[CAR_CAP_KMH/3.6]*(count-1)+[0.],.05)
            if not all(map(math.isfinite,expected)):
                self.assertIsNone(result,trial)
            else:
                self.assertIsNotNone(result,trial)
                self.assertAlmostEqual(result['travel_seconds'],max(expected),places=6,msg=str(trial))
                for got,want in zip(result['individual_seconds'],expected): self.assertAlmostEqual(got,want,places=6,msg=str(trial))
