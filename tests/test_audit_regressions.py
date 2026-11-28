"""Targeted regressions for the 0.1.7 audit; no live HA/Overpass required."""
import asyncio
import itertools
import math
import os
import random
import tempfile
import time
import types
import unittest
from datetime import datetime, timezone
from unittest.mock import patch

import test_tiles as fixtures
from test_tiles import FakeStore, record, get_coordinator
from tile_test.bounds import geometric_lower_m
from tile_test.routing import (
    Edge, Graph, validate_points, distance, edge_best, from_osm,
    nearest, snap, solve, walk_allowed,
)
from tile_test.search import TileCoverage, cell_sides, point_tile, side_bounds, side_samples
from tile_test.tiles import TileDisk, merge_records, tile_bbox, validate_raw
from tile_test.uncertainty import scenarios, estimate


class ValidationTests(unittest.TestCase):
    def test_boolean_fields_rejected(self):
        good = {'type': 'node', 'id': 1, 'lat': 1, 'lon': 2}
        for key in ('id', 'lat', 'lon'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate_raw({'elements': [{**good, key: True}]})
        with self.assertRaises(ValueError):
            validate_raw({'elements': [{'type': 'way', 'id': 1, 'nodes': [True]}]})

    def test_antimeridian_roundoff(self):
        for p in [(0, 179.999999999999), (84.9999999999, -179.99999999999)]:
            s, w, n, e = tile_bbox(point_tile(p))
            self.assertTrue(s <= p[0] <= n and w <= p[1] <= e)

    def test_polar_validation(self):
        with self.assertRaises(ValueError):
            validate_points([(85.5, 1), (84, 1), (84, 2)])

    def test_zero_length_edge(self):
        self.assertTrue(math.isinf(edge_best(Edge(1, 2, 0), [{1: 0}]*3, speeds=(1.,)*len([{1: 0}]*3))[0]))

    def test_preferred_tighter_snap_than_five_cm(self):
        nodes = {1: (0, 0), 2: (0, .004)}
        g = Graph(nodes, [Edge(1, 2, distance(*nodes.values()))])
        p = (.0000002, .002)
        r = solve(g, [(0, 0), (0, .004), (0, .002)], .01, p, 20, speeds=(1.,)*len([(0, 0), (0, .004), (0, .002)]))
        self.assertIsNotNone(r)
        self.assertNotIn('preferred', r)

    def test_partial_response_with_missing_nodes(self):
        mod = get_coordinator()
        with self.assertRaisesRegex(ValueError, 'missing referenced'):
            mod.parse_map(b'{"elements":[{"type":"way","id":2,"nodes":[1,2]}]}')


class MathAndRoutingTests(unittest.TestCase):
    def test_chord_enclosing_circle_stronger(self):
        pts = [(0, 0), (0, .01), (.01*math.sqrt(3)/2, .005)]
        old = max(distance(a, b) for a, b in itertools.combinations(pts, 2))/2
        new = geometric_lower_m(pts)
        self.assertGreater(new, old*1.14)
        # A concrete center is an independent valid upper bound.
        center = (.01*math.sqrt(3)/6, .005)
        self.assertLessEqual(new, max(distance(p, center) for p in pts)+.02)

    def test_stronger_frontier_bound_and_random_certificate(self):
        rng = random.Random(932)
        improved = False
        for _ in range(40):
            p = (47.95, 56.36)
            side = rng.choice(cell_sides(point_tile(p)))
            pts = [(p[0]+rng.uniform(-.04,.04),p[1]+rng.uniform(-.04,.04)) for _ in range(3)]
            samples, spacing = side_samples(side.a, side.b)
            pairs = tuple(itertools.combinations(range(3),2))
            old_pairs = {pair:max(distance(pts[pair[0]],pts[pair[1]]),min(distance(pts[pair[0]],x)+distance(pts[pair[1]],x) for x in samples)-spacing-.02) for pair in pairs}
            old=min(max(old_pairs[tuple(sorted((i,j)))] for j in range(3) if j!=i) for i in range(3))/2
            new,_=side_bounds(side,pts, speeds=(1.,)*len(pts))
            self.assertGreaterEqual(new,old-1e-7)
            improved |= new>old+1e-3
            for _ in range(50):
                f=rng.random(); x=tuple(a+(b-a)*f for a,b in zip(side.a,side.b))
                ds=[distance(a,x) for a in pts]
                self.assertLessEqual(new,(min(ds)+max(ds))/2+1e-7)
        self.assertTrue(improved)

    def test_spherical_index_equals_exhaustive_scan(self):
        rng=random.Random(271)
        for center in [(0,0),(48,11),(84,170),(-80,-179)]:
            nodes={i:(center[0]+rng.uniform(-.03,.03),center[1]+rng.uniform(-.03,.03)) for i in range(130)}
            edges=[Edge(i,j,distance(nodes[i],nodes[j])) for i,j in zip(range(129),range(1,130))]
            # Add a long arc and a crossing that defeat planar lat/lon boxes.
            nodes[130]=(center[0]+.01,center[1]-.15)
            nodes[131]=(center[0]+.01,center[1]+.15)
            edges.append(Edge(130,131,distance(nodes[130],nodes[131])))
            g=Graph(nodes,edges)
            for _ in range(50):
                p=(center[0]+rng.uniform(-.04,.04),center[1]+rng.uniform(-.04,.04))
                indexed=nearest(g,p)
                full=nearest(g,p,indexed=False)
                self.assertEqual(indexed[0],full[0])
                self.assertAlmostEqual(indexed[1],full[1],places=12)
                self.assertAlmostEqual(indexed[2],full[2],places=7)

    def test_index_long_arcs_and_antimeridian(self):
        nodes={1:(70,-170),2:(70,170),3:(20,-120),4:(20,120),5:(-30,1),6:(50,130)}
        g=Graph(nodes,[Edge(i,j,distance(nodes[i],nodes[j])) for i,j in [(1,2),(3,4),(5,6)]])
        for p in [(71,179.99),(25,179),(-5,50),(80,-170)]:
            self.assertEqual(nearest(g,p),nearest(g,p,indexed=False))

    def test_overlay_keeps_base_unchanged_and_parallel_edges(self):
        nodes={1:(0,0),2:(0,.004),3:(.002,.004)}
        g=Graph(nodes,[Edge(1,2,distance(nodes[1],nodes[2]),True,False),Edge(1,2,distance(nodes[1],nodes[2]),False,True),Edge(2,3,distance(nodes[2],nodes[3]))])
        # Identical parallel ways are deduplicated in from_osm; a direct Graph
        # fixture can still carry them. The view must not mutate base data.
        original=list(g.edges); adj=dict(g.adjacency)
        view,starts,offsets=snap(g,[(0,.001),(0,.002),(.001,.004)],100)
        self.assertEqual(g.edges,original)
        self.assertEqual(g.nodes,nodes)
        self.assertEqual(dict(g.adjacency),adj)
        self.assertEqual(len(starts),3)
        self.assertIs(view.base,g)
        for u in view.nodes:
            expected=[]
            for edge in view.edges:
                if edge.u==u and edge.forward: expected.append((edge.v,edge.length))
                if edge.v==u and edge.backward: expected.append((edge.u,edge.length))
            self.assertEqual(sorted(view.adjacency.get(u,[])),sorted(expected))

    def test_symmetric_scenarios_all_permutations(self):
        pts=[(47,11),(47.001,11.002),(47.003,11.001)]; a=[5,30,100]
        expected={tuple(q) for q in scenarios(pts,a)}
        self.assertEqual(len(expected),56)
        for order in itertools.permutations(range(3)):
            got={tuple(q[order.index(i)] for i in range(3)) for q in scenarios([pts[i] for i in order],[a[i] for i in order])}
            self.assertEqual(got,expected)

    def test_uncertainty_clearance_cached_and_fail_fast(self):
        pts=[(0,0),(0,.001),(0,.002)]
        g=Graph({1:pts[0],2:pts[-1]},[Edge(1,2,distance(pts[0],pts[-1]))])
        r=solve(g,pts, speeds=(1.,)*len(pts)); r.update(optimal_latitude=r['latitude'],optimal_longitude=r['longitude'],optimal_distance_m=r['distance_m'],optimal_travel_seconds=r['travel_seconds'])
        class Coverage:
            def __init__(self): self.calls=[]
            def contains(self,p): return True
            def clearance(self,p): self.calls.append(p); return 10000
        c=Coverage(); data=estimate(g,c,pts,[4,10,6],r,(1.,)*3,100)
        self.assertEqual(data['uncertainty_status'],'estimated')
        self.assertEqual(len(c.calls),27)
        self.assertEqual(len(set(c.calls)),27)
        c=Coverage()
        data=estimate(g,c,pts,[400,10,6],r,(1.,)*3,5)
        self.assertEqual(data['uncertainty_status'],'incomplete_scenarios')
        self.assertLess(data['uncertainty_scenarios'],56)
        self.assertIsNone(data['sampled_earliest_seconds'])

    def test_barrier_preserves_approaches_but_never_passage(self):
        nodes=[{'type':'node','id':i,'lat':0,'lon':i*.001} for i in range(1,4)]
        nodes[1]['tags']={'barrier':'gate','locked':'yes'}
        way={'type':'way','id':100,'nodes':[1,2,3],'tags':{'highway':'footway'}}
        g=from_osm({'elements':nodes+[way]})
        self.assertEqual(len(g.edges),2)
        self.assertEqual(len(g.nodes),4)
        self.assertIsNone(solve(g,[(0,.0011),(0,.0029),(0,.0015)], speeds=(1.,)*len([(0,.0011),(0,.0029),(0,.0015)])))
        self.assertIsNotNone(solve(g,[(0,.0011),(0,.0015),(0,.0018)], speeds=(1.,)*len([(0,.0011),(0,.0015),(0,.0018)])))
        nodes[1]['tags']['foot']='yes'
        self.assertIsNone(solve(from_osm({'elements':nodes+[way]}),[(0,.0011),(0,.0029),(0,.0015)], speeds=(1.,)*3))
        nodes[1]['tags']['locked']='no'
        self.assertIsNotNone(solve(from_osm({'elements':nodes+[way]}),[(0,.0011),(0,.0029),(0,.0015)], speeds=(1.,)*len([(0,.0011),(0,.0029),(0,.0015)])))

    def test_area_profile_keeps_only_walkable_perimeters(self):
        self.assertTrue(walk_allowed({'highway':'pedestrian','area':'yes'}))
        self.assertFalse(walk_allowed({'highway':'pedestrian','area':'yes','access':'private'}))
        self.assertFalse(walk_allowed({'highway':'service','area':'yes'}))
        self.assertFalse(walk_allowed({'highway':'motorway','foot':'yes'}))


class TileAuditTests(unittest.TestCase):
    def test_ignore_harmless_conflicts_keep_routing_conflict(self):
        k=point_tile((47.95,56.36)); k2=(k[0],k[1]+1)
        nodes=[{'type':'node','id':1,'lat':47.95,'lon':56.36},{'type':'node','id':2,'lat':47.95,'lon':56.361}]
        way={'type':'way','id':3,'nodes':[1,2],'tags':{'highway':'footway','name':'old'}}
        new={**way,'tags':{'highway':'footway','name':'new','surface':'gravel'}}
        records={k:record(k,[*nodes,way]),k2:record(k2,[*nodes,new],when=2000)}
        coverage=TileCoverage(frozenset(records)); m=merge_records(records,coverage.bbox,'a')
        self.assertEqual(m['tile_conflicts'],0)
        new['tags']['foot']='no'
        m=merge_records(records,coverage.bbox,'a')
        self.assertEqual(m['tile_conflicts'],1)
        self.assertEqual({tuple(k) for k in m['tile_conflict_keys']},set(records))

    def test_stats_and_optional_lru_protect_active(self):
        k=point_tile((47.95,56.36)); k2=(k[0],k[1]+1); k3=(k[0],k[1]+2)
        with tempfile.TemporaryDirectory() as td:
            d=TileDisk(td,'a'); self.assertEqual(d.stats()['tile_cache_total'],0)
            d.write(k,record(k)); d.write(k2,record(k2)); d.write(k3,record(k3))
            self.assertEqual(d.stats()['tile_cache_total'],3)
            os.utime(d.path(k2),(1,1)); os.utime(d.path(k3),(2,2))
            self.assertEqual(d.prune(1,{k}),2)
            self.assertIsNotNone(d.read(k)); self.assertIsNone(d.read(k2))
            self.assertEqual(d.stats()['tile_cache_total'],1)
            d.clear(); self.assertEqual(d.stats()['tile_cache_size_bytes'],0)


class CoordinatorAuditTests(unittest.IsolatedAsyncioTestCase):
    async def test_metadata_only_store_and_restart(self):
        pts=[(47.951,56.366),(47.951,56.367),(47.951,56.368)]
        fixture=fixtures.CoordinatorTests(); raw=fixture.road(pts,[(1,2),(2,3)])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixture.make(td,raw)
            await c.search_tiles(pts)
            self.assertNotIn('raw',c.cache)
            self.assertNotIn('raw',c.store.data)
            original=c.store.data
            c2,_=fixture.make(td,raw); c2.store.data=original
            c2.loaded=False; c2.budget_store=FakeStore(); c2.fetch_times=[]; c2.downloads=[]; c2.fetch_failures=0
            await c2.load_cache()
            self.assertIsNotNone(c2.graph)
            r,checked,_=await c2.search_tiles(pts)
            self.assertTrue(checked); self.assertEqual(c2.calls,[])
            self.assertNotIn('raw',c2.store.data)

    async def test_expired_download_in_last_allowed_step_is_activated(self):
        pts=[(47.951,56.366),(47.951,56.367),(47.951,56.368)]
        fixture=fixtures.CoordinatorTests(); raw=fixture.road(pts,[(1,2),(2,3)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixture.make(td,raw); k=point_tile(pts[0])
            c.tile_disk.write(k,record(k,raw['elements'],when=time.time()-8*86400))
            with patch.object(mod,'MAX_SEARCH_STEPS',1):
                r,checked,reason=await c.search_tiles(pts)
            self.assertIsNotNone(r);self.assertTrue(checked);self.assertIsNone(reason)
            self.assertEqual(c.tile_progress['tiles_expired'],0)
            self.assertLess(time.time()-c.cache['timestamp'],10)

    async def test_final_step_keeps_expansion_pending_without_download(self):
        # The evaluation-only last iteration must still report pending work
        # even though the unreachable for/else fallback has been removed.
        k=point_tile((47.95,56.36));s,w,n,e=tile_bbox(k)
        mid=(s+n)/2
        pts=[(mid,w+.2*(e-w)),(mid,w+1.8*(e-w)),(mid+.002,w+.2*(e-w))]
        raw=fixtures.CoordinatorTests.road(pts+[(n+.001,pts[1][1]),(n+.001,pts[0][1])],[(1,3),(3,5),(2,4)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,raw,limit=400)
            for key in {point_tile(p) for p in pts}:
                c.tile_disk.write(key,record(key,raw['elements'],when=time.time()))
            with patch.object(mod,'MAX_SEARCH_STEPS',0):
                result,checked,reason=await c.search_tiles(pts)
            self.assertIsNone(result)
            self.assertFalse(checked)
            self.assertEqual(reason,'Local search step limit reached; continuing next refresh')
            self.assertTrue(c.tile_progress['search_pending'])
            self.assertFalse(c.tile_progress['search_exhausted'])
            self.assertEqual(c.calls,[])

    async def test_conflict_heals_without_expiry(self):
        fixture=fixtures.CoordinatorTests()
        pts=[(47.940,56.36),(47.967,56.36),(47.965,56.36)]
        raw=fixture.road(pts,[(1,3),(3,2)])
        keys=sorted({point_tile(p) for p in pts})
        with tempfile.TemporaryDirectory() as td:
            c,_=fixture.make(td,raw)
            a=record(keys[0],raw['elements'],when=time.time()-100)
            a['raw']['elements']=[dict(el) for el in a['raw']['elements']]
            a['raw']['elements'][0]['lat']+=.00001
            b=record(keys[1],raw['elements'],when=time.time()-1)
            c.tile_disk.write(keys[0],a);c.tile_disk.write(keys[1],b)
            r,checked,_=await c.search_tiles(pts)
            self.assertIsNotNone(r)
            # The oldest conflicting tile is repaired before its normal expiry.
            self.assertIn(tuple(tile_bbox(keys[0])),c.calls)
            self.assertEqual(c.cache['tile_conflicts'],0)

    async def test_retry_after_cap_and_raw_network_budget(self):
        fixture=fixtures.DownloadTests(); k=point_tile((47.95,56.36)); b=tile_bbox(k)
        c,_=fixture.make(429,b'busy',{'Retry-After':'9999999999'})
        with self.assertRaises(ValueError): await c.download_tile(b)
        self.assertLessEqual(c.next_fetch-time.time(),86400)
        self.assertGreater(c.next_fetch-time.time(),86390)
        # Compressed raw byte measurement is used independently of decoded cap.
        c,_=fixture.make(200,b'{"elements":[]}')
        resp=c.session.post(); c.session.calls=0
        resp.content.total_raw_bytes=7
        await c.download_tile(b)
        self.assertEqual(c.downloads[-1][1],7)
        c,_=fixture.make(200,b'{"elements":[]}')
        c.settings['max_response_mib']=0
        with self.assertRaisesRegex(ValueError,'decoded size'): await c.download_tile(b)

    async def test_new_query_does_not_filter_highway_types(self):
        mod=get_coordinator(); q=mod.query_for(tile_bbox(point_tile((47.95,56.36))))
        for term in ('way["highway"]','node(w.ways)','node.nodes["barrier"]','node.nodes["foot"]','node.nodes["access"]','.plain out skel qt','.tagged out body qt'):
            self.assertIn(term,q)
        self.assertNotIn('highway"~',q)

    async def test_diagnostic_export_redacts_location_and_endpoint(self):
        from tile_test.diagnostics import async_get_config_entry_diagnostics
        private={'latitude':47.123456,'longitude':11.123456,'endpoint':'https://secret.invalid?key=123','trackers':['device_tracker.private'],'bbox':[1,2,3,4],'reason':'secret location','status':'optimal_model','tile_count':3}
        entry=types.SimpleNamespace(runtime_data=types.SimpleNamespace(data=private))
        out=await async_get_config_entry_diagnostics(None,entry)
        self.assertEqual(out['status'],{'status':'optimal_model','tile_count':3})

    async def test_gps_age_advisory_and_optional_rejection(self):
        mod=get_coordinator(); c=object.__new__(mod.MeetingCoordinator)
        c.settings={'max_gps_age_seconds':0}; c.trackers=['a','b','c']; c.log=lambda *args:None
        state=types.SimpleNamespace(state='home',attributes={'latitude':47.,'longitude':11.,'gps_accuracy':5},last_updated=datetime.fromtimestamp(time.time()-3600,timezone.utc))
        c.hass=types.SimpleNamespace(states={'a':state,'b':state,'c':state})
        self.assertEqual(len(c.positions()),3); self.assertEqual(c.gps_metadata()['gps_age_status'],'stale')
        c.settings['max_gps_age_seconds']=60
        with self.assertRaisesRegex(ValueError,'older'): c.positions()

    async def test_cached_neighbor_on_border_crossing_retains_old_tiles(self):
        fixture=fixtures.CoordinatorTests()
        k=point_tile((47.95,56.36)); south,west,north,east=tile_bbox(k)
        lat=(south+north)/2
        pts=[(lat,east-.0003),(lat,east-.0002),(lat,east-.0001)]
        new=[pts[0],pts[1],(lat,east+.0001)]
        raw=fixture.road([*pts,new[2]],[(1,2),(2,3),(3,4)])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixture.make(td,raw)
            await c.search_tiles(pts)
            old_keys=set(c.coverage().keys)
            other=point_tile(new[2])
            c.tile_disk.write(other,record(other,raw['elements'],when=time.time()))
            result,_,_=await c.search_tiles(new)
            self.assertIsNotNone(result)
            self.assertTrue(old_keys<=c.coverage().keys)
            self.assertIn(other,c.coverage().keys)

    async def test_persisted_bad_retry_header_is_repaired_on_disk(self):
        fixture=fixtures.CoordinatorTests()
        with tempfile.TemporaryDirectory() as td:
            c,_=fixture.make(td)
            c.loaded=False;c.budget_store=FakeStore()
            c.fetch_times=[];c.downloads=[];c.fetch_failures=0
            c.budget_store.data={'endpoint':'endpoint','next_fetch':time.time()+1e10}
            await c.load_cache()
            self.assertLessEqual(c.next_fetch-time.time(),86400)
            self.assertEqual(c.budget_store.data['next_fetch'],c.next_fetch)

    async def test_clear_cache_preserves_budget_and_recalc_ignores_movement(self):
        fixture=fixtures.CoordinatorTests()
        pts=[(47.951,56.366),(47.951,56.367),(47.951,56.368)]
        raw=fixture.road(pts,[(1,2),(2,3)])
        class Store(FakeStore):
            async def async_remove(self): self.data=None
        with tempfile.TemporaryDirectory() as td:
            c,_=fixture.make(td,raw)
            c.store=Store();c.budget_store=Store()
            c.budget_store.data={'fetch_times':[123]}
            c._maintenance_lock=asyncio.Lock();c.last_points=pts;c.last_accuracy=[1]*3
            requests=[]
            async def refresh(): requests.append(True)
            c.async_request_refresh=refresh
            await c.search_tiles(pts)
            await c.force_recalculate()
            self.assertIsNone(c.last_points);self.assertEqual(len(requests),1)
            self.assertIsNotNone(c.graph)
            await c.clear_cached_maps()
            self.assertIsNone(c.cache);self.assertIsNone(c.graph);self.assertIsNone(c.store.data)
            self.assertEqual(c.tile_disk.stats()['tile_cache_total'],0)
            self.assertEqual(c.budget_store.data,{'fetch_times':[123]})
            self.assertEqual(len(requests),2)

    async def test_event_threshold_compares_to_last_solved_point(self):
        mod=get_coordinator(); c=object.__new__(mod.MeetingCoordinator)
        c.settings={'person_count':3,'movement':5};c.trackers=['a','b','c'];c.last_points=[(0,0),(0,.01),(0,.02)]
        c.last_accuracy=[4]*3
        c.last_result={'within_tolerance':True,'search_pending':False,'routing_groups':[[1],[2],[3]],'speeds_kmh':[5.,5.,5.]};c.log=lambda *args:None
        requests=[]
        class Entry:
            def async_create_background_task(self,hass,coro,name):
                requests.append(name);coro.close()
        c.config_entry=Entry();c.hass=types.SimpleNamespace(states={})
        async def refresh(): pass
        c.async_request_refresh=refresh
        def state(lon,accuracy=4):
            return types.SimpleNamespace(state='home',attributes={'latitude':0,'longitude':lon,'gps_accuracy':accuracy})
        def event(old,new):
            return types.SimpleNamespace(data={'entity_id':'a','old_state':old,'new_state':new})
        c.hass.states.update(b=state(.01),c=state(.02))
        c._changed(event(state(0),state(.00002)))
        self.assertEqual(requests,[])
        c._changed(event(state(.00002),state(.00006)))
        self.assertEqual(len(requests),1)
        c._changed(event(state(0),state(.000001,20)))
        self.assertEqual(len(requests),2)


if __name__=='__main__':
    unittest.main()
