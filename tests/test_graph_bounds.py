"""Open-node certificates against complete independent reference graphs."""
import itertools
import math
import random
import tempfile
import time
import unittest
from unittest.mock import patch

import test_tiles as fixtures
from test_travel_time import graph, reference
from test_stationary import reference_fixed
from test_local_snap_recovery import KEY, COVER, CENTER, xy, island
from tile_test.graph_bounds import OpenNodeIndex, evaluate
from tile_test.routing import solve, distance, from_osm
from tile_test.search import TileCoverage, Candidate, point_tile
from tile_test.tiles import tile_bbox
from tile_test.bounds import select_time_result

S,W,N,E = tile_bbox(KEY)
H = N-S
D = E-W

def pos(x,y):
    return (S+H*y, W+D*x)

def probe_for(g, points, speeds, candidates=None):
    index=OpenNodeIndex.build(g,COVER)
    candidates=COVER.candidates(points,speeds) if candidates is None else candidates
    bounds={}
    def observer(offsets, settled, cutoff):
        bounds.update(evaluate(index,COVER,candidates,points,speeds,offsets,settled,cutoff))
    out=solve(g,points,speeds=speeds,trace=False,boundary_probe=observer)
    return out,bounds


class GraphBoundTests(unittest.TestCase):
    def test_strict_interior_open_nodes_holes_and_seams(self):
        row,col=KEY
        coverage=TileCoverage(frozenset({KEY,(row,col+1),(row,col+3)}))
        nodes={1:pos(.5,.5),2:pos(1.5,.5),3:pos(2.5,.5),4:pos(3.5,.5),
               5:pos(1,.5),6:(S+1e-6,W+D/2),7:pos(-.1,.5),8:pos(.5,1.1),
               -1:pos(1,.6)}
        g=graph(nodes,[])
        self.assertEqual({u for u,_ in OpenNodeIndex.build(g,coverage).nodes}, {3,6,7,8})

    def test_formula_mobile_uses_all_partners_and_unsettled_cutoff(self):
        points=[pos(.3,.3),pos(.3,.7),pos(.6,.5)]
        p=pos(1.1,.5);speeds=(1.,2.,3.)
        index=OpenNodeIndex(((7,p),))
        times=[{7:500.},{},{7:400.}]
        result=index.mobile(points,speeds,times,600.)
        expected=tuple(max(t,*((v*t+distance(p,points[j]))/(v+speeds[j])
                                 for j in range(3) if j!=i))
                       for i,(t,v) in enumerate(zip((500.,600.,400.),speeds)))
        self.assertEqual(result,expected)
        self.assertEqual(index.mobile(points,speeds,[{}, {}, {}],math.inf),(math.inf,)*3)

    def test_fixed_reverse_uses_anchor_connector_and_individual_speeds(self):
        points=[pos(.3,.3),pos(.3,.7),pos(.6,.5)]
        p=pos(1.1,.5);speeds=(1.,0.,3.)
        index=OpenNodeIndex(((7,p),))
        result=index.fixed(points,speeds,(13.,17.,19.),{7:900.},1000.)
        self.assertAlmostEqual(result[0],distance(points[0],p)+917.)
        self.assertEqual(result[1],math.inf)
        self.assertAlmostEqual(result[2],(distance(points[2],p)+917.)/3.)
        self.assertAlmostEqual(index.fixed(points,speeds,(13.,17.,19.),{},1000.)[0],distance(points[0],p)+1017.)

    def test_pruned_unsettled_mobile_and_reverse_are_not_infinite(self):
        nodes={1:pos(.3,.5),2:pos(.35,.5),3:pos(.4,.5),4:pos(1.1,.5)}
        g=graph(nodes,[(1,2),(2,3),(3,4)])
        points=[nodes[1],nodes[2],nodes[3]]
        for speeds in [(1.,1.,1.),(0.,1.,1.)]:
            with self.subTest(speeds=speeds):
                captured=[]
                exact=solve(g,points,speeds=speeds,trace=False,
                            boundary_probe=lambda offsets,ds,cutoff:captured.append((offsets,ds,cutoff)))
                self.assertIsNotNone(exact)
                self.assertEqual(len(captured),1)
                offsets,ds,cutoff=captured[0]
                self.assertTrue(math.isfinite(cutoff))
                self.assertTrue(all(4 not in d for d in ds) if 0 not in speeds else 4 not in ds)
                _,bounds=probe_for(g,points,speeds)
                self.assertTrue(math.isfinite(bounds['lower_seconds']))
                self.assertGreater(bounds['lower_seconds'],exact['travel_seconds'])

    def test_snap_not_covered_falls_back(self):
        g=graph({1:pos(.5,.5),2:pos(.6,.6)},[(1,2)])
        pts=[pos(.5,.5),pos(.6,.6)]
        candidate=Candidate((1,1),0.,(10.,100.))
        result=evaluate(OpenNodeIndex.build(g,COVER),COVER,[candidate],pts,(1.,1.),(9.,0.),[{1:0.},{2:0.}],math.inf)
        self.assertEqual(result['skip_reason'],'snap_not_covered')
        self.assertNotIn('source_bounds',result)
        fake={'source_bounds':(math.inf,)*2}
        detail=COVER.certificate(pts,{'travel_seconds':100.,'snap_m':[9.,0.]},[candidate],speeds=(1.,1.),graph_bounds=fake)
        self.assertFalse(detail['checked']);self.assertEqual(detail['escape_lower_seconds'],0.)

    def test_split_snap_and_overhanging_full_way(self):
        # Both snaps are in the interior of the same full OSM way; it extends
        # through the tile boundary. Only the real external node is open.
        g=graph({1:pos(.2,.5),2:pos(1.2,.5)},[(1,2)])
        pts=[pos(.3,.5),pos(.5,.5),pos(.6,.5)]
        speeds=(1.,2.,1.)
        exact,bounds=probe_for(g,pts,speeds)
        self.assertEqual(bounds['nodes'],1)
        self.assertTrue(math.isfinite(bounds['lower_seconds']))
        self.assertAlmostEqual(exact['travel_seconds'],reference(g,pts,speeds),places=6)
        self.assertGreater(bounds['lower_seconds'],exact['travel_seconds'])

    def test_new_external_junction_can_restore_route(self):
        nodes={1:pos(.5,.2),2:pos(.5,.5),3:pos(.5,.8),
               4:pos(1.1,.2),5:pos(1.1,.5),6:pos(1.1,.8)}
        links=[(1,4),(2,5),(3,6)]
        base=graph(nodes,links)
        full=graph({**nodes,7:pos(1.3,.5)},links+[(4,7),(5,7),(6,7)])
        points=[nodes[i] for i in (1,2,3)]
        for speeds in ((1.,2.,1.),(1.,0.,2.)):
            old,bounds=probe_for(base,points,speeds)
            self.assertIsNone(old)
            self.assertTrue(math.isfinite(bounds['lower_seconds']))
            expected=(max(reference_fixed(full,points,speeds)) if 0 in speeds
                      else reference(full,points,speeds))
            self.assertTrue(math.isfinite(expected))
            self.assertLessEqual(bounds['lower_seconds'],expected+1e-6)

    def test_probe_does_not_change_solver_or_add_reverse_search(self):
        from tile_test import routing
        nodes={1:pos(.3,.5),2:pos(.5,.5),3:pos(.7,.5),4:pos(1.1,.5)}
        g=graph(nodes,[(1,2),(2,3),(3,4)])
        points=[pos(.33,.5),pos(.52,.5),pos(.68,.5)]
        for speeds in ((1.,2.,1.),(1.,0.,2.)):
            baseline=solve(g,points,speeds=speeds,trace=False,preferred=nodes[2],preference_extra_seconds=10)
            calls=[]
            with patch.object(routing,'reverse_distances',wraps=routing.reverse_distances) as rev:
                result=solve(g,points,speeds=speeds,trace=False,preferred=nodes[2],preference_extra_seconds=10,
                             boundary_probe=lambda *args:calls.append(1))
                self.assertEqual(rev.call_count,int(0 in speeds))
            self.assertEqual(result,baseline);self.assertEqual(calls,[1])

    def test_random_complete_graph_reference_mobile_and_fixed(self):
        rng=random.Random(20261126)
        improved_mobile=improved_fixed=0
        checked_mobile=checked_fixed=0
        # Every new edge is entirely beyond the east side, and every start
        # lies safely inside. This enforces the full-way query contract.
        for count in (2,3,4):
            nodes={i:pos(.15+.13*(i%3),.16+.21*(i//3)) for i in range(6)}
            nodes.update({6+i:pos(1.05+.12*(i%2),.12+.19*(i//2)) for i in range(8)})
            points=[nodes[i] for i in range(count)]
            # Always at least one edge per start; directions are arbitrary.
            for iteration in range(100):
                flag=lambda: rng.choice(((True,True),(True,False),(False,True)))
                links=[(i,6+i,*flag()) for i in range(6)]
                links.extend((i,j,*flag()) for i,j in itertools.combinations(range(14),2)
                             if i<6 and (i,j) not in {(k,6+k) for k in range(6)} and rng.random()<.16)
                # Some complete ways already overhang the active tile.
                known_extra=[(i,j,*flag()) for i,j in itertools.combinations(range(6,14),2) if rng.random()<.12]
                existing=links+known_extra
                occupied={(i,j) for i,j,*_ in existing}
                added=[(i,j,*flag()) for i,j in itertools.combinations(range(6,14),2) if (i,j) not in occupied and rng.random()<.35]
                base=graph(nodes,existing);full=graph(nodes,existing+added)
                speeds=tuple(rng.uniform(.4,3.3) for _ in points)
                candidates=COVER.candidates(points,speeds) if iteration<12 else [Candidate(None,0.,(1000.,)*count)]
                old,bounds=probe_for(base,points,speeds,candidates)
                loaded=math.inf if old is None else old['travel_seconds']
                expected=reference(full,points,speeds)
                self.assertIn('source_bounds',bounds)
                if expected<loaded-1e-6:
                    improved_mobile+=1
                    self.assertLessEqual(bounds['lower_seconds'],expected+1e-6)
                if old is None and math.isinf(bounds['lower_seconds']):
                    self.assertTrue(math.isinf(expected))
                if old is not None:
                    detail=COVER.certificate(points,old,candidates,speeds=speeds,graph_bounds=bounds)
                    selected=select_time_result(old,points,detail,10,speeds)
                    self.assertLessEqual(selected['lower_bound_seconds'],expected+1e-6)
                    if detail['checked']:
                        checked_mobile+=1;self.assertAlmostEqual(loaded,expected,places=6)
                fixed=list(speeds);fixed[rng.randrange(count)]=0.
                if iteration<12:
                    candidates=COVER.candidates(points,fixed)
                else:
                    candidates=[Candidate(None,0.,(1000.,)*count,tuple(0. if v else math.inf for v in fixed))]
                old,bounds=probe_for(base,points,fixed,candidates)
                expected=reference_fixed(full,points,fixed)
                before=reference_fixed(base,points,fixed)
                for i,v in enumerate(fixed):
                    if v and expected[i]<before[i]-1e-6:
                        improved_fixed+=1
                        self.assertLessEqual(bounds['source_bounds'][i],expected[i]+1e-6)
                if old is not None:
                    detail=COVER.certificate(points,old,candidates,speeds=fixed,graph_bounds=bounds)
                    selected=select_time_result(old,points,detail,10,fixed)
                    self.assertLessEqual(selected['lower_bound_seconds'],max(expected)+1e-6)
                    if detail['checked']:
                        checked_fixed+=1;self.assertAlmostEqual(old['travel_seconds'],max(expected),places=6)
                elif math.isinf(bounds['lower_seconds']):
                    self.assertTrue(math.isinf(max(expected)))
        self.assertGreater(improved_mobile,30);self.assertGreater(improved_fixed,30)
        self.assertGreater(checked_mobile,0);self.assertGreater(checked_fixed,0)
        print('random references: improved mobile',improved_mobile,'fixed routes',improved_fixed,
              'certified mobile',checked_mobile,'fixed',checked_fixed)


class IntegrationTests(unittest.IsolatedAsyncioTestCase):
    async def test_barrier_comparison_saves_downloads_and_identical_optimum(self):
        # A U-shaped network beside the east side with no junction outside
        # the covered tile. Air distance to that side is small, road detour long.
        pts=[pos(.94,.30),pos(.94,.70),pos(.94,.72)]
        nodes=pts+[pos(.15,.30),pos(.15,.70)]
        raw=fixtures.CoordinatorTests.road(nodes,[(1,4,5,2,3)])
        results=[]
        for enable in (False,True):
            with tempfile.TemporaryDirectory() as td:
                c,mod=fixtures.CoordinatorTests().make(td,raw,limit=1000)
                c.settings['optimization_tolerance']=0
                c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
                actual=mod.evaluate_graph_bounds
                with patch.object(mod,'evaluate_graph_bounds', side_effect=actual if enable else lambda *args:{'skip_reason':'test_disabled'}):
                    for _ in range(40):
                        r,checked,reason=await c.search_tiles(pts)
                        if checked: break
                self.assertTrue(checked,reason)
                self.assertIsNotNone(r)
                results.append((len(c.calls),r['travel_seconds']))
                if enable:
                    self.assertTrue(c.boundary_details['graph_decisive'])
                    self.assertTrue(c.boundary_details['graph_avoids_expansion'])
                    self.assertEqual(c.boundary_details['graph_lower_seconds'],math.inf)
                    self.assertEqual(c.calls,[])
        self.assertGreater(results[0][0],0)
        self.assertAlmostEqual(results[0][1],results[1][1],places=6)
        expected=reference(from_osm(raw),pts,(5/3.6,)*3)
        self.assertAlmostEqual(results[1][1],expected,places=6)
        print('barrier downloads (geometric, graph):',results[0][0],results[1][0])

    async def test_finite_open_bound_saves_download_with_overhanging_way(self):
        pts=[pos(.94,.30),pos(.94,.70),pos(.94,.72)]
        # Known spur reaches beyond the western boundary, but reaching any
        # possible new junction through it is too slow to improve the answer.
        nodes=pts+[pos(.15,.30),pos(.15,.70),pos(-.5,.30)]
        raw=fixtures.CoordinatorTests.road(nodes,[(1,4,5,2,3),(4,6)])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.settings['optimization_tolerance']=0
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            r,checked,reason=await c.search_tiles(pts)
            self.assertTrue(checked,reason);self.assertEqual(c.calls,[])
            b=c.boundary_details
            self.assertTrue(b['graph_decisive']);self.assertTrue(b['graph_avoids_expansion']);self.assertEqual(b['graph_nodes'],1)
            self.assertTrue(math.isfinite(b['graph_lower_seconds']))
            self.assertGreater(b['graph_lower_seconds'],r['travel_seconds'])
            self.assertLess(b['geometric_escape_lower_seconds'],r['travel_seconds'])
            self.assertAlmostEqual(r['travel_seconds'],reference(from_osm(raw),pts,(5/3.6,)*3),places=6)
            print('finite bound example (seconds): geo',round(b['geometric_escape_lower_seconds'],3),
                  'graph',round(b['graph_lower_seconds'],3),'optimum',round(r['travel_seconds'],3))

    async def test_directed_no_route_exhausts_without_download(self):
        pts=[pos(.3,.4),pos(.5,.4),pos(.7,.4)]
        raw=fixtures.CoordinatorTests.road(pts,[(2,1),(2,3)])
        for way in raw['elements'][-2:]: way['tags']['oneway:foot']='yes'
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            for speed in (5,0):
                c.settings['speed_2']=speed
                r,checked,reason=await c.search_tiles(pts)
                self.assertIsNone(r);self.assertFalse(checked)
                self.assertIn('no reachable open graph attachment',reason)
                self.assertTrue(c.boundary_details['graph_no_route'])
                self.assertTrue(c.tile_progress['search_exhausted'])
                self.assertFalse(c.tile_progress['search_pending']);self.assertEqual(c.calls,[])

    async def test_uncovered_full_radius_prevents_no_route_stop(self):
        pts=[pos(.99,.3),pos(.85,.5),pos(.85,.7)]
        raw=fixtures.CoordinatorTests.road(pts,[(2,1),(2,3)])
        for way in raw['elements'][-2:]: way['tags']['oneway:foot']='yes'
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            async def blocked(b):
                c.calls.append(b);raise mod.FetchDeferred('test budget')
            c.download_tile=blocked
            r,checked,_=await c.search_tiles(pts)
            self.assertIsNone(r);self.assertFalse(checked)
            self.assertTrue(c.boundary_details['graph_checked'])
            self.assertFalse(c.boundary_details['graph_no_route'])
            self.assertFalse(c.boundary_details['graph_snap_radius_covered'])
            self.assertEqual(len(c.calls),1)
            self.assertTrue(c.tile_progress['search_pending'])

    async def test_graph_index_cache_and_conflicts_fallback(self):
        # The geometric escape bound alone is insufficient on this detour.
        pts=[pos(.94,.30),pos(.94,.70),pos(.94,.72)]
        raw=fixtures.CoordinatorTests.road(pts+[pos(.15,.30),pos(.15,.70)],[(1,4,5,2,3)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            records={KEY:fixtures.record(KEY,raw['elements'],when=time.time())}
            await c.activate(records)
            await c.run_solver(pts)
            cached=c._open_node_index
            self.assertIsNotNone(cached)
            await c.run_solver(pts)
            self.assertIs(c._open_node_index,cached)
            for field in ('tile_conflicts','tile_missing_refs'):
                c.cache[field]=1
                await c.run_solver(pts)
                self.assertFalse(c.boundary_details['graph_checked'])
                self.assertEqual(c.boundary_details['graph_skip_reason'],'incomplete_or_conflicting_osm')
                c.cache[field]=0
            row,col=KEY;neighbor=(row,col+1)
            records[neighbor]=fixtures.record(neighbor,[],when=time.time())
            await c.activate(records)
            self.assertIsNone(c._open_node_index)
            await c.run_solver(pts)
            self.assertIsNot(c._open_node_index,cached)

    async def test_geometrically_certified_short_route_needs_no_open_node_index(self):
        raw,pts=island();pts[-1]=xy(0,1)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            await c.activate({KEY:fixtures.record(KEY,raw['elements'],when=time.time())})
            result,checked=await c.run_solver(pts)
            self.assertTrue(checked)
            self.assertTrue(result['within_tolerance'])
            self.assertIsNone(c._open_node_index)
            self.assertEqual(c.boundary_details['graph_skip_reason'],'geometric_certificate_sufficient')

    async def test_alternative_snap_uses_geometric_fallback(self):
        raw,pts=island()
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            r,checked,_=await c.search_tiles(pts)
            self.assertTrue(checked);self.assertEqual(r['snap_strategy'],'alternative_local')
            self.assertFalse(c.boundary_details['graph_checked'])
            self.assertEqual(c.boundary_details['graph_skip_reason'],'alternative_snap')

    async def test_status_sensor_reports_certificate_and_stays_static(self):
        from types import SimpleNamespace
        from test_second_audit import load_ui
        from tile_test.diagnostics import async_get_config_entry_diagnostics
        import json
        pts=[pos(.94,.30),pos(.94,.70),pos(.94,.72)]
        raw=fixtures.CoordinatorTests.road(pts+[pos(.15,.30),pos(.15,.70)],[(1,4,5,2,3)])
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.settings.update(interval=20,movement=5,optimization_tolerance=0)
            c.trackers=['a','b','c'];c.last_points=None;c.last_accuracy=None;c.last_compute=None
            c.gps_accuracy=[4,4,4];c.positions=lambda:pts
            c.tile_disk.write(KEY,fixtures.record(KEY,raw['elements'],when=time.time()))
            async def load(points=None): pass
            c.load_cache=load
            c.data=mod.publication_data(await c._calculate())
            _,sensor,_=load_ui();entry=SimpleNamespace(entry_id='e',title='MeetUp',runtime_data=c)
            entity=sensor.MeetingStatus(c,entry)
            a=entity.extra_state_attributes
            self.assertEqual(entity.native_value,'optimal_model')
            self.assertEqual(a['boundary_method'],'geometric_and_graph')
            self.assertTrue(a['boundary_graph_avoids_expansion']);self.assertTrue(a['boundary_graph_infinite'])
            self.assertIsNone(a['boundary_graph_lower_seconds'])
            self.assertEqual(a['boundary_graph_source_lower_seconds'],[None]*3)
            exported=await async_get_config_entry_diagnostics(None,entry)
            self.assertTrue(exported['status']['boundary_graph_avoids_expansion'])
            json.dumps(exported,allow_nan=False)
            c.data=mod.publication_data(await c._calculate())
            self.assertEqual(entity.extra_state_attributes,a)
            self.assertEqual(c.calls,[])

    async def test_published_diagnostics_no_infinity_or_coordinates(self):
        import json
        from tile_test.diagnostics import SAFE_FIELDS
        mod=fixtures.get_coordinator()
        data={'boundary_graph_lower_seconds':math.inf,'boundary_geometric_lower_seconds':123.45678,
              'boundary_graph_source_lower_seconds':(math.inf,120.12399,math.inf),
              'boundary_graph_infinite':True,'boundary_method':'geometric_and_graph'}
        out=mod.publication_data(data)
        self.assertIsNone(out['boundary_graph_lower_seconds'])
        self.assertEqual(out['boundary_graph_source_lower_seconds'],[None,120.123,None])
        self.assertEqual(out['boundary_geometric_lower_seconds'],123.456)
        json.dumps(out,allow_nan=False)
        self.assertTrue(set(data).issubset(SAFE_FIELDS))
