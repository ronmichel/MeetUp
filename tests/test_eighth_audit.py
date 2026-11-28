"""Review v0.2.0: clean setup, compact splits, source names and reverse arcs."""
import asyncio
from collections import Counter
from itertools import permutations
from pathlib import Path
import json
import tempfile
import types
import unittest
from unittest.mock import patch

import test_tiles as fixtures
import test_variable_people as variable
from test_proximity import BASE, east
from test_second_audit import load_ui
from test_stationary import reference_fixed
from tile_test import routing
from tile_test.const import entry_settings
from tile_test.proximity import group_positions, anchor_groups
from tile_test.search import TileCoverage, point_tile
from tile_test.tiles import tile_bbox


class GroupSplitTests(unittest.TestCase):
    def test_compact_pair_split_in_all_24_orders(self):
        # Realizable collinear geometry: either 3+1 partition is allowed,
        # but both compact pairs are much better than a 14.8 m triple.
        p=[BASE,east(1),east(14.8),east(15.8)]
        for order in permutations(range(4)):
            g=group_positions([p[i] for i in order],[10]*4,((0,1,2,3),))
            self.assertEqual(variable.memberships(g,order),{frozenset((0,1)),frozenset((2,3))})
            # Once separated, pairs remain intact in the 10–15 m band.
            self.assertEqual(group_positions([p[i] for i in order],[10]*4,g.members).members,g.members)

    def test_intact_four_group_and_compact_triple(self):
        old=((0,1,2,3),)
        self.assertEqual(group_positions([BASE,east(1),east(13),east(14.9)],[10]*4,old).mode,'co_located')
        g=group_positions([BASE,east(3),east(6),east(20)],[10]*4,old)
        self.assertEqual(g.members,((0,1,2),(3,)))

    def test_mixed_coordinate_types_and_mobile_previous_group(self):
        p=[list(BASE),BASE,list(east(100)),east(112)];a=[None,None,10,10]
        prev=((0,1),(2,3))
        g=anchor_groups(p,a,group_positions(p,a,prev),(0,0,5,5),prev)
        self.assertEqual(g.members,prev); self.assertEqual(g.points[0],BASE)
        same=[list(BASE),BASE,list(BASE),BASE]
        g=anchor_groups(same,[None]*4,group_positions(same,[None]*4),(0,0,5,5))
        self.assertEqual(g.mode,'co_located');self.assertEqual(g.points[0],BASE)


class ConfigAndNamesTests(unittest.TestCase):
    def test_count_dependent_defaults_and_preserved_explicit_limits(self):
        flow,_,_=load_ui()
        for n, expected in ((2,64),(3,64),(4,128)):
            d=variable.settings(n)
            self.assertEqual(flow.default_for('max_area',n),expected)
            self.assertEqual(entry_settings(d,{})['max_area'],expected)
            self.assertEqual(flow.validate(d),{})
            self.assertEqual(d['max_area'],expected)
            self.assertEqual(entry_settings({**d,'max_area':32},{})['max_area'],32)
            self.assertEqual(entry_settings(d,{'max_area':96})['max_area'],96)

    def test_four_person_default_has_room_for_extra_tiles(self):
        r,c=point_tile(BASE); seeds={(r,c+i) for i in (0,1,3,4)}
        area=TileCoverage(frozenset(seeds)).area
        extra=TileCoverage(frozenset(seeds|{(r,c+2)})).area
        self.assertLessEqual(area,64); self.assertLessEqual(extra,64)
        # Smaller XYZ z13 cells fit five in the three-person budget;
        # the four-person budget still accommodates a wider corridor.
        larger=TileCoverage(frozenset((r,c+i) for i in range(7))).area
        self.assertGreater(larger,64)
        self.assertLessEqual(larger,entry_settings(variable.settings(4),{})['max_area'])
        self.assertLessEqual(extra,entry_settings(variable.settings(4),{})['max_area'])

    def test_name_resolution_order_and_whitespace(self):
        _,sensor,_=load_ui(); state=types.SimpleNamespace(attributes={'friendly_name':'  Live Name  '})
        c=types.SimpleNamespace(trackers=['device_tracker.a'],hass=types.SimpleNamespace(states={'device_tracker.a':state}))
        entry=types.SimpleNamespace(name='  Registry Name  ',original_name='  Original  ',device_id='d')
        device=types.SimpleNamespace(name_by_user='  Device Custom  ',name='  Device Original  ')
        er=types.SimpleNamespace(async_get=lambda _:entry); dr=types.SimpleNamespace(async_get=lambda _:device)
        with patch.object(sensor.er,'async_get',create=True,return_value=er),patch.object(sensor.dr,'async_get',create=True,return_value=dr):
            self.assertEqual(sensor.source_name(c,0),'Live Name')
            state.attributes['friendly_name']=' ';self.assertEqual(sensor.source_name(c,0),'Registry Name')
            c.hass.states.clear();self.assertEqual(sensor.source_name(c,0),'Registry Name')
            entry.name=' ';self.assertEqual(sensor.source_name(c,0),'Original')
            entry.original_name=' ';self.assertEqual(sensor.source_name(c,0),'Device Custom')
            device.name_by_user=' ';self.assertEqual(sensor.source_name(c,0),'Device Original')
            device.name=' ';self.assertEqual(sensor.source_name(c,0),'device_tracker.a')
            entry.device_id=None;self.assertEqual(sensor.source_name(c,0),'device_tracker.a')

    def test_manifest_and_translation_placeholders(self):
        p=Path(__file__).parents[1]/'custom_components/meetup'
        manifest=json.loads((p/'manifest.json').read_text());self.assertIn('person',manifest['after_dependencies'])
        def leaves(d,prefix=()):
            if isinstance(d,dict):
                for k,v in d.items():yield from leaves(v,prefix+(k,))
            else:yield prefix
        source=json.loads((p/'strings.json').read_text())
        for path in (p/'translations/de.json',p/'translations/en.json'):
            d=json.loads(path.read_text()); self.assertEqual(set(leaves(d)),set(leaves(source)))
            for key in ('individual_time','departure_time'):
                self.assertIn('{tracker}',d['entity']['sensor'][key]['name'])
            self.assertIn('invalid_speed',d['config']['error'])
            self.assertIn('invalid_person_count',d['config']['error'])


class ReverseAdjacencyTests(unittest.TestCase):
    def test_symmetric_graph_shares_index_lazily(self):
        g=routing.Graph({0:BASE,1:east(100)},[routing.Edge(0,1,100)])
        view,starts,_=routing.snap(g,[east(25),east(75)],100,False)
        self.assertNotIn('reverse_adjacency',g.__dict__);self.assertNotIn('reverse_adjacency',view.__dict__)
        self.assertIs(g.reverse_adjacency,g.adjacency);self.assertIs(view.reverse_adjacency,view.adjacency)
        self.assertAlmostEqual(routing.reverse_distances(view,starts[1],{starts[0]})[starts[0]],50,places=6)

    def test_directed_overlay_exact_transpose_and_parallel_edges(self):
        g=routing.Graph({0:BASE,1:east(100),2:east(200),3:east(300)},[
            routing.Edge(0,1,100,True,False),routing.Edge(0,1,130,False,True),
            routing.Edge(1,2,100,False,True),routing.Edge(2,3,100)])
        view,starts,_=routing.snap(g,[east(25),east(75),east(150)],100,False)
        expected={u:Counter() for u in view.nodes}
        for u,arcs in view.adjacency.items():
            for v,length in arcs:expected[v][(u,length)]+=1
        for u in view.nodes:
            self.assertEqual(Counter(view.reverse_adjacency.get(u,())),expected[u])
        self.assertIsNot(g.reverse_adjacency,g.adjacency)
        self.assertIs(view.reverse_adjacency[3],g.reverse_adjacency[3])
        self.assertIs(view.reverse_adjacency,view.reverse_adjacency)

    def test_reverse_distances_match_independent_reference_after_splitting(self):
        nodes={0:BASE,1:east(100),2:east(200),3:east(300)}
        g=routing.Graph(nodes,[routing.Edge(0,1,100,True,False),routing.Edge(1,2,100),routing.Edge(2,3,100,True,False)])
        points=[east(25),east(150),east(175),east(275)];speeds=(1.,2.,3.,0.)
        ref=reference_fixed(g,points,speeds);result=routing.solve(g,points,speeds=speeds)
        for x,y in zip(ref,result['individual_seconds']):self.assertAlmostEqual(x,y,places=6)
        self.assertIsNone(routing.solve(g,points,speeds=(0.,1.,1.,1.)))


class ProgressTests(unittest.IsolatedAsyncioTestCase):
    def assert_no_search(self,c,r):
        self.assertFalse(r['search_pending']);self.assertFalse(r['search_exhausted'])
        self.assertEqual(r['search_strategy'],'not_required')
        for k in ('tiles_required','tiles_cached','tiles_missing','tiles_expired','search_frontier_tiles','search_area_km2','fixed_unreachable_sources'):
            self.assertNotIn(k,r);self.assertNotIn(k,c.tile_progress)
        for k in ('search_next_lower_seconds','search_next_relevant_lower_seconds'):
            self.assertIsNone(r[k])
        self.assertIsNone(c._routing_context)

    async def test_early_modes_clear_all_old_progress_and_keep_cache_metadata(self):
        stale={'tiles_required':4,'tiles_cached':3,'tiles_missing':1,'tiles_expired':1,'search_pending':True,'search_exhausted':True,'search_strategy':'ellipse_frontier_best_first','search_next_lower_seconds':184.2,'search_next_relevant_lower_seconds':200.,'search_frontier_tiles':3,'search_area_km2':44.,'fixed_unreachable_sources':[2]}
        for mode in ('waiting_for_gps','not_available','co_located','stationary_conflict'):
            with tempfile.TemporaryDirectory() as td:
                p=[BASE,east(4),east(8),east(9)] if mode=='co_located' else [BASE,east(100),east(200),east(300)]
                c=variable.CoordinatorTests().make(td,p,[5]*4,None)
                if mode=='waiting_for_gps':c.positions=lambda: (_ for _ in ()).throw(ValueError('GPS unavailable'))
                elif mode=='not_available':p[0]=(86.,11.)
                elif mode=='stationary_conflict':c.stationary_modes=[True,True,False,False]
                c.tile_progress=dict(stale);c._routing_context=('stale',())
                c.cache={'timestamp':1.,'tile_count':3,'osm3s':{}}
                r=await c._calculate();self.assertEqual(r['status'],mode)
                self.assertEqual(r['tile_count'],3);self.assert_no_search(c,r)
                if mode=='co_located':
                    r=await c._calculate();self.assert_no_search(c,r)

    async def test_grouped_context_cleared_on_success_failure_and_cancel(self):
        p=[BASE,east(4),east(300),east(304)];raw=fixtures.CoordinatorTests.road([BASE,east(500)],[(1,2)])
        with tempfile.TemporaryDirectory() as td:
            c=variable.CoordinatorTests().make(td,p,[5]*4,raw)
            result=await c._calculate();self.assertEqual(result['effective_person_count'],2)
            self.assertIsNone(c._routing_context)
            self.assertEqual(len(c.routing_speeds(p)),4)
            for exc in (RuntimeError('failed'),asyncio.CancelledError()):
                c.last_result=None;c.last_points=None
                async def fail(*args,**kw):
                    self.assertIsNotNone(c._routing_context)
                    raise exc
                c.search_tiles=fail
                with self.assertRaises(type(exc)):await c._calculate()
                self.assertIsNone(c._routing_context)

    async def test_four_seed_cells_with_real_missing_connection(self):
        r,c=point_tile(BASE);keys=[(r,c+i) for i in range(5)]
        coords=[]
        for k in keys:
            s,w,n,e=tile_bbox(k);coords.append(((s+n)/2,(w+e)/2))
        # Overpass returns whole intersecting ways, so the missing tile
        # must contain a connecting way entirely inside it.
        _,w,_,e=tile_bbox(keys[2]);lat=coords[2][0]
        nodes=coords+[(lat,w+.25*(e-w)),(lat,w+.75*(e-w))]
        raw=fixtures.CoordinatorTests.road(nodes,[(1,2),(2,6),(6,7),(7,4),(4,5)])
        p=[coords[i] for i in (0,1,3,4)]
        with tempfile.TemporaryDirectory() as td:
            co,_=fixtures.CoordinatorTests().make(td,raw,limit=entry_settings(variable.settings(4),{})['max_area'])
            co.settings.update(person_count=4, speed_4=5, optimization_tolerance=0)
            for _ in range(9):
                result,_,_=await co.search_tiles(p)
                if result:break
            self.assertIsNotNone(result);self.assertIn(tile_bbox(keys[2]),co.calls)
            self.assertLessEqual(co.coverage().area,128.)
