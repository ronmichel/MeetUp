"""AP13.4b2a: exact compact component index, against independent oracles."""
import random
import sqlite3
import tempfile
import unittest
from contextlib import closing
from fractions import Fraction
from pathlib import Path
from unittest.mock import patch

import test_tiles
from test_car_profile import raw,profiles,restriction
from test_pbf_sources import fixture,BOX
from tile_test import pbf,pbf_binary
from tile_test.cancellation import SearchSuperseded
from tile_test.pbf_components import (DenseComponents,ComponentBudget,build_public_components,query_members,_RECORD)
from tile_test.pbf_network import PUBLIC_INVENTORY_POLICY


def expected(edges):
    # Independent DFS with exact rational component masses.
    adj={}
    for u,v,w in edges:
        adj.setdefault(u,[]).append(v);adj.setdefault(v,[]).append(u)
    groups=[];seen=set()
    for u in adj:
        if u in seen:continue
        queue=[u];members={u};seen.add(u)
        for a in queue:
            for b in adj[a]:
                if b not in seen:seen.add(b);members.add(b);queue.append(b)
        mass=sum((Fraction(w) for a,b,w in edges if a in members),Fraction(0))
        groups.append((mass,members))
    groups.sort(key=lambda r:r[0],reverse=True)
    if not groups or len(groups)>1 and groups[0][0]==groups[1][0]:return None
    return groups[0][1]


class DenseComponentTests(unittest.TestCase):
    def test_exact_random_components_and_order(self):
        rng=random.Random(741)
        for _ in range(250):
            n=rng.randrange(2,50)
            edges=[(rng.randrange(n),rng.randrange(n),rng.choice((1e-5+1e-12,.1,.2,1.,1e6,1e6+1e-9))) for _ in range(rng.randrange(0,100))]
            edges=[e for e in edges if e[0]!=e[1]]
            want=expected(edges)
            for order in (edges,edges[::-1]):
                union=DenseComponents(bytearray(n*_RECORD.size),n)
                for u,v,w in order:union.add(u,v,w)
                main=union.largest(lambda:None)
                got=None if main is None else {i for i in range(n) if union.find(i)==main}
                self.assertEqual(got,want)

    def test_nearly_equal_component_masses_do_not_round_to_tie(self):
        from math import nextafter,inf
        union=DenseComponents(bytearray(5*_RECORD.size),5)
        union.add(0,1,1e6);union.add(0,1,.1)
        union.add(2,3,1e6);union.add(2,3,nextafter(.1,inf))
        main=union.largest(lambda:None)
        self.assertEqual({i for i in range(5) if union.find(i)==main},{2,3})
        self.assertIsNone(union.find(4))


class ComponentIndexTests(unittest.TestCase):
    def db(self,data):
        db=sqlite3.connect(':memory:')
        db.executescript(pbf.DDL)
        for el in data['elements']:
            t=el.get('tags',{})
            if el['type']=='node':
                db.execute('INSERT INTO nodes VALUES (?,?,?,?)',(el['id'],pbf.compact_coord(el['lat']),pbf.compact_coord(el['lon']),pbf.compact_json(t)))
            elif el['type']=='way':
                db.execute('INSERT INTO ways VALUES (?,?,?)',(el['id'],pbf.pack_refs(el['nodes']),pbf.compact_json(t)))
            elif el['type']=='relation':
                db.execute('INSERT INTO relations VALUES (?,?)',(el['id'],pbf.compact_json(el)))
        db.execute('INSERT INTO public_network_limits VALUES (?,?,?,?)',(PUBLIC_INVENTORY_POLICY,1000,10**12,0))
        return db

    def test_full_source_matches_driving_profile_with_remote_links_and_exclusions(self):
        points=[(48.,11+i*.001) for i in range(12)]
        data=raw(points,[((1,2),{}),((3,4,5),{}),((2,6,3),{}),
                         ((7,8,9),{'access':'private'}),((10,11,12),{}),
                         ((4,10),{}),((4,5,4),{}),((8,9),{})],
                 restrictions=(restriction(100,105,4,'no_left_turn'),))
        # Unsupported via-way restriction removes way 105, not its
        # from or to ways. Blocked node 11 breaks the remote component.
        data['elements'][-1]['members'][-1]={'type':'way','ref':105,'role':'via'}
        data['elements'][10]['tags']={'barrier':'bollard'}
        car=profiles(data)['car'];components,main=car.gps_components
        want=frozenset(n for n,root in components.items() if root==main)
        with tempfile.TemporaryDirectory() as td,closing(self.db(data)) as db:
            self.assertEqual(build_public_components(db,td),'ready')
            self.assertEqual(query_members(db,range(1,14)),want)
            self.assertEqual(query_members(db,(999,)),frozenset())
            self.assertIsNone(query_members(db,range(100),max_nodes=5))
            self.assertEqual(db.execute("SELECT count(*) FROM sqlite_temp_master WHERE name LIKE 'component_%'").fetchone()[0],0)

    def test_budget_and_cancellation_publish_no_partial_membership(self):
        data=raw([(48.,11.),(48.,11.001),(48.,11.002)],[((1,2,3),{})])
        with tempfile.TemporaryDirectory() as td:
            for budget in (ComponentBudget(max_slots=2),ComponentBudget(max_segments=1),ComponentBudget(max_seconds=0.)):
                with closing(self.db(data)) as db:
                    self.assertNotEqual(build_public_components(db,td,budget=budget),'ready')
                    self.assertIsNone(query_members(db,(1,2,3)))
                    self.assertEqual(db.execute("SELECT count(*) FROM sqlite_temp_master WHERE name LIKE 'component_%'").fetchone()[0],0)
            with closing(self.db(data)) as db:
                count=0
                def cancel():
                    nonlocal count
                    count+=1
                    return count>=6
                with self.assertRaises(SearchSuperseded):build_public_components(db,td,cancel=cancel)
                self.assertIsNone(query_members(db,(1,2,3)))
                self.assertEqual(db.execute("SELECT count(*) FROM sqlite_temp_master WHERE name LIKE 'component_%'").fetchone()[0],0)

    def test_exact_tie_is_not_certified_and_sparse_osm_ids_roundtrip(self):
        # Identical coordinates on disconnected ways create exact tie.
        data=raw([(48.,11.),(48.,11.001)]*2,[((1,2),{}),((3,4),{})])
        with tempfile.TemporaryDirectory() as td,closing(self.db(data)) as db:
            self.assertEqual(build_public_components(db,td),'no_unique_main')
            self.assertIsNone(query_members(db,range(1,5)))
        ids={1:400000000000,2:400000004096,3:900000000000}
        data=raw([(48.,11.),(48.,11.001),(48.,11.002)],[((1,2,3),{})])
        for el in data['elements']:
            if el['type']=='node':el['id']=ids[el['id']]
            else:el['nodes']=[ids[n] for n in el['nodes']]
        with tempfile.TemporaryDirectory() as td,closing(self.db(data)) as db:
            self.assertEqual(build_public_components(db,td),'ready')
            self.assertEqual(query_members(db,ids.values()),frozenset(ids.values()))

    def test_legacy_index_is_read_only_without_component_metadata(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'bayern-latest.osm.pbf';fixture(path)
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            with patch.object(pbf,'stream_pbf',pbf_binary.stream):self.assertTrue(provider.prepare())
            version=provider.probe()
            with sqlite3.connect(provider.index) as db:
                db.execute('DROP TABLE public_main_metadata')
                db.execute('DROP TABLE public_main_nodes')
            before=provider.index.read_bytes()
            with patch.object(pbf,'build_index',side_effect=AssertionError('no forced rebuild')):
                self.assertIsNone(provider.public_main_members(version,(1,2)))
                self.assertTrue(provider.ready())
            self.assertEqual(provider.index.read_bytes(),before)
