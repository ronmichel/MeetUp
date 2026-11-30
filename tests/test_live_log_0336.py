"""End-to-end regressions for the second round of field-log optimizations."""
import asyncio
import logging
import os
import tempfile
import time
import unittest
from collections import OrderedDict
from pathlib import Path
from unittest.mock import patch

import test_tiles as fixtures
from test_car_profile import raw, east, BASE
from test_traffic import Client, Response, Session, Tile, Run, route, Matcher, solve_profiles, xyz, CAP
from test_traffic_refresh import ClockClient, two_tiles
from test_compact_pbf_review import write_fixture
from tile_test import pbf, logutil
from tile_test.driving import driving_profile
from tile_test.graph_bounds import OpenNodeIndex
from tile_test.routing import SnapError
from tile_test.search import TileCoverage, point_tile, prioritized
from tile_test.tile_grid import tile_bbox
from tile_test.traffic.lazy import prefetch_witness
from tile_test.traffic.optimization import bounds_and_incumbent


class WarmTraffic(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)

    async def test_witness_prefetch_coalesces_before_first_matching_and_proof(self):
        args,a,b,features=two_tiles()
        initial,bounds=solve_profiles(**args)
        matcher=Matcher(args['profiles']['car'])
        client=ClockClient({('vector',a):(features[0],),('vector',b):(features[1],)})
        old=Tile((),120.,10.)
        client.cache['vector',b]=old
        run=Run.for_refresh(client,{})
        proof_calls=[];matching_calls=[]
        async def execute(fn,*values):
            if getattr(fn,'func',fn)==matcher.observations:
                matching_calls.append(tuple(client.calls))
            if fn is bounds_and_incumbent: proof_calls.append(tuple(client.calls))
            return fn(*values)
        items=(('vector',a),('vector',b))
        result,_,meta,_=await route(client,{'traffic_strategy':'vector'},run,matcher,execute,args,initial,bounds,{0},
                                   full_snap_coverage=True,previous_witness=items)
        self.assertEqual(client.calls,list(items))
        self.assertEqual(matching_calls,[items])
        self.assertEqual(proof_calls,[items])
        self.assertTrue(meta['traffic_model_complete'])
        self.assertGreater(result['travel_seconds'],initial['travel_seconds'])
        self.assertIsNot(run.snapshot['vector',b],old)
        self.assertEqual(set(run.witness_items),set(items))
        frozen=dict(run.snapshot)
        client.now=500.;client.purge()
        again,_,_,_=await route(client,{'traffic_strategy':'vector'},run,matcher,self.execute,args,initial,bounds,{0},
                                full_snap_coverage=True,previous_witness=items)
        self.assertEqual(client.calls,list(items))
        self.assertEqual(run.snapshot,frozen)
        self.assertAlmostEqual(again['travel_seconds'],result['travel_seconds'])

    async def test_optional_renewal_failure_retains_fresh_pinned_version(self):
        args,a,b,_=two_tiles()
        client=ClockClient()
        old=Tile((),120.,10.)
        client.cache['vector',b]=old
        run=Run.for_refresh(client,{})
        run.remaining=15.
        fetch=client.fetch
        async def fail(kind,tile,settings,**kwargs):
            if tile==b:
                client.calls.append((kind,tile))
                return None,'backoff'
            return await fetch(kind,tile,settings,**kwargs)
        client.fetch=fail
        count,_=await prefetch_witness(client,{},run,(('vector',a),('vector',b)),lambda:True)
        self.assertEqual(count,1)
        self.assertEqual(run.witness_errors,{})
        self.assertIs(run.snapshot['vector',b],old)
        self.assertEqual(run.requests,1)
        self.assertEqual(client.calls,[('vector',a),('vector',b)])

    async def test_no_missing_evidence_no_early_refresh_and_quota_cap(self):
        _,a,b,_=two_tiles()
        client=ClockClient();client.cache['vector',b]=Tile((),120.,10.)
        run=Run.for_refresh(client,{});run.remaining=15.;run.max_requests=1
        self.assertEqual(await prefetch_witness(client,{},run,(('vector',b),),lambda:True),(0,0.))
        await prefetch_witness(client,{},run,(('vector',a),('vector',b)),lambda:True)
        self.assertEqual(client.calls,[('vector',a)])
        self.assertEqual(run.requests,1)

    async def test_real_client_early_renewal_charges_existing_ledger(self):
        client=Client(Session([Response(b'')]),fixtures.FakeStore(),'test-key')
        tile=xyz(BASE);now=client.clock();old=Tile((),now+10,now-100)
        client.cache['vector',tile]=old
        try:
            first,status=await client.fetch('vector',tile,{})
            self.assertIs(first,old);self.assertEqual(status,'cache_hit')
            second,status=await client.fetch('vector',tile,{},refresh_before=now+30)
            self.assertEqual(status,'downloaded');self.assertIsNot(second,old)
            self.assertEqual(client.used['vector'],1)
            self.assertEqual(len(client.session.calls),1)
        finally:
            if client._purge_handle:client._purge_handle.cancel()


class PublicComponents(unittest.TestCase):
    def test_incremental_components_equal_cold_and_previous_unchanged(self):
        pts=[east(BASE,v) for v in (0,20,100,140,160)]
        oldraw=raw(pts[:4],[((1,2),{}),((3,4),{})])
        newraw=raw(pts,[((1,2),{}),((3,4),{}),((2,3,5),{})])
        old=driving_profile(oldraw,incremental=True)
        before=dict(old.gps_components[0])
        warm=driving_profile(newraw,old,True)
        cold=driving_profile(newraw,incremental=True)
        self.assertTrue(warm._incremental)
        self.assertEqual(warm.gps_component_state,cold.gps_component_state)
        self.assertEqual(warm.gps_components,cold.gps_components)
        self.assertEqual(old.gps_components[0],before)
        # Removing a way cannot reuse the previous union structure.
        changed=driving_profile(oldraw,warm,True)
        self.assertFalse(getattr(changed,'_incremental',False))
        self.assertEqual(changed.gps_components,old.gps_components)

    def test_unresolved_component_prioritizes_actual_open_boundary(self):
        key=point_tile(BASE);s,w,n,e=tile_bbox(key);lat=(s+n)/2
        points=[(lat,e-.00005),(lat,e+.00015),(lat,w+.002),(lat,w+.012)]
        pp={'car':driving_profile(raw(points,[((1,2),{}),((3,4),{})]))}
        coverage=TileCoverage(frozenset({key}))
        index=OpenNodeIndex.build(pp['car'].graph,coverage)
        gps=[points[0],points[2]];speeds=[CAP,0]
        candidates=coverage.candidates(gps,speeds)
        progress={}
        with self.assertRaisesRegex(SnapError,'connection to main network unresolved'):
            solve_profiles(pp,gps,['car','stationary'],speeds,25,coverage=coverage,index=index,
                           candidates=candidates,fixed_progress=progress,optimize_car_snaps=True,
                           car_start_walk=(False,False))
        self.assertTrue(progress['gps_snap_network_pending'])
        self.assertIn((key[0],key[1]+1),progress['gps_snap_frontier_keys'])
        ranked=prioritized(candidates,None,25,fixed_progress=progress)
        self.assertIn(ranked[0].key,progress['gps_snap_frontier_keys'])
        self.assertEqual(progress['gps_snap_diagnostics'][1]['public'],1)


class LocalMemos(unittest.TestCase):
    def test_index_coverage_cache_respects_backoff_and_file_replacement(self):
        a=(47.95,56.36);b=east(a,100);box=tile_bbox(point_tile(a))
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf'
            write_fixture(path,[(1,*a,{}),(2,*b,{})],[(10,[1,2],{'highway':'residential'})])
            provider=pbf.PBFProvider(path,Path(td)/'index.sqlite')
            self.assertTrue(provider.prepare())
            self.assertEqual(provider.coverage_mask([box]),[True])
            with patch.object(pbf.sqlite3,'connect',wraps=pbf.sqlite3.connect) as connect:
                self.assertEqual(provider.coverage_mask([box,box]),[True,True])
                self.assertEqual(connect.call_count,0)
                provider.note_tile_failure(box,provider._version,provider._index_epoch)
                self.assertEqual(provider.coverage_mask([box]),[False])
                provider._tile_failures[tuple(box)]=time.monotonic()-1
                self.assertEqual(provider.coverage_mask([box]),[True])
                self.assertEqual(connect.call_count,0)
            replacement=Path(td)/'replacement'
            replacement.write_bytes(b'not a sqlite database')
            os.replace(replacement,provider.index)
            self.assertEqual(provider.coverage_mask([box]),[False])

    def test_decoded_memo_is_bounded_and_invalidated_on_replacement(self):
        with tempfile.TemporaryDirectory() as td:
            disk=fixtures.TileDisk(td,'endpoint')
            y,x=point_tile(BASE);keys=[(y,x+i) for i in range(14)]
            memo=OrderedDict()
            for k in keys:disk.write(k,fixtures.record(k))
            disk.read_many_cached(keys,memo)
            self.assertEqual(len(memo),12)
            k=keys[-1];old=memo[k][1]
            with patch.object(disk,'read',wraps=disk.read) as read:
                self.assertIs(disk.read_many_cached([k],memo)[k],old)
                read.assert_not_called()
                disk.write(k,fixtures.record(k,stamp='2026-11-29T16:00:00Z',when=2000.))
                new=disk.read_many_cached([k],memo)[k]
                self.assertIsNot(new,old)
                self.assertEqual(new['timestamp'],2000.)
                read.assert_called_once()
