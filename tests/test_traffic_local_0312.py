"""v0.3.12: mixed evidence, truthful status and smaller local working set."""
import math
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import test_tiles as fixtures
from test_green_raster import GREEN, straight
from test_traffic import BASE, CAP, FakeClient, Feature, Matcher, Run, Tile, east, profiles, raw, route, solve_profiles, xyz, pixel_to_latlon
from test_mode_switches import init_modes
from test_compact_pbf_review import write_fixture
from tile_test import pbf
from tile_test.routing import interpolate
from tile_test.search import TileCoverage, point_tile
from tile_test.tiles import tile_bbox
from tile_test.traffic.matching import segment_overlap

HYBRID={'traffic_strategy':'hybrid','optimization_tolerance':10}
RED=bytes((251,45,9,255))*512*512

class MixedEvidence(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)

    async def test_vector_first_fills_gap_without_raster_and_keeps_directional_rates(self):
        args,t=straight();a,b=args['points'];p=args['profiles']['car'];m=Matcher(p)
        fs=(Feature((a,interpolate(a,b,.5)),'residential',.5,18.,False,True),)
        initial,bb=solve_profiles(**args);c=FakeClient({('vector',t):fs,('raster',t):GREEN})
        r,_,meta,_=await route(c,HYBRID,Run.start(),m,self.execute,args,initial,bb,{0})
        self.assertEqual(c.calls,[('vector',t)])
        self.assertTrue(meta['traffic_path_model_complete']);self.assertTrue(meta['traffic_model_complete'])
        self.assertEqual(meta['traffic_status'],'vector_model')
        self.assertAlmostEqual(r['travel_seconds'],30.,places=3)
        self.assertLessEqual(meta['traffic_local_gap_seconds'],10.+1e-8)
        self.assertAlmostEqual(meta['traffic_path_vector_observed_m'],100.,places=1)
        self.assertAlmostEqual(meta['traffic_path_osm_gap_fallback_m'],100.,places=1)
        self.assertEqual(meta['traffic_path_raster_interval_m'],0.)
        self.assertEqual(meta['traffic_vector_raster_mixed_arcs'],0)
        self.assertEqual(meta['traffic_vector_tiles_used'],1);self.assertEqual(meta['traffic_raster_tiles_used'],0)
        from tile_test.const import DETAILS
        from tile_test.diagnostics import SAFE_FIELDS
        for key in ('traffic_path_model_complete','traffic_optimistic_uncertain_arcs','traffic_path_raster_interval_m','traffic_vector_raster_mixed_arcs'):
            self.assertIn(key,DETAILS);self.assertIn(key,SAFE_FIELDS)
        args={**args,'points':[interpolate(a,b,.25),interpolate(a,b,.75)]}
        r0,bb=solve_profiles(**args)
        r,_,meta,_=await route(c,HYBRID,Run.start(),m,self.execute,args,r0,bb,{0})
        self.assertAlmostEqual(r['travel_seconds'],15.,places=3)

    async def test_cached_red_raster_does_not_override_vector_gap_fallback(self):
        args,t=straight();a,b=args['points'];fs=(Feature((a,interpolate(a,b,.5)),'residential',.5,18.,False,True),)
        m=Matcher(args['profiles']['car']);c=FakeClient({('vector',t):fs,('raster',t):RED});r,bb=solve_profiles(**args)
        c.cache['vector',t]=Tile(fs,time.monotonic()+120);c.cache['raster',t]=Tile(RED,time.monotonic()+120)
        result,_,meta,_=await route(c,HYBRID,Run.start(),m,self.execute,args,r,bb,{0})
        self.assertEqual(c.calls,[])
        self.assertTrue(meta['traffic_path_model_complete']);self.assertTrue(meta['traffic_model_complete'])
        self.assertIsNone(meta['traffic_reason']);self.assertAlmostEqual(result['travel_seconds'],30.,places=3)
        self.assertEqual(meta['traffic_optimistic_uncertain_arcs'],0)

    async def test_complete_detour_unproven_vs_matching_incomplete(self):
        t=xyz(BASE);a,b,c,d,e,f=[pixel_to_latlon(*t,*p) for p in ((1000,2000),(1200,2000),(1800,2000),(2000,2000),(1200,2400),(1800,2400))]
        pp=profiles(raw([a,b,c,d,e,f],[((1,2,3,4),{'maxspeed':'36'}),((2,5,6,3),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[a,d],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
        initial,bb=solve_profiles(**args);m=Matcher(pp['car']);f=Feature((b,interpolate(b,c,.3)),'residential',None,None,False,True)
        client=FakeClient({('vector',t):(f,),('raster',t):RED})
        with self.assertLogs('tile_test.traffic.lazy.detail',level='DEBUG') as logs:
            r,_,meta,_=await route(client,HYBRID,Run.start(),m,self.execute,args,initial,bb,{0})
        self.assertTrue(meta['traffic_path_model_complete']);self.assertFalse(meta['traffic_model_complete'])
        self.assertEqual(meta['traffic_reason'],'optimality_unproven')
        self.assertGreater(meta['traffic_local_gap_seconds'],10)
        self.assertIn('ambiguous',meta['traffic_optimistic_issue_states'])
        self.assertIn('optimistic witness uncertainty',' '.join(logs.output))
        self.assertEqual(client.calls,[('vector',t)])
        mod=fixtures.get_coordinator()
        self.assertEqual(mod.presentation_status({'status':'provisional','traffic_enabled':[True,False],**meta}),'traffic_optimality_unproven')
        self.assertEqual(mod.presentation_status({'status':'provisional','traffic_enabled':[True,False],'traffic_reason':'unobserved_or_ambiguous_path'}),'traffic_matching_incomplete')

    def test_green_cannot_override_closure_or_ambiguity(self):
        args,t=straight();a,b=args['points'];m=Matcher(args['profiles']['car'])
        closed=Feature((interpolate(a,b,.25),interpolate(a,b,.5)),'residential',0.,0.,True,True)
        obs,_,_,_=m.observations({t:Tile((closed,),100.)},{t:Tile(GREEN,100.)},green_only=True)
        self.assertTrue(obs[0,True].closed);self.assertEqual(obs[0,True].estimate,math.inf)
        self.assertFalse(obs[0,True].raster_fill)
        c,d=(a[0]+.00005,a[1]),(b[0]+.00005,b[1]);m=Matcher(profiles(raw([a,b,c,d],[((1,2),{}),((3,4),{})]))['car'])
        f=Feature((interpolate(a,c,.5),interpolate(b,d,.5)),'residential',.5,18.,False,True)
        obs,_,_,_=m.observations({t:Tile((f,),100.)},{t:Tile(GREEN,100.)},green_only=True)
        self.assertEqual(obs[0,True].state,'ambiguous');self.assertEqual(obs[1,True].state,'ambiguous')

    def test_clipping_keeps_only_geometrically_supported_fraction(self):
        a=BASE;b=east(a,200);d=(b[0]+.00025,b[1])
        self.assertIsNone(segment_overlap(a,b,a,d,True,limit=12.))
        lo,hi,err=segment_overlap(a,b,a,d,True,limit=12.,clip=True)
        self.assertAlmostEqual(lo,0.);self.assertGreater(hi,.3);self.assertLess(hi,.6);self.assertLessEqual(err,12.)
        self.assertIsNone(segment_overlap(a,b,d,a,True,limit=12.,clip=True))

class WorkingSet(unittest.IsolatedAsyncioTestCase):
    async def test_startup_reads_only_local_window_and_preserves_disk(self):
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,limit=1024)
            args,_=straight();a,b=args['points'];k=point_tile(a)
            keys={(k[0]+dy,k[1]+dx) for dy in range(-3,4) for dx in range(-3,4)}
            c.loaded=False;c._pbf_ready=True;c._pbf_version='v';c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:[True]*len(boxes));c.store.data={'endpoint':'endpoint','tile_keys':list(map(list,keys))}
            for key in keys:
                elems=raw([a,b],[((1,2),{'maxspeed':'36'})])['elements'] if key==k else []
                c.tile_disk.write(key,{**fixtures.record(key,elems,when=time.time()),'source':'pbf','pbf_version':'v'})
            with patch.object(c.tile_disk,'read_many',wraps=c.tile_disk.read_many) as read:
                await c.load_cache([a,b])
                self.assertEqual(len(read.call_args.args[0]),9)
            self.assertEqual(len(c.coverage().keys),9);self.assertEqual(len(c.tile_disk.read_many(keys)),49)
            # Do not shrink again on a stationary refresh after expansion.
            self.assertEqual(await c.local_working_set(keys,[a,b]),keys)
            # A configured PBF is not enough: border/outside seed cells must
            # not discard a useful online working set.
            c._local_window_anchor=None
            c.pbf_provider.coverage_mask=lambda boxes:[False]*len(boxes)
            self.assertEqual(await c.local_working_set(keys,[a,b]),keys)

    async def test_car_traffic_local_corridor_batches_without_overpass(self):
        start=(47.9675,56.36);end=(48.15,56.46)
        pts=[(start[0]+(end[0]-start[0])*i/100,start[1]+(end[1]-start[1])*i/100) for i in range(101)]
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'region.osm.pbf'
            write_fixture(path,[(i+1,*point,{}) for i,point in enumerate(pts)],[(1000+i,[i,i+1],{'highway':'residential','maxspeed':'36'}) for i in range(1,len(pts))])
            c,mod=fixtures.CoordinatorTests().make(td,limit=64);init_modes(c,2)
            c.set_mode(0,'car',True);c.set_mode(1,'stationary',True);c.set_traffic(0,True)
            c.settings.update(pbf_max_area=1024,endpoint='https://example.invalid/api',**HYBRID)
            c.pbf_provider=pbf.PBFProvider(path,Path(td)/'index.sqlite');self.assertTrue(c.pbf_provider.prepare());c._pbf_ready=True
            c._pbf_version=c.pbf_provider.probe();c.download_tile=type(c).download_tile.__get__(c);c.traffic_client=FakeClient({})
            r,_,reason=await c.search_tiles([start,end])
            self.assertIsNotNone(r,reason);self.assertGreater(c.tile_progress['local_search_batches'],0)
            self.assertGreater(c.tile_progress['local_search_tiles_added'],4)
            self.assertEqual(c.fetch_times,[]);self.assertGreater(len(c.traffic_client.calls),0)
            self.assertTrue(r['traffic_joint_model_within_tolerance'],reason)
            self.assertLessEqual(c.tile_progress['search_evaluations'],5)
