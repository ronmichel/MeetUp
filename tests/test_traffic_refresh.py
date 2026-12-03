"""Field-log regressions: snapshot expiry, persistent matching and frontier ranking."""
import math
import tempfile
import time
import unittest
from unittest.mock import patch, AsyncMock

from test_traffic import FakeClient, CAP, Feature, Tile, Run, route, Matcher, solve_profiles, profiles, raw, east, BASE, xyz, pixel_to_latlon
from test_mode_switches import init_modes
from test_graph_bounds import KEY, pos
import test_ninth_audit as gps_tests
import test_tiles as fixtures
from tile_test.graph_bounds import OpenNodeIndex
from tile_test.search import Candidate, point_tile, rank_graph_frontier


class ClockClient(FakeClient):
    def __init__(self, tiles=()):
        super().__init__(dict(tiles)); self.now=100.; self.clock=lambda:self.now
    def purge(self):
        for k,e in tuple(self.cache.items()):
            if e.expires<=self.now: self.cache.pop(k)
    async def fetch(self,kind,tile,settings,**kwargs):
        self.purge(); self.calls.append((kind,tile)); self.used[kind]+=1
        e=Tile(self.tiles.get((kind,tile),bytes(256*256*4) if kind=='raster' else ()),self.now+120,self.now)
        self.cache[kind,tile]=e
        return e,'downloaded'


def two_tiles():
    z,x,y=xyz(BASE);tile=(z,x,y);other=(z,x+1,y)
    a=pixel_to_latlon(*tile,2000,2000)
    b=pixel_to_latlon(*tile,4096,2000)
    c=pixel_to_latlon(*other,2000,2000)
    pp=profiles(raw([a,b,c],[((1,2,3),{'maxspeed':'36'})]))
    args=dict(profiles=pp,points=[a,c],modes=['car','stationary'],speeds=[CAP,0],max_snap=10)
    fs=(Feature((a,b),'residential',.25,9.,False,True),Feature((b,c),'residential',.5,18.,False,True))
    return args,tile,other,fs


class SnapshotTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)

    async def test_expiry_during_matching_preserves_result_then_next_refresh_replaces_only_expired_tile(self):
        args,a,b,fs=two_tiles();initial,bounds=solve_profiles(**args);m=Matcher(args['profiles']['car'])
        client=ClockClient({('vector',a):()})
        first=Tile((fs[0],),105.,100.);second=Tile((fs[1],),300.,100.)
        client.cache.update({('vector',a):first,('vector',b):second})
        async def expire(fn,*args):
            result=fn(*args)
            if getattr(fn,'func',fn)==m.observations:
                client.now=106.;client.purge()
            return result
        run=Run.start()
        with patch.object(m,'vector_intervals',wraps=m.vector_intervals) as matching:
            r,_,meta,expiry=await route(client,{},run,m,expire,args,initial,bounds,{0})
            self.assertGreater(r['travel_seconds'],initial['travel_seconds']*2)
            self.assertEqual(expiry,105.);self.assertEqual(client.calls,[])
            self.assertFalse(meta['traffic_snapshot_expired']);self.assertEqual(meta['traffic_expired_tiles'],0)
            self.assertTrue(meta['traffic_refresh_due']);self.assertEqual(meta['traffic_tiles_past_ttl'],1)
            self.assertNotEqual(meta['traffic_reason'],'snapshot_expired');self.assertEqual(meta['traffic_vector_tiles_used'],2)
            self.assertFalse(meta['traffic_verified']);self.assertEqual(matching.call_count,2)
            self.assertNotIn(('vector',a),client.cache)
            self.assertIs(run.snapshot['vector',a],first)
            # Same HA refresh, including further OSM expansion: pinned version wins.
            rr,_,_,_=await route(client,{},run,m,self.execute,args,initial,bounds,{0})
            self.assertAlmostEqual(rr['travel_seconds'],r['travel_seconds']);self.assertEqual(client.calls,[])
            self.assertEqual(matching.call_count,2)
            # Next HA refresh: only expired A is downloaded; still-valid B is reused.
            rr,_,mm,_=await route(client,{},Run.start(),m,self.execute,args,initial,bounds,{0})
            self.assertEqual(client.calls,[('vector',a)]);self.assertEqual(matching.call_count,3)
            self.assertLess(rr['travel_seconds'],r['travel_seconds']);self.assertGreater(rr['travel_seconds'],initial['travel_seconds'])
            self.assertFalse(mm['traffic_snapshot_expired']);self.assertIs(client.cache['vector',b],second)

    async def test_pin_before_awaited_map_work_and_cache_only_retry(self):
        args,a,b,fs=two_tiles();initial,bounds=solve_profiles(**args);m=Matcher(args['profiles']['car']);c=ClockClient()
        c.cache['vector',a]=Tile((fs[0],),101.,100.)
        run=Run.for_refresh(c,{})
        self.assertEqual(run.deadline,math.inf)
        c.now=102.;c.purge()
        r,_,meta,_=await route(c,{},run,m,self.execute,args,initial,bounds,{0},cache_only=True)
        self.assertGreater(r['travel_seconds'],initial['travel_seconds']);self.assertEqual(c.calls,[])
        self.assertFalse(meta['traffic_snapshot_expired']);self.assertTrue(meta['traffic_refresh_due']);self.assertTrue(math.isfinite(run.deadline))
        r,_,meta,_=await route(c,{},Run.start(),m,self.execute,args,initial,bounds,{0},cache_only=True)
        self.assertAlmostEqual(r['travel_seconds'],initial['travel_seconds']);self.assertFalse(meta['traffic_snapshot_expired'])

    async def test_expiry_during_download_of_another_tile(self):
        args,a,b,fs=two_tiles();initial,bounds=solve_profiles(**args);m=Matcher(args['profiles']['car'])
        c=ClockClient({('vector',b):(fs[1],)})
        c.cache['vector',a]=Tile((fs[0],),101.,100.)
        fetch=c.fetch
        async def expire(*args,**kwargs):
            c.now=102.;return await fetch(*args,**kwargs)
        c.fetch=expire
        r,_,meta,_=await route(c,{},Run.start(),m,self.execute,args,initial,bounds,{0})
        self.assertEqual(c.calls,[('vector',b)])
        self.assertFalse(meta['traffic_snapshot_expired']);self.assertTrue(meta['traffic_refresh_due']);self.assertEqual(meta['traffic_vector_tiles_used'],2)
        self.assertGreater(r['travel_seconds'],initial['travel_seconds']*2)

    async def test_cpu_time_and_expiry_do_not_consume_network_budget(self):
        args,a,b,fs=two_tiles();initial,bounds=solve_profiles(**args)
        m=Matcher(args['profiles']['car'])
        c=ClockClient({('vector',b):(fs[1],)})
        c.cache['vector',a]=Tile((fs[0],),101.,100.)
        async def slow(fn,*args):
            result=fn(*args)
            if getattr(fn,'func',fn)==m.observations:
                c.now+=65.;c.purge()
            return result
        run=Run.start()
        result,_,meta,_=await route(c,{},run,m,slow,args,initial,bounds,{0})
        self.assertEqual(c.calls,[('vector',b)])
        self.assertTrue(meta['traffic_refresh_due'])
        self.assertFalse(meta['traffic_snapshot_expired'])
        self.assertEqual(meta['traffic_vector_tiles_used'],2)
        self.assertGreater(result['travel_seconds'],initial['travel_seconds']*2)
        self.assertEqual(run.remaining,15.)

    async def test_terminal_fetch_failure_does_not_attempt_other_tiles(self):
        args,a,b,fs=two_tiles();initial,bounds=solve_profiles(**args)
        for reason in ('time_limit','auth_disabled','http_401','http_403','ledger_error'):
            with self.subTest(reason=reason):
                m=Matcher(args['profiles']['car']);client=ClockClient()
                run=Run.start();run.remaining=.2
                async def reject(kind,tile,settings,**kwargs):
                    client.calls.append((kind,tile))
                    kwargs['metrics']['network_seconds']=0.
                    return None,reason
                client.fetch=reject
                _,_,meta,_=await route(client,{'traffic_strategy':'vector'},run,m,self.execute,args,initial,bounds,{0})
                self.assertEqual(len(client.calls),1)
                self.assertEqual(run.attempted_tiles,set(client.calls))
                self.assertEqual(meta['traffic_reason'],reason)
                if reason=='time_limit':
                    self.assertEqual(run.remaining,0.)
                    # The exhausted refresh must not try untouched tiles again.
                    await route(client,{'traffic_strategy':'vector'},run,m,self.execute,args,initial,bounds,{0})
                    self.assertEqual(len(client.calls),1)

    async def test_budget_exhaustion_still_evaluates_downloaded_snapshot(self):
        args,a,b,fs=two_tiles();initial,bounds=solve_profiles(**args)
        m=Matcher(args['profiles']['car']);client=ClockClient({('vector',a):(fs[0],),('vector',b):(fs[1],)})
        run=Run.start()
        fetch=client.fetch
        async def limited(kind,tile,settings,**kwargs):
            if not client.calls:
                entry,status=await fetch(kind,tile,settings,**kwargs)
                kwargs['metrics']['network_seconds']=14.8
                return entry,status
            client.calls.append((kind,tile))
            kwargs['metrics']['network_seconds']=0.
            return None,'time_limit'
        client.fetch=limited
        result,_,meta,_=await route(client,{'traffic_strategy':'vector'},run,m,self.execute,args,initial,bounds,{0})
        self.assertEqual(len(client.calls),2)
        self.assertEqual(run.remaining,0.)
        self.assertEqual(len(run.snapshot),1)
        self.assertEqual(meta['traffic_vector_tiles_used'],1)
        self.assertGreater(result['travel_seconds'],initial['travel_seconds'])

    async def test_route_metrics_count_traversed_lengths_not_snap_arcs(self):
        a,b=BASE,east(BASE,200);pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]));m=Matcher(pp['car'])
        from tile_test.routing import interpolate, distance
        p,q=interpolate(a,b,.25),interpolate(a,b,.75)
        args=dict(profiles=pp,points=[p,q],modes=['car','stationary'],speeds=[CAP,0],max_snap=10)
        r,bb=solve_profiles(**args);client=ClockClient({('vector',xyz(a)):(Feature((a,b),'residential',.5,18.,False,True),)})
        rr,_,meta,_=await route(client,{},Run.start(),m,self.execute,args,r,bb,{0})
        self.assertAlmostEqual(sum(meta['traffic_path_m_by_state'].values()),distance(p,q),places=1)
        self.assertAlmostEqual(sum(meta['traffic_path_seconds_by_state'].values()),rr['travel_seconds'],places=1)
        self.assertGreater(sum(meta['traffic_path_m_by_state'].values()),0)


class PersistentMatchingTests(unittest.TestCase):
    def test_matching_cache_identity_overlay_and_graph_generation(self):
        args,a,b,fs=two_tiles();m=Matcher(args['profiles']['car'])
        x=Tile((fs[0],),200.,100.);y=Tile((fs[1],),300.,100.)
        with patch.object(m,'vector_intervals',wraps=m.vector_intervals) as match:
            first=m.observations({a:x,b:y},{})
            self.assertEqual(match.call_count,2)
            second=m.observations({b:y,a:x},{})
            self.assertIs(first,second);self.assertEqual(match.call_count,2)
            third=m.observations({a:x.limited(50),b:y},{})
            self.assertEqual(first,third);self.assertEqual(match.call_count,2)
            # Same expiry timestamp is not a generation identifier.
            changed=Tile((),200.,100.)
            fourth=m.observations({a:changed,b:y},{})
            self.assertNotEqual(first,fourth);self.assertEqual(match.call_count,3)
        m2=Matcher(args['profiles']['car'])
        with patch.object(m2,'vector_intervals',wraps=m2.vector_intervals) as match:
            self.assertEqual(m2.observations({a:x,b:y},{}),first);self.assertEqual(match.call_count,2)

    def test_transfer_requires_entire_feature_candidate_domain(self):
        from dataclasses import replace
        args,a,b,fs=two_tiles()
        old=Matcher(args['profiles']['car'])
        entries={a:Tile((fs[0],),200.),b:Tile((fs[1],),300.)}
        before=old.observations(entries,{})
        # Exact same graph: all vector matches may be transferred.
        same=Matcher(args['profiles']['car'])
        self.assertEqual(same.transfer_vector_cache(old,{('vector',k):v for k,v in entries.items()}),2)
        with patch.object(same,'vector_intervals',wraps=same.vector_intervals) as match:
            self.assertEqual(same.observations(entries,{}),before)
            self.assertEqual(match.call_count,0)
        # A second road close to the first segment changes candidate cells.
        # Build a new profile with exactly the same original road plus a parallel one.
        p,q=fs[0].points;z=fs[1].points[-1]
        pts=[p,q,z,(p[0]+.00004,p[1]),(q[0]+.00004,q[1])]
        changed=Matcher(profiles(raw(pts,[((1,2,3),{'maxspeed':'36'}),((4,5),{'maxspeed':'36'})]))['car'])
        self.assertLess(changed.transfer_vector_cache(old,{('vector',k):v for k,v in entries.items()}),2)
        actual=changed.observations(entries,{})
        cold=Matcher(changed.profile).observations(entries,{})
        self.assertEqual(actual,cold)

    def test_old_graph_matching_released_when_matcher_is_gone(self):
        import gc,weakref
        args,a,b,fs=two_tiles();m=Matcher(args['profiles']['car']);x=Tile((fs[0],),200.)
        m.observations({a:x},{})
        self.assertEqual(len(x.derived),1);ref=weakref.ref(m);del m;gc.collect()
        self.assertIsNone(ref());self.assertEqual(len(x.derived),0)

    def test_closure_diagnostic_does_not_log_raw_reference(self):
        args,a,_,fs=two_tiles();m=Matcher(args['profiles']['car'])
        closed=Feature(fs[0].points,'residential',0,0,True,True,'private-reference')
        with self.assertLogs('tile_test.traffic.matching.detail',level='DEBUG') as logs:
            obs,_,_,_=m.observations({a:Tile((closed,),200.)},{})
        text=' '.join(logs.output)
        self.assertIn('TRAFFIC closure feature',text);self.assertIn('max_cross_track_m=',text)
        self.assertIn('TRAFFIC closure edge=',text);self.assertNotIn('private-reference',text)
        self.assertTrue(any(o.estimate==math.inf for o in obs.values()))


class FrontierTests(unittest.TestCase):
    def test_scores_do_not_change_global_bounds(self):
        points=[pos(.3,.3),pos(.6,.6)];index=OpenNodeIndex(((7,pos(1.1,.5)),(8,pos(-.1,.5))))
        keys={point_tile(p) for _,p in index.nodes}
        scores={k:[math.inf]*2 for k in keys};settled=[{7:20.,8:500.},{7:80.,8:1000.}]
        plain=index.mobile(points,(5.,10.),settled,1000.)
        ranked=index.mobile(points,(5.,10.),settled,1000.,scores=scores)
        self.assertEqual(plain,ranked);self.assertTrue(all(all(math.isfinite(v) for v in row) for row in scores.values()))
        self.assertEqual(plain,tuple(min(row[i] for row in scores.values()) for i in range(2)))
        scores={k:[math.inf]*2 for k in keys}
        plain=index.fixed(points,(5.,0.),(0.,0.),{7:80.,8:1000.},2000.)
        ranked=index.fixed(points,(5.,0.),(0.,0.),{7:80.,8:1000.},2000.,scores=scores)
        self.assertEqual(plain,ranked)

    def test_graph_rank_keeps_snap_priority_and_never_removes_candidates(self):
        snap=Candidate((1,1),1.,(1.,500.));cheap=Candidate((2,2),2.,(500.,500.))
        reachable=Candidate((3,3),4.,(500.,500.));unseen=Candidate((4,4),3.,(500.,500.))
        result=dict(snap_m=[10,10],travel_seconds=100.,optimal_travel_seconds=100.,individual_seconds=[100.,90.])
        scores={cheap.key:[900.,900.],reachable.key:[10.,30.]}
        ranked=rank_graph_frontier([cheap,unseen,reachable,snap],scores,result,(5.,10.),10.)
        self.assertEqual(ranked,[snap,reachable,cheap,unseen])
        self.assertEqual(set(ranked),{snap,cheap,reachable,unseen})
        self.assertEqual(ranked[1].lower_cost,4.)

    def test_fixed_priority_keeps_time_determining_source_first(self):
        a=Candidate((1,1),4.,(500.,500.,500.),(5.,300.,math.inf))
        b=Candidate((2,2),2.,(500.,500.,500.),(300.,2.,math.inf))
        result=dict(snap_m=[0,0,0],travel_seconds=100.,optimal_travel_seconds=100.,individual_seconds=[100.,95.,0.])
        r=rank_graph_frontier([b,a],{a.key:[80.,math.inf,math.inf],b.key:[math.inf,1.,math.inf]},result,(5.,5.,0.),10.)
        self.assertEqual(r,[a,b])


class CoordinatorExpiryTests(unittest.IsolatedAsyncioTestCase):
    async def check_expiry_at_publication(self, refresh_stationary):
        a,b=BASE,east(BASE,200)
        points=[a,b]
        with tempfile.TemporaryDirectory() as td:
            c=init_modes(gps_tests.GPSTests().make(td,points,[5,5]),2)
            c.trackers=c.trackers[:2]
            c.settings.update(traffic_refresh_stationary=refresh_stationary)
            c.set_mode(0,'car',True);c.set_mode(1,'stationary',True);c.set_traffic(0,True)
            c.traffic_client=FakeClient({('vector',xyz(a)):(Feature((a,b),'residential',.25,9.,False,True),)})
            # Use a real residential graph and fixed-target calculation.
            graph_raw=raw([a,b],[((1,2),{'maxspeed':'36'})])
            from tile_test.search import point_tile
            k=point_tile(a);c.tile_disk.write(k,fixtures.record(k,graph_raw['elements'],when=time.time()))
            original=c._calculate_checked
            async def late():
                r=await original()
                c._traffic_expiry=time.monotonic()-1
                # Simulate HTTP cache expiry after solve but before publication.
                c.traffic_client.cache.clear()
                return r
            with patch.object(c,'_calculate_checked',side_effect=late):
                first=await c._async_update_data()
            self.assertTrue(first['route_available']);self.assertNotEqual(first['traffic_reason'],'snapshot_expired')
            self.assertFalse(first['traffic_snapshot_expired']);self.assertTrue(first['traffic_refresh_due'])
            self.assertGreater(first['travel_seconds'],70.)
            c.next_fetch=time.time()+300
            c.traffic_client.tiles['vector',xyz(a)]=()
            second=await c._async_update_data()
            if refresh_stationary:
                self.assertEqual(len(c.traffic_client.calls),2)
                self.assertTrue(second['route_available']);self.assertLess(second['travel_seconds'],first['travel_seconds'])
                self.assertFalse(second['traffic_snapshot_expired'])
            else:
                self.assertEqual(len(c.traffic_client.calls),1)
                self.assertTrue(second['route_available'])
                self.assertTrue(second['traffic_data_incomplete'])
                self.assertEqual(second['traffic_reason'],'cache_only')
                self.assertEqual(second['traffic_status'],'paused_or_cache_only')
                # A new matcher/graph must not override the stationary policy.
                c._traffic_matcher=None
                for _ in range(3):
                    c._http_ready_changed=True
                    paused=await c._async_update_data()
                    self.assertTrue(paused['route_available'])
                    self.assertTrue(paused['traffic_data_incomplete'])
                    self.assertEqual(paused['traffic_reason'],'cache_only')
                self.assertIsNotNone(c._traffic_matcher)
                self.assertEqual(len(c.traffic_client.calls),1)
                # Actual GPS movement above the threshold authorizes a fresh request.
                points[0]=east(a,25)
                moved=await c._async_update_data()
                self.assertEqual(len(c.traffic_client.calls),2)
                self.assertTrue(moved['route_available'])

    async def test_expiry_refreshes_when_enabled(self):
        await self.check_expiry_at_publication(True)

    async def test_expiry_pauses_when_disabled(self):
        await self.check_expiry_at_publication(False)

    async def test_unfinished_stationary_search_reloads_expired_traffic(self):
        # An unfinished initial search is not a settled stationary route.
        # Expiry alone must not lock it into the persistent cache-only state.
        for reason in ('osm_first','refresh_limit','snapshot_expired'):
            with self.subTest(reason=reason), tempfile.TemporaryDirectory() as td:
                a,b=BASE,east(BASE,200)
                c=init_modes(gps_tests.GPSTests().make(td,[a,b],[5,5]),2)
                c.trackers=c.trackers[:2]
                c.settings.update(traffic_refresh_stationary=False)
                c.set_mode(0,'car',True);c.set_mode(1,'stationary',True);c.set_traffic(0,True)
                tile=xyz(a)
                c.traffic_client=FakeClient({('vector',tile):(Feature((a,b),'residential',.25,9.,False,True),)})
                k=point_tile(a)
                c.tile_disk.write(k,fixtures.record(k,raw([a,b],[((1,2),{'maxspeed':'36'})])['elements'],when=time.time()))
                first=await c._async_update_data()
                self.assertTrue(first['route_available'])
                self.assertEqual(len(c.traffic_client.calls),1)
                c.last_result={**c.last_result,'traffic_reason':reason,'traffic_pending':True}
                c._traffic_expiry=time.monotonic()-1
                c.traffic_client.cache.clear()
                c.next_fetch=time.time()+300
                second=await c._async_update_data()
                self.assertEqual(len(c.traffic_client.calls),2)
                self.assertFalse(c._traffic_pause)
                self.assertTrue(second['route_available'])

    async def test_area_limit_not_proof_of_no_route(self):
        pts=[pos(.4,.3),pos(.4,.7)]
        data=fixtures.CoordinatorTests.road(pts+[pos(-.2,.3),pos(1.2,.7)],[(1,3),(2,4)])
        from test_variable_people import CoordinatorTests
        with tempfile.TemporaryDirectory() as td:
            c=CoordinatorTests().make(td,pts,[5,5],data);c.settings['max_area']=4
            result=await c._calculate()
            self.assertTrue(result['search_exhausted']);self.assertFalse(result['boundary_graph_no_route'])
            self.assertEqual(result['status'],'search_area_exhausted')


class HybridTTLTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)
    async def test_shared_primary_snap_tile_is_vector_even_under_ttl_pressure(self):
        z,x,y=xyz(BASE);a=(z,x,y);b=(z,x+1,y)
        short=pixel_to_latlon(*a,4000,2000);anchor=pixel_to_latlon(*b,100,2000);long=pixel_to_latlon(*b,3500,2000)
        pp=profiles(raw([short,anchor,long],[((1,2,3),{'maxspeed':'36'})]));m=Matcher(pp['car'])
        args=dict(profiles=pp,points=[short,long,anchor],modes=['car','car','stationary'],speeds=[CAP,CAP,0],max_snap=10)
        initial,bounds=solve_profiles(**args)
        self.assertGreater(initial['individual_seconds'][1],10*initial['individual_seconds'][0])
        # The critical car's target snap covers the shared approach edge,
        # hence both tiles are primary despite the short other route.
        for ttl in (300.,60.):
            with self.subTest(raster_ttl=ttl):
                c=ClockClient();c.used['vector']=40;c.lifetimes={'vector':60.,'raster':ttl}
                run=Run.start()
                r,_,meta,_=await route(c,{'traffic_vector_limit':100,'traffic_raster_limit':100},run,m,self.execute,args,initial,bounds,{0,1})
                self.assertIsNotNone(r);self.assertEqual(run.hybrid_primary_tiles,{a,b})
                self.assertEqual(set(c.calls),{('vector',a),('vector',b)})
                self.assertFalse(meta['traffic_verified'])

    async def test_partial_vector_reports_actual_observed_fraction(self):
        a,b=BASE,east(BASE,400);pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]));m=Matcher(pp['car'])
        from tile_test.routing import interpolate,distance
        middle=interpolate(a,b,.5)
        args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=10)
        initial,bounds=solve_profiles(**args)
        c=ClockClient({('vector',xyz(a)):(Feature((a,middle),'residential',.5,18.,False,True),)})
        r,_,meta,_=await route(c,{},Run.start(),m,self.execute,args,initial,bounds,{0})
        self.assertAlmostEqual(meta['traffic_path_vector_observed_m'],distance(a,middle),places=1)
        self.assertAlmostEqual(meta['traffic_path_vector_observed_seconds'],40.,places=1)
        self.assertAlmostEqual(sum(meta['traffic_path_m_by_state'].values()),400.,places=1)
        self.assertAlmostEqual(sum(meta['traffic_path_seconds_by_state'].values()),r['travel_seconds'],places=1)


class AmbiguousIntervals(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)

    async def test_finite_ambiguity_bounds_without_assigning_speed(self):
        from tile_test.traffic.optimization import known_arc
        a,b=BASE,east(BASE,300);c,d=(a[0]+.00006,a[1]),(b[0]+.00006,b[1])
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36'}),((3,4),{'maxspeed':'36'})]))
        m=Matcher(pp['car']);tile=xyz(a)
        middle=lambda p,q:((p[0]+q[0])/2,(p[1]+q[1])/2)
        f=Feature((middle(a,c),middle(b,d)),'residential',.5,18.,False,True)
        obs,_,_,_=m.observations({tile:Tile((f,),200.)},{})
        for key in ((0,True),(1,True)):
            value=obs[key];base=m.base_times[key]
            self.assertEqual(value.state,'ambiguous')
            self.assertEqual(value.lo,base);self.assertEqual(value.estimate,base)
            self.assertAlmostEqual(value.hi,base*2)
            self.assertFalse(value.covered);self.assertTrue(known_arc(value))
        args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=3)
        initial,bounds=solve_profiles(**args)
        client=ClockClient({('vector',tile):(f,)})
        result,_,meta,_=await route(client,{'traffic_strategy':'vector'},Run.start(),m,self.execute,args,initial,bounds,{0})
        self.assertAlmostEqual(result['travel_seconds'],initial['travel_seconds']*2,places=5)
        self.assertTrue(meta['traffic_ambiguity_upper_used'])
        self.assertFalse(meta['traffic_verified'])
        self.assertFalse(meta['traffic_model_complete'])
        self.assertAlmostEqual(meta['traffic_local_lower_seconds'],initial['travel_seconds'],places=5)
        self.assertAlmostEqual(sum(meta['traffic_path_seconds_by_state'].values()),result['travel_seconds'],places=1)

    def test_missing_speed_or_ambiguous_closure_remains_unbounded(self):
        from tile_test.traffic.optimization import known_arc
        a,b=BASE,east(BASE,300);c,d=(a[0]+.00006,a[1]),(b[0]+.00006,b[1])
        m=Matcher(profiles(raw([a,b,c,d],[((1,2),{}),((3,4),{})]))['car']);tile=xyz(a)
        middle=lambda p,q:((p[0]+q[0])/2,(p[1]+q[1])/2)
        line=(middle(a,c),middle(b,d))
        finite=Feature(line,'residential',.5,18.,False,True)
        for uncertain in (Feature(line,'residential',None,None,False,True),Feature(line,'residential',0.,0.,True,True)):
            obs,_,_,_=m.observations({tile:Tile((finite,uncertain),200.)},{})
            for key in ((0,True),(1,True)):
                value=obs[key]
                self.assertEqual(value.state,'ambiguous');self.assertEqual(value.hi,math.inf)
                self.assertFalse(known_arc(value));self.assertFalse(value.closed)
