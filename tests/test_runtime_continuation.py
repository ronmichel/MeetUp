"""AP14b2a static runtime continuation policy."""
import unittest
from types import SimpleNamespace as NS

import test_tiles
from tile_test.multimodal_runtime import static_resume_allowed,static_resume_batch,initial_recovery_batch,recovery_can_continue,retain_static_witness
from tile_test.multimodal_joint_refinement import JointRefinement


class RuntimeContinuationPolicyTests(unittest.TestCase):
    def test_clean_static_models_progress_at_any_graph_size(self):
        pp={k:NS(graph=NS(edges=range(100))) for k in ('walking','car')}
        inp=NS(traffic=(),modes=('taxi',)*4,mobile_values=lambda x:x)
        self.assertTrue(static_resume_allowed(pp,inp,True,False))
        self.assertFalse(static_resume_allowed(pp,inp,False,False))
        self.assertFalse(static_resume_allowed(pp,inp,True,True))
        inp.traffic=(0,)
        self.assertFalse(static_resume_allowed(pp,inp,True,False))
        inp.traffic=()
        self.assertEqual(static_resume_batch(pp),5)
        self.assertEqual(initial_recovery_batch(pp,resumable=True),5)
        pp['car'].graph.edges=range(100000)
        self.assertTrue(static_resume_allowed(pp,inp,True,False))
        self.assertEqual(static_resume_batch(pp),1)
        pp['car'].graph.edges=range(1000000)
        self.assertEqual(static_resume_batch(pp),1)
        self.assertEqual(initial_recovery_batch(pp,resumable=True),3)
        self.assertEqual(initial_recovery_batch(pp,resumable=False),5)

    def test_local_pending_uses_loaded_gap_not_geographic_certificate(self):
        plan=NS(deferred=(1,),resume_token=object(),best=None,
                static_refinement=None,continuous_bounds=None)
        self.assertTrue(recovery_can_continue(plan,1.))
        plan.best=NS(lifted=NS(result=NS(travel_seconds=10.)))
        plan.continuous_bounds=NS(loaded_seconds=9.5)
        self.assertFalse(recovery_can_continue(plan,1.))
        self.assertTrue(recovery_can_continue(plan,.1))
        plan.continuous_bounds.loaded_seconds=12.
        self.assertTrue(recovery_can_continue(plan,1.))
        self.assertTrue(recovery_can_continue(plan,100.,traffic=True))
        plan.deferred=()
        self.assertFalse(recovery_can_continue(plan,.1))
        self.assertFalse(recovery_can_continue(plan,.1,traffic=True))

    def test_prior_sampled_incumbent_is_not_lost(self):
        candidate=lambda t:NS(result=NS(travel_seconds=t))
        old=JointRefinement(candidate(7.),candidate(10.),solves=2)
        new=JointRefinement(candidate(8.),candidate(9.),solves=1)
        result=retain_static_witness(old,new)
        self.assertIs(result.chosen,old.chosen)
        self.assertIs(result.initial,new.initial)
        self.assertEqual(result.solves,1)
        self.assertTrue(result.improved)
        faster=JointRefinement(candidate(6.),candidate(9.))
        self.assertIs(retain_static_witness(old,faster),faster)


    def test_sampled_traffic_incumbent_requires_current_snapshot_and_branch(self):
        from dataclasses import replace
        from test_traffic import Tile,Run
        from tile_test.multimodal_joint_refinement import Candidate
        from tile_test.multimodal_runtime import (traffic_sample_key,
            remember_traffic_sample,retain_traffic_sample)
        plan=NS(resume_token=object());client=object();settings={'traffic_strategy':'vector'}
        tile=Tile((),300.)
        run=Run.start();run.snapshot={('vector',(13,1,1)):tile}
        key=traffic_sample_key(plan,run,client,settings)
        branch=NS(reference_modes=('taxi','car'))
        initial=Candidate(branch,'base',NS(routes=(1,),travel_seconds=10.),payload=object())
        sampled=replace(initial,problem='sampled',result=NS(routes=(1,),travel_seconds=7.))
        old=remember_traffic_sample(key,JointRefinement(sampled,initial))
        # A fresh comparison with the same pinned data: reuse the old
        # improved geometry but never the old traffic row/payload.
        new_run=Run.start();new_run.snapshot=dict(run.snapshot)
        fresh=replace(initial,payload=object())
        current=JointRefinement(fresh,fresh,solves=1)
        same=traffic_sample_key(plan,new_run,client,settings)
        retained=retain_traffic_sample(old,same,current,(fresh,))
        self.assertIs(retained.chosen.result,sampled.result)
        self.assertEqual(retained.chosen.problem,'sampled')
        self.assertIs(retained.chosen.payload,fresh.payload)
        self.assertIs(retained.initial,fresh)
        self.assertEqual(retained.solves,1)
        self.assertTrue(retained.improved)
        self.assertIs(retain_traffic_sample(old,same,current,()),current)
        faster=JointRefinement(replace(fresh,result=NS(routes=(1,),travel_seconds=6.)),fresh)
        self.assertIs(retain_traffic_sample(old,same,faster,(fresh,)),faster)
        # Replacing a tile with identical contents still changes evidence
        # identity. Adding, expiring/removing, or changing the TTL of a
        # tile invalidates reuse too.
        for snapshot in (
                {('vector',(13,1,1)):Tile((),300.)},
                {('vector',(13,1,1)):replace(tile,expires=299.)},
                {},
                {**run.snapshot,('vector',(13,1,2)):Tile((),300.)}):
            new_run.snapshot=snapshot
            changed=traffic_sample_key(plan,new_run,client,settings)
            self.assertIs(retain_traffic_sample(old,changed,current,(fresh,)),current)
        new_run.snapshot=dict(run.snapshot)
        for changed in (
                traffic_sample_key(NS(resume_token=object()),new_run,client,settings),
                traffic_sample_key(plan,new_run,object(),settings),
                traffic_sample_key(plan,new_run,client,{'traffic_strategy':'raster_first'}),
                traffic_sample_key(plan,new_run,client,{'traffic_strategy':'vector','traffic_zoom':12}),
                traffic_sample_key(NS(resume_token=None),new_run,client,settings)):
            self.assertIs(retain_traffic_sample(old,changed,current,(fresh,)),current)
        self.assertIsNone(remember_traffic_sample(key,current))


    def test_round_completion_is_snapshot_scoped_and_retryable(self):
        from test_traffic import Tile,Run
        from tile_test.multimodal_runtime import (traffic_round_key,advance_traffic_round,
            active_traffic_round,completed_traffic_round_needs_refresh)
        from tile_test.multimodal_global import traffic_window
        rows=tuple(('taxi',m) for m in ('taxi','car','walking'))
        plan=NS(resume_token=object(),deferred=(rows[-1],),
                branches=tuple(NS(reference_modes=m,feasible=True) for m in rows[:2]))
        client=object();settings={'traffic_strategy':'vector'}
        run=Run.start();run.snapshot={('vector',(13,1,1)):Tile((),300.)}
        key=traffic_round_key(plan,run,client,settings,False)
        def comparison(*modes,reason='local_within_tolerance',verified=True):
            result=tuple(NS(branch=NS(reference_modes=m),verified=verified,
                            traffic=NS(reason=reason)) for m in modes)
            return NS(evaluated=result,chosen=NS(verified=True))
        first=advance_traffic_round(None,key,plan,comparison(rows[0]),0.)
        self.assertFalse(first.complete)
        self.assertEqual(first.seen,{rows[0]})
        second=advance_traffic_round(first,key,plan,comparison(rows[1]),1.)
        self.assertFalse(second.complete)  # unevaluated static domain
        plan.branches+=(NS(reference_modes=rows[-1],feasible=True),)
        plan.deferred=()
        selected,_=traffic_window(plan,protected=(rows[0],),preferred={rows[-1]},max_branches=2)
        self.assertEqual(selected,(rows[0],rows[-1]))
        done=advance_traffic_round(second,key,plan,comparison(rows[-1],reason='refresh_limit'),2.)
        self.assertTrue(done.complete)
        self.assertEqual(done.seen,set(rows))
        self.assertEqual(done.retry,{rows[-1]})
        self.assertEqual(done.retry_at,62.)
        self.assertFalse(completed_traffic_round_needs_refresh(done,plan,run,client,settings,61.))
        self.assertTrue(completed_traffic_round_needs_refresh(done,plan,run,client,settings,62.))
        run.snapshot['vector',(13,1,1)]=Tile((),400.)
        self.assertTrue(completed_traffic_round_needs_refresh(done,plan,run,client,settings,3.))
        changed=traffic_round_key(plan,run,client,settings,False)
        fresh=advance_traffic_round(done,changed,plan,comparison(rows[0]),3.)
        self.assertEqual(fresh.seen,{rows[0]})
        self.assertFalse(fresh.complete)
        paused=traffic_round_key(plan,run,client,settings,True)
        paused_done=advance_traffic_round(None,paused,plan,
            comparison(*rows,reason='cache_only'),4.)
        self.assertTrue(paused_done.complete)
        self.assertIsNone(paused_done.retry_at)
        self.assertIsNone(active_traffic_round(paused_done,changed,5.))


    def test_new_independent_reference_cannot_be_omitted_by_reused_window(self):
        from tile_test.multimodal_runtime import select_traffic_window
        modes=('taxi','taxi')
        native,car,walk=('taxi','taxi'),('car','car'),('walking','walking')
        a,b,c,d=('taxi','car'),('car','taxi'),('walking','taxi'),('taxi','walking')
        plan=NS(branches=tuple(NS(reference_modes=m,feasible=True) for m in (native,car,walk,a,b,c,d)))
        old=(native,car,walk,a,b)
        safe=(NS(reference_modes=c),NS(travel_seconds=10.))
        new,cursor=select_traffic_window(plan,modes,safe,old,0,a,False)
        self.assertTrue({car,walk,c,a}<=set(new))
        self.assertEqual(len(new),5)
        self.assertEqual(select_traffic_window(plan,modes,safe,new,cursor,a,False),(new,cursor))


    def test_optional_map_probe_is_bounded_and_resets_on_changed_input_or_gain(self):
        from tile_test.search import optional_map_probe
        a=optional_map_probe(None,'input',{1},100.,10.)
        self.assertEqual(a[-1],0)
        b=optional_map_probe(a,'input',{1,2},99.,10.)
        self.assertEqual(b[-1],1)
        self.assertEqual(optional_map_probe(b,'input',{1,2},99.,10.),b)
        c=optional_map_probe(b,'input',{1,2,3},98.,10.)
        self.assertEqual(c[-1],2)
        self.assertEqual(optional_map_probe(c,'input',{1,2,3,4},80.,10.)[-1],0)
        self.assertEqual(optional_map_probe(c,'moved',{1,2,3},98.,10.)[-1],0)
        self.assertEqual(optional_map_probe(c,'input',{1},98.,10.)[-1],0)
        # Re-evaluating a worse expanded graph must not renew its budget.
        worse=optional_map_probe(b,'input',{1,2,3},150.,10.)
        self.assertEqual(worse[-1],2)
        self.assertEqual(optional_map_probe(worse,'input',{1,2,3},150.,10.),worse)

    def test_scoped_geographic_stop_requires_current_physical_witness(self):
        from tile_test.multimodal_runtime import geographic_work_satisfied
        kw=dict(sealed=True,pending=False,recovery_pending=False,verified=True,
                assumed_position=False,lower=10.,upper=12.,tolerance=2.)
        self.assertTrue(geographic_work_satisfied(**kw))
        for change in (dict(sealed=False),dict(pending=True),dict(recovery_pending=True),
                       dict(verified=False),dict(assumed_position=True),dict(upper=None),
                       dict(lower=13.),dict(lower=9.)):
            self.assertFalse(geographic_work_satisfied(**dict(kw,**change)))


    def test_previous_point_rechecks_exact_terminal_and_current_limit(self):
        from test_car_profile import raw,profiles
        from test_local_snap_recovery import xy
        from tile_test.multimodal_adapters import prepare_local_problem
        from tile_test.multimodal_runtime import previous_point_candidate
        a,b,mid=xy(-100),xy(100),xy(0)
        pp=profiles(raw((a,mid,b),[((1,2,3),{'maxspeed':'30'})]))
        p=prepare_local_problem(pp,(a,b),('taxi','taxi'),(1.4,1.4),(.1,.1))
        preferred=previous_point_candidate(pp,p,('taxi','taxi'),mid,1000.)
        self.assertIsNotNone(preferred)
        fixed,route=preferred
        self.assertEqual(fixed.target_point,mid)
        self.assertTrue(route.routes)
        self.assertIsNone(previous_point_candidate(pp,p,('taxi','taxi'),mid,0.))
        self.assertIsNone(previous_point_candidate(pp,p,('taxi','taxi'),xy(0,100),1000.))


    def test_nominal_estimate_and_verified_upper_are_independent(self):
        from tile_test.multimodal_runtime import faster_nominal_row
        def row(seconds,routes=(1,)):
            return NS(traffic=NS(nominal=NS(travel_seconds=seconds,routes=routes)))
        a,b,c=row(30.),row(20.),row(1.,())
        comparison=NS(evaluated=(a,b,c,NS(traffic=NS(nominal=None))))
        self.assertIs(faster_nominal_row(comparison,40.,lambda r:True),b)
        self.assertIs(faster_nominal_row(comparison,40.,lambda r:r is a),a)
        self.assertIsNone(faster_nominal_row(comparison,20.,lambda r:True))
        self.assertIsNone(faster_nominal_row(None,40.,lambda r:True))

    def test_missing_traffic_is_not_observed_interval_uncertainty(self):
        from tile_test.traffic.optimization import traversal_coverage,missing_cost_advantage
        from tile_test.traffic.matching import Observation
        segment=(0,True,0.,1.)
        self.assertEqual(traversal_coverage({},[segment]),(True,True,False))
        self.assertTrue(missing_cost_advantage({},[segment]))
        green=Observation(10.,10.,14.,'raster_green')
        self.assertFalse(missing_cost_advantage({(0,True):green},[segment]))
        self.assertEqual(traversal_coverage({(0,True):green},[segment]),(False,False,True))
        vector=Observation(10.,10.,10.,'vector',covered=((0.,.6),),fallback=((.6,1.),))
        self.assertFalse(traversal_coverage({(0,True):vector},[(0,True,0.,.5)])[0])
        self.assertEqual(traversal_coverage({(0,True):vector},[segment]),(False,False,False))
        unmonitored=Observation(10.,10.,10.,'unmonitored')
        self.assertEqual(traversal_coverage({(0,True):unmonitored},[segment]),(False,False,False))
        partial=Observation(10.,10.,float('inf'),'partial_vector',covered=((0.,.6),))
        self.assertTrue(missing_cost_advantage({(0,True):partial},[segment]))
        self.assertFalse(missing_cost_advantage({(0,True):partial},[(0,True,0.,.5)]))
        self.assertTrue(missing_cost_advantage({(0,True):green},[segment,(1,True,0.,1.)]))


class CoordinatorContinuationTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        # Deliberately exercise the unresolved-domain fallback even on
        # this simple connected fixture. Normal factoring is tested
        # separately through the actual unpatched coordinator.
        from unittest.mock import patch
        self.enterContext(patch('tile_test.multimodal_global.normal_domain_dominance',return_value=False))
        self.enterContext(patch('tile_test.multimodal_global.partial_normal_subsumed',return_value=()))

    def make(self,td,limit):
        import time
        from test_tiles import record,get_coordinator
        from test_mode_switches import init_modes
        from test_proximity import CoordinatorProximityTests
        from test_car_profile import raw
        from test_local_snap_recovery import KEY,xy
        # A connected physical road graph, three mobile Taxi sources.
        points=[xy(-100),xy(100),xy(0,100)]
        data=raw(points+[xy(0,-100)],[((1,4,2),{'maxspeed':'20'}),
                                      ((4,3),{'maxspeed':'20'})])
        c=init_modes(CoordinatorProximityTests().coordinator(td,points,[5.]*3,data))
        c.settings.update(max_area=limit,max_snap=5,car_gps_recovery_m=500,
                          optimization_tolerance=0.)
        c.settings.update({f'tracker_{i+1}':v for i,v in enumerate(c.trackers)})
        for i in range(3):c.set_travel_mode(i,'taxi')
        c.tile_disk.write(KEY,record(KEY,data['elements'],when=time.time()))
        c.next_fetch=time.time()+3600
        async def offline(box):
            c.calls.append(box)
            raise get_coordinator().FetchDeferred('HTTP cooldown')
        c.download_tile=offline
        return c,points

    def conservative_bounds(self,*args,**kwargs):
        from dataclasses import replace
        from tile_test.multimodal_domain_bounds import continuous_domain_bounds
        b=continuous_domain_bounds(*args,**kwargs)
        # Keep a valid but deliberately weak local floor to exercise
        # scheduling even if the physical fixture has an easy certificate.
        return replace(b,loaded_seconds=b.global_seconds)

    async def test_joint_map_slice_resumes_cached_expansion_during_http_cooldown(self):
        import tempfile
        from unittest.mock import patch
        from test_tiles import record
        from test_local_snap_recovery import KEY
        from tile_test.multimodal_joint_recovery import normal_domain_dominance
        import time
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,1000)
            for dy,dx in ((1,0),(-1,0),(0,1),(0,-1)):
                k=(KEY[0]+dy,KEY[1]+dx)
                c.tile_disk.write(k,record(k,[],when=time.time()))
            # Isolate the time-slice mechanism from the new independent
            # optional-map pause policy. The real solver still supplies
            # every route, frontier and recovery diagnostic.
            solve=c.run_solver
            async def force_optional_expansion(*args,**kwargs):
                r,checked=await solve(*args,**kwargs)
                if r is not None:r['multimodal_optional_map_ready']=False
                return r,checked
            # get_coordinator() uses a temporary sys.modules scope; patch
            # the globals of the actual bound method, not a second import.
            with patch.object(c,'run_solver',force_optional_expansion), \
                    patch.dict(c._search_tiles_impl.__func__.__globals__,{'JOINT_MAP_SLICE_SECONDS':0.}), \
                    patch('tile_test.multimodal_global.normal_domain_dominance',wraps=normal_domain_dominance):
                first=await c._calculate()
                self.assertTrue(first['joint_map_budget_deferred'],first.get('reason'))
                self.assertTrue(first['search_pending'])
                self.assertFalse(first['search_exhausted'])
                self.assertFalse(first['within_tolerance'])
                self.assertFalse(first['multimodal_recovery_local_pending'])
                self.assertIsNotNone(first['individual_seconds'])
                self.assertEqual(set(c.active_records),{KEY})
                self.assertTrue(c.http_blocked(time.time()))
                second=await c._calculate()
                self.assertGreater(len(c.active_records),1)
                self.assertIsNotNone(second['individual_seconds'])
                self.assertAlmostEqual(second['travel_seconds'],first['travel_seconds'],places=6)
                self.assertEqual(c.calls,[])

    async def test_covered_local_recovery_pauses_optional_map_without_certifying(self):
        import tempfile,time
        from unittest.mock import patch
        from test_tiles import record
        from test_local_snap_recovery import KEY
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,1000)
            for dy,dx in ((1,0),(-1,0),(0,1),(0,-1)):
                k=(KEY[0]+dy,KEY[1]+dx)
                c.tile_disk.write(k,record(k,[],when=time.time()))
            with patch('tile_test.multimodal_runtime.continuous_domain_bounds',
                       side_effect=self.conservative_bounds):
                first=await c._calculate()
                self.assertTrue(first['multimodal_recovery_local_pending'])
                self.assertTrue(first['multimodal_map_deferred'])
                self.assertEqual(first['multimodal_map_defer_reason'],'local_work')
                self.assertTrue(first['search_pending'])
                self.assertFalse(first['within_tolerance'])
                self.assertFalse(first['multimodal_global_within_tolerance'])
                self.assertEqual(set(c.active_records),{KEY})
                p=c._layered_static_memo[2]
                second=await c._calculate()
                q=c._layered_static_memo[2]
                self.assertIs(p.resume_token,q.resume_token)
                self.assertLess(len(q.deferred),len(p.deferred))
                self.assertEqual(set(c.active_records),{KEY})

    async def test_joint_map_slice_without_route_resumes_and_connects_real_roads(self):
        import tempfile
        import time
        from unittest.mock import patch
        from test_tiles import record
        from test_car_profile import raw
        from test_local_snap_recovery import KEY
        from osm_fixtures import subset_raw
        from tile_test.tiles import tile_bbox
        from tile_test.search import point_tile
        from tile_test.multimodal_joint_recovery import normal_domain_dominance
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,1000)
            s,w,n,e=tile_bbox(KEY)
            lat=(s+n)/2
            # Two separate roads overhang the eastern boundary.
            # Only the eastern tile contains the connecting way.
            # Keep the second road outside even the wider GPS comparison
            # radius of the other sources; only the neighboring connector
            # can resolve the disconnected graph, not a GPS remap.
            coords=[(lat-.004,e-.003),(lat-.004,e-.002),(lat-.004,e+.002),
                    (lat+.004,e-.002),(lat+.004,e+.002)]
            points[:]=[coords[0],coords[1],coords[3]]
            self.assertEqual({point_tile(p) for p in points},{KEY})
            neighbor=point_tile(coords[2])
            self.assertNotEqual(neighbor,KEY)
            data=raw(coords,[((1,2,3),{'maxspeed':'30'}),
                             ((4,5),{'maxspeed':'30'}),
                             ((3,5),{'maxspeed':'30'})])
            for k in (KEY,neighbor):
                c.tile_disk.write(k,record(k,subset_raw(data,tile_bbox(k))['elements'],when=time.time()))
            with patch.dict(c._search_tiles_impl.__func__.__globals__,{'JOINT_MAP_SLICE_SECONDS':0.}), \
                    patch('tile_test.multimodal_global.normal_domain_dominance',wraps=normal_domain_dominance):
                first=await c._calculate()
                self.assertEqual(first['status'],'provisional')
                self.assertTrue(first['joint_map_budget_deferred'],first.get('reason'))
                self.assertTrue(first['search_pending'])
                self.assertFalse(first['search_exhausted'])
                self.assertIsNone(first.get('travel_seconds'))
                self.assertEqual(set(c.active_records),{KEY})
                self.assertTrue(c.http_blocked(time.time()))
                second=await c._calculate()
                self.assertIn(neighbor,c.active_records)
                self.assertIsNotNone(second.get('travel_seconds'))
                self.assertFalse(second['within_tolerance'])
                self.assertEqual(c.calls,[])

    async def test_regional_initial_budget_preserves_pure_reference_rows(self):
        import tempfile
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,0)
            # Treat a tiny connected graph as expensive without timing
            # assumptions. Exercise the actual coordinator/ledger path.
            with patch('tile_test.multimodal_runtime.RESUME_BATCH_EDGE_WORK',1), \
                    patch('tile_test.multimodal_runtime.continuous_domain_bounds',
                          side_effect=self.conservative_bounds):
                first=await c._calculate()
                p=c._layered_static_memo[2]
                self.assertEqual(len(p.branches),3)
                self.assertEqual({b.reference_modes for b in p.branches},
                                 {('taxi',)*3,('car',)*3,('walking',)*3})
                self.assertTrue(first['multimodal_recovery_local_pending'])
                self.assertIsNotNone(first['travel_seconds'])
                self.assertFalse(first['within_tolerance'])
                second=await c._calculate()
                q=c._layered_static_memo[2]
                self.assertIs(p.resume_token,q.resume_token)
                self.assertEqual(len(q.branches),4)
                self.assertLessEqual(second['travel_seconds'],first['travel_seconds']+1e-7)
                self.assertEqual(c.calls,[])

    async def test_real_refresh_advances_after_geographic_exhaustion(self):
        import tempfile
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,0)
            with patch('tile_test.multimodal_runtime.continuous_domain_bounds',
                       side_effect=self.conservative_bounds):
                previous=await c._calculate()
                self.assertIn('travel_seconds',previous)
                self.assertTrue(previous['search_exhausted'])
                self.assertTrue(previous['search_pending'])
                self.assertTrue(previous['multimodal_recovery_local_pending'])
                p=c._layered_static_memo[2];graph=c.graph
                self.assertEqual(len(p.branches),5)
                for _ in range(6):
                    if not previous['multimodal_recovery_local_pending']:break
                    result=await c._calculate()
                    q=c._layered_static_memo[2]
                    self.assertIs(c.graph,graph)
                    self.assertIs(q.resume_token,p.resume_token)
                    self.assertLess(len(q.deferred),len(p.deferred))
                    self.assertLessEqual(len(q.branches)-len(p.branches),5)
                    self.assertLessEqual(result['multimodal_recovery_full_witnesses'],5)
                    self.assertLessEqual(result['travel_seconds'],previous['travel_seconds']+1e-7)
                    self.assertFalse(result['within_tolerance'])
                    self.assertEqual(len(q.branches)+len(q.pruned)+len(q.deferred),27)
                    if result['multimodal_recovery_local_pending']:
                        self.assertTrue(result['search_pending'])
                    p,previous=q,result
                self.assertFalse(previous['multimodal_recovery_local_pending'])
                self.assertFalse(p.deferred)
                self.assertEqual(c.calls,[])

    async def test_http_cooldown_does_not_freeze_and_accuracy_invalidates(self):
        import tempfile
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,1000)
            with patch('tile_test.multimodal_runtime.continuous_domain_bounds',
                       side_effect=self.conservative_bounds):
                first=await c._calculate()
                self.assertTrue(first['multimodal_recovery_local_pending'])
                p=c._layered_static_memo[2]
                graph=c.graph
                self.assertTrue(c.http_blocked(__import__('time').time()))
                second=await c._calculate()
                q=c._layered_static_memo[2]
                self.assertIs(q.resume_token,p.resume_token)
                self.assertLess(len(q.deferred),len(p.deferred))
                self.assertLessEqual(second['travel_seconds'],first['travel_seconds']+1e-7)
                c.gps_accuracy=[6.,5.,5.]
                changed=await c._calculate()
                r=c._layered_static_memo[2]
                self.assertIs(c.graph,graph)
                self.assertIsNot(r.resume_token,q.resume_token)
                self.assertEqual(len(r.branches),5)
                self.assertEqual(changed['input_gps_accuracy_m'],[6.,5.,5.])
                # GPS movement above jitter threshold likewise restarts.
                from test_local_snap_recovery import xy
                points[0]=xy(-90,-10)
                await c._calculate()
                moved=c._layered_static_memo[2]
                self.assertIsNot(moved.resume_token,r.resume_token)
                self.assertEqual(len(moved.branches),5)

    async def test_traffic_enabled_no_client_still_continues_static_ledger(self):
        import tempfile
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,0)
            for i in range(3):c.set_traffic(i,True)
            c.traffic_client=None
            first=await c._calculate()
            p=c._layered_static_memo[2]
            self.assertTrue(p.replay_static)
            self.assertTrue(first['multimodal_recovery_local_pending'])
            self.assertTrue(first['search_pending'])
            for _ in range(6):
                if not p.deferred:break
                result=await c._calculate()
                q=c._layered_static_memo[2]
                self.assertIs(q.resume_token,p.resume_token)
                self.assertLess(len(q.deferred),len(p.deferred))
                self.assertLessEqual(sum(b.lifted is not None for b in q.branches),5)
                self.assertFalse(q.pruned)
                self.assertFalse(result['within_tolerance'])
                p=q
            self.assertFalse(p.deferred)
            self.assertEqual(len(p.branches),27)

    async def test_real_traffic_rotation_and_fresh_snapshot_after_closure(self):
        import math
        import tempfile
        import time
        from unittest.mock import patch,AsyncMock
        from test_traffic import FakeClient,Run,Feature,Tile
        from tile_test.multimodal_global import refine_joint_domains,StaticBranchRecord
        with tempfile.TemporaryDirectory() as td:
            c,points=self.make(td,0)
            for i in range(3):c.set_traffic(i,True)
            c.settings.update(traffic_strategy='vector',traffic_refresh_stationary=True)
            client=FakeClient({})
            c.traffic_client=client
            # Optional GPS sensitivity is independently tested; keep this
            # regression focused on actual map/traffic refresh scheduling.
            c.uncertainty=AsyncMock(return_value={})
            comparisons=[]
            # Independently observe actual completed comparisons, including
            # the FIRST refresh of a new snapshot. Never seed the expected
            # set from the coordinator's own round ledger.
            observed_key=None
            observed_modes=set()
            async def compare(*args,**kwargs):
                nonlocal observed_key
                out=await refine_joint_domains(*args,**kwargs)
                run,temporary=args[2],args[5]
                key=(temporary.resume_token,bool(kwargs.get('cache_only')),
                     frozenset((k,v.token,v.expires) for k,v in run.snapshot.items()))
                if key!=observed_key:
                    observed_modes.clear()
                    observed_key=key
                observed_modes.update(row.branch.reference_modes for row in out.evaluated)
                comparisons.append((run,temporary,kwargs.get('selected_modes'),out))
                return out
            async def refresh():
                # _calculate is the real coordinator calculation; the HA
                # update wrapper normally pins this Run before entering it.
                c._traffic_run=Run.for_refresh(client,c.settings)
                comparisons.clear()
                result=await c._calculate()
                self.assertTrue(comparisons)
                self.assertTrue(result['search_exhausted'])
                self.assertFalse(result['within_tolerance'])
                self.assertTrue(result['traffic_verified'])
                self.assertLessEqual(result['lower_bound_seconds'],result['travel_seconds']+1e-7)
                p=c._layered_static_memo[2]
                self.assertLessEqual(sum(b.lifted is not None for b in p.branches),5)
                for run,temporary,window,out in comparisons:
                    self.assertIs(run,c._traffic_run)
                    self.assertIs(temporary.resume_token,p.resume_token)
                    self.assertLessEqual(len(window),5)
                    self.assertEqual(tuple(r.branch.reference_modes for r in out.evaluated),window)
                    self.assertLessEqual(len({r.snapshot for r in out.evaluated}),1)
                    self.assertTrue(all(b.reference_modes in out.unresolved
                        for b in temporary.branches if b.feasible and b.reference_modes not in window))
                # Same graph generation and same refresh must not rotate
                # the traffic window more than once.
                self.assertEqual(len({window for _,_,window,_ in comparisons}),1)
                feasible={b.reference_modes for b in p.branches if b.feasible}
                self.assertEqual(result['multimodal_traffic_round_seen'],len(observed_modes))
                self.assertEqual(c._layered_traffic_round.seen,observed_modes)
                self.assertTrue(observed_modes<=feasible)
                self.assertEqual(result['multimodal_traffic_round_complete'],
                                 bool(not p.deferred and feasible and feasible<=observed_modes))
                return result,p
            with patch('tile_test.multimodal_runtime.refine_joint_domains',side_effect=compare):
                first,p=await refresh()
                graph=c.graph;token=p.resume_token
                self.assertTrue(p.deferred)
                self.assertTrue(c._traffic_run.snapshot)
                self.assertTrue(first['multimodal_recovery_local_pending'])
                old_run=c._traffic_run
                old_entries=dict(old_run.snapshot)
                prior_winner=c._layered_traffic_rotation[2]
                self.assertIsNotNone(prior_winner)
                # Expire the original observations, then deliver closures
                # on every directed physical road segment via the real
                # vector matcher and the ordinary path-directed fetcher.
                pp=c._layered_static_memo[0]
                road=pp['car'].graph
                features=[]
                for e in road.edges:
                    a,b=road.nodes[e.u],road.nodes[e.v]
                    features.extend((Feature((a,b),'residential',0.,0.,True,True),
                                     Feature((b,a),'residential',0.,0.,True,True)))
                tiles={tile for j in range(len(road.edges))
                       for tile in c._traffic_matcher.edge_tiles(j)}
                for tile in tiles:
                    client.tiles['vector',tile]=tuple(features)
                    client.cache['vector',tile]=Tile((),time.monotonic()-1.)
                c._traffic_expiry=time.monotonic()-1.
                closed,q=await refresh()
                self.assertIs(c.graph,graph)
                self.assertIs(q.resume_token,token)
                self.assertLess(len(q.deferred),len(p.deferred))
                self.assertIsNot(c._traffic_run,old_run)
                self.assertEqual(old_run.snapshot,old_entries)
                self.assertTrue(any(prior_winner in window for _,_,window,_ in comparisons))
                self.assertTrue(any(o.estimate==math.inf
                    for _,_,_,out in comparisons for row in out.evaluated
                    for o in row.traffic.observations.values()))
                self.assertGreater(closed['travel_seconds'],first['travel_seconds']+1e-7)
                self.assertTrue(closed['multimodal_recovery_local_pending'])
                # The closure refresh above already contributed to the
                # new comparison round. Its rows must not be discarded
                # merely because the following continuation loop starts now.
                replayed=set()
                for _ in range(35):
                    result,q=await refresh()
                    self.assertIs(q.resume_token,token)
                    self.assertIs(c.graph,graph)
                    self.assertEqual(result['search_pending'],
                                     result['multimodal_recovery_local_pending'])
                    self.assertFalse(q.pruned)
                    archived={b.reference_modes for b in q.branches
                              if isinstance(b,StaticBranchRecord) and b.feasible}
                    for _,_,window,out in comparisons:
                        replayed.update(archived.intersection(window))
                    if result['multimodal_traffic_round_complete']:break
                self.assertFalse(q.deferred)
                self.assertEqual(len(q.branches),27)
                self.assertEqual(observed_modes,
                                 {b.reference_modes for b in q.branches if b.feasible})
                self.assertTrue(replayed)
                self.assertTrue(result['multimodal_traffic_round_complete'])
                self.assertFalse(result['multimodal_recovery_local_pending'])
                self.assertFalse(result['search_pending'])
                self.assertFalse(result['within_tolerance'])
                # An exhausted geographic search can now reuse its result
                # until either evidence or retry policy changes.
                c._traffic_run=Run.for_refresh(client,c.settings)
                comparisons.clear()
                stable=await c._calculate()
                self.assertFalse(comparisons)
                self.assertEqual(stable['travel_seconds'],result['travel_seconds'])
                self.assertTrue(stable['multimodal_traffic_round_complete'])
                # Replace a tile before its old expiry: the new pinned
                # identity must reopen the comparison even with HTTP blocked.
                tile=next(iter(tiles))
                client.cache['vector',tile]=Tile((),time.monotonic()+120.)
                reopened,q=await refresh()
                self.assertIs(q.resume_token,token)
                self.assertFalse(reopened['multimodal_traffic_round_complete'])
                self.assertTrue(reopened['multimodal_recovery_local_pending'])
                self.assertLessEqual(reopened['multimodal_traffic_round_seen'],5)
                self.assertEqual(c.calls,[])
