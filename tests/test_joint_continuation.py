"""AP14b1: a joint ledger makes bounded, lossless progress on a frozen model."""
import unittest

from test_car_profile import raw,profiles
from test_local_snap_recovery import KEY,xy
from tile_test.search import TileCoverage
from tile_test.multimodal_global import plan_joint_domains,compact_static_boundaries,compact_static_ledger,StaticBranchRecord


class JointContinuationTests(unittest.TestCase):
    def setUp(self):
        points=[xy(x*50,y*50) for y in range(3) for x in range(3)]
        ways=[]
        for y in range(3):
            for x in range(3):
                n=3*y+x+1
                for other in ([n+1] if x<2 else [])+([n+3] if y<2 else []):
                    ways.append(((n,other),{'maxspeed':'30'}))
        self.args=(profiles(raw(points,ways)),TileCoverage(frozenset({KEY})),
                   (points[0],points[2],points[8]),('taxi',)*3,(1.4,)*3,(.1,)*3,(.1,)*3)
        self.kw=dict(car_expanded_radii=(.1,)*3,tolerance=0.,physical_geometry=False)

    def test_bounded_resume_matches_exhaustive(self):
        token=object()
        p=plan_joint_domains(*self.args,**self.kw,max_branches=5,resume_token=token)
        self.assertEqual(len(p.branches),5)
        self.assertEqual(len(p.deferred),22)
        self.assertIsNotNone(p.best)
        for _ in range(6):
            if not p.deferred:break
            old=p
            p=plan_joint_domains(*self.args,**self.kw,max_branches=5,previous=old,resume_token=token)
            self.assertLess(len(p.deferred),len(old.deferred))
            self.assertLessEqual(len(p.branches)-len(old.branches),5)
            self.assertTrue(all(a is b for a,b in zip(old.branches,p.branches)))
            self.assertLessEqual(p.best.lifted.result.travel_seconds,old.best.lifted.result.travel_seconds)
            self.assertGreaterEqual(p.solves,old.solves)
            self.assertEqual(len(p.branches)+len(p.pruned)+len(p.deferred),27)
            self.assertEqual(p.floors,old.floors)
        self.assertFalse(p.deferred)
        full=plan_joint_domains(*self.args,**self.kw,max_branches=27)
        self.assertEqual(set(b.reference_modes for b in p.branches),set(b.reference_modes for b in full.branches))
        self.assertAlmostEqual(p.best.lifted.result.travel_seconds,full.best.lifted.result.travel_seconds)
        self.assertIsNone(p.continuous_bounds)
        self.assertIsNone(p.static_refinement)

    def test_rejects_changed_generation_and_inputs(self):
        token=object()
        p=plan_joint_domains(*self.args,**self.kw,max_branches=5,resume_token=token)
        with self.assertRaises(ValueError):
            plan_joint_domains(*self.args,**self.kw,previous=p,resume_token=object())
        with self.assertRaises(ValueError):
            plan_joint_domains(*self.args,**self.kw,previous=p)
        with self.assertRaises(ValueError):
            plan_joint_domains(*self.args,**{**self.kw,'tolerance':1.},previous=p,resume_token=token)
        with self.assertRaises(ValueError):
            plan_joint_domains(dict(self.args[0]),*self.args[1:],**self.kw,previous=p,resume_token=token)

    def test_static_compaction_preserves_routes_domains_and_bounds(self):
        from dataclasses import replace
        from tile_test.multimodal_domain_bounds import continuous_domain_bounds
        from tile_test.multimodal_adapters import geographic_proof
        pp,coverage,points,modes,foot,normal,expanded=self.args
        # Explicit open nodes exercise the label storage independently
        # of a fixture's particular tile boundaries.
        opens=tuple(sorted(pp['walking'].graph.nodes.items()))
        kw=dict(self.kw,open_nodes=opens,physical_geometry=True)
        p=plan_joint_domains(*self.args,**kw,max_branches=27)
        self.assertIsNotNone(p.best)
        self.assertTrue(p.best.lifted.result.boundary)
        self.assertTrue(any(b is not p.best and b.feasible and b.lifted.result.boundary
                            for b in p.branches))
        q=compact_static_boundaries(p)
        self.assertIs(q.best.lifted.result,p.best.lifted.result)
        self.assertEqual(q.floors,p.floors)
        self.assertEqual(q.unresolved,p.unresolved)
        self.assertEqual(q.deferred,p.deferred)
        self.assertEqual(q.pruned,p.pruned)
        self.assertEqual(q.solves,p.solves)
        for old,new in zip(p.branches,q.branches):
            self.assertEqual(new.reference_modes,old.reference_modes)
            for a,b in ((old.reference,new.reference),(old.lifted,new.lifted)):
                if a is None:
                    self.assertIsNone(b);continue
                self.assertIs(a.domain,b.domain)
                self.assertIs(a.problem,b.problem)
                self.assertEqual(a.frontier,b.frontier)
                self.assertEqual(a.pending,b.pending)
                if a.result is not None:
                    self.assertEqual(replace(a.result,boundary=()),replace(b.result,boundary=()))
                    if a.result is not p.best.lifted.result:
                        self.assertFalse(b.result.boundary)
            if old.reference is old.lifted:self.assertIs(new.reference,new.lifted)
        def bounds(plan):
            return continuous_domain_bounds(pp,plan,points,modes,foot,normal,expanded,
                kw['car_expanded_radii'],physical_geometry=True,clean=True,open_nodes=opens)
        self.assertEqual(bounds(p),bounds(q))
        # The conditional proof of a compacted losing branch may weaken,
        # but must not strengthen from falsely assuming there are no opens.
        old=next(b for b in p.branches if b is not p.best and b.feasible and
                 b.lifted.result is not p.best.lifted.result and b.lifted.result.boundary)
        new=next(b for b in q.branches if b.reference_modes==old.reference_modes)
        candidates=coverage.candidates(points,(160/3.6,)*3)
        def proof(b):
            o=b.lifted
            return geographic_proof(pp,o.problem,o.result,coverage,candidates,(160/3.6,)*3,
                o.radii,clean=True,open_nodes=opens)
        self.assertLessEqual(proof(new).lower_seconds,proof(old).lower_seconds+1e-7)

    def test_compacted_batches_keep_exact_finite_incumbent(self):
        pp=self.args[0]
        kw=dict(self.kw,open_nodes=tuple(pp['walking'].graph.nodes.items()))
        token=object()
        p=compact_static_boundaries(plan_joint_domains(*self.args,**kw,resume_token=token))
        for _ in range(6):
            if not p.deferred:break
            p=compact_static_boundaries(plan_joint_domains(*self.args,**kw,
                previous=p,resume_token=token))
        self.assertFalse(p.deferred)
        full=plan_joint_domains(*self.args,**kw,max_branches=27)
        self.assertEqual(p.best.reference_modes,full.best.reference_modes)
        self.assertEqual(p.best.lifted.result,full.best.lifted.result)
        self.assertEqual(p.floors,full.floors)
        self.assertEqual(p.unresolved,full.unresolved)

    def test_fixed_target_shares_approach_across_resume_batches(self):
        from unittest.mock import patch
        from tile_test import multimodal_recovery as recovery
        pp,coverage,points,modes,foot,normal,expanded=self.args
        args=(pp,coverage,points,modes,foot,normal+(.1,),expanded+(.1,))
        kw=dict(self.kw,target_point=xy(50,50))
        token=object()
        with patch.object(recovery,'strict_gps_choices',wraps=recovery.strict_gps_choices) as calls:
            p=plan_joint_domains(*args,**kw,resume_token=token)
            # Native Taxi already computes all three hypotheses. Equal
            # normal/comparison radii share the immutable source data.
            self.assertEqual(calls.call_count,3)
        def approaches(plan):
            return [approach for b in plan.branches for o in (b.reference,b.lifted)
                    if o is not None and o.problem is not None
                    for approach in o.problem.target_approaches if approach is not None]
        first=approaches(p)
        self.assertTrue(first)
        self.assertTrue(all(a is first[0] for a in first))
        for _ in range(6):
            if not p.deferred:break
            p=plan_joint_domains(*args,**kw,previous=p,resume_token=token)
            self.assertTrue(all(a is first[0] for a in approaches(p)))
        self.assertFalse(p.deferred)
        full=plan_joint_domains(*args,**kw,max_branches=27)
        self.assertEqual(p.best.reference_modes,full.best.reference_modes)
        self.assertEqual(p.best.lifted.result,full.best.lifted.result)
        self.assertEqual(p.floors,full.floors)
        self.assertEqual(p.unresolved,full.unresolved)
        # A fresh generation does not inherit even an equal target model.
        self.assertIsNot(approaches(full)[0],first[0])

    def test_strict_cache_distinguishes_comparison_radius(self):
        from unittest.mock import patch
        from tile_test import multimodal_recovery as recovery
        with patch.object(recovery,'strict_gps_choices',wraps=recovery.strict_gps_choices) as calls:
            p=plan_joint_domains(*self.args,**dict(self.kw,car_expanded_radii=(200.,)*3))
        self.assertIsNotNone(p.best)
        # The all-Car comparison searches farther than native Taxi even
        # though the initial permitted GPS projection radius is identical.
        self.assertEqual(calls.call_count,6)
        self.assertEqual({c.kwargs['comparison_radius'] for c in calls.call_args_list},{.1,200.})

    def test_bounded_full_rows_preserve_exhaustive_static_winner(self):
        from tile_test.multimodal_domain_bounds import continuous_domain_bounds
        pp,coverage,points,modes,foot,normal,expanded=self.args
        token=object()
        p=compact_static_ledger(plan_joint_domains(*self.args,**self.kw,resume_token=token),max_full=2)
        for _ in range(27):
            self.assertLessEqual(sum(b.lifted is not None for b in p.branches),2)
            if not p.deferred:break
            old=p
            p=compact_static_ledger(plan_joint_domains(*self.args,**self.kw,
                max_branches=1,previous=old,resume_token=token),max_full=2)
            self.assertLessEqual(p.best.lifted.result.travel_seconds,old.best.lifted.result.travel_seconds)
            self.assertLess(len(p.deferred),len(old.deferred))
        self.assertFalse(p.deferred)
        full=plan_joint_domains(*self.args,**self.kw,max_branches=27)
        self.assertEqual(p.best.reference_modes,full.best.reference_modes)
        self.assertEqual(p.best.lifted.result,full.best.lifted.result)
        self.assertEqual(p.unresolved,full.unresolved)
        self.assertEqual(p.floors,full.floors)
        self.assertEqual(len(p.branches),len(full.branches))
        originals={b.reference_modes:b for b in full.branches}
        for b in p.branches:
            original=originals[b.reference_modes]
            self.assertEqual(b.feasible,original.feasible)
            self.assertEqual(b.reference.domain,original.reference.domain)
            self.assertEqual(b.reference.frontier,original.reference.frontier)
            self.assertEqual(b.reference.pending,original.reference.pending)
            if isinstance(b,StaticBranchRecord):
                self.assertIsNone(b.reference.problem)
                self.assertIsNone(b.reference.result)
                self.assertIsNone(b.lifted)
                if b.feasible:self.assertEqual(b.finite_seconds,original.lifted.result.travel_seconds)
        self.assertTrue(any(isinstance(b,StaticBranchRecord) for b in p.branches))
        def bounds(plan):
            return continuous_domain_bounds(pp,plan,points,modes,foot,normal,expanded,
                self.kw['car_expanded_radii'],physical_geometry=True,clean=True,open_nodes=())
        self.assertEqual(bounds(p),bounds(full))

    def test_archived_traffic_window_replays_exact_fixed_target_domains(self):
        from dataclasses import replace
        from tile_test.multimodal_global import restore_traffic_window,traffic_window
        pp,coverage,points,modes,foot,normal,expanded=self.args
        args=(pp,coverage,points,modes,foot,normal+(.1,),expanded+(.1,))
        token=object()
        kw=dict(self.kw,target_point=xy(50,50),traffic_sources=(0,1,2),resume_token=token)
        full=plan_joint_domains(*args,**kw,max_branches=27)
        archive=compact_static_ledger(full,max_full=1)
        originals={b.reference_modes:b for b in full.branches}
        self.assertTrue(archive.replay_static)
        cursor=0;seen=set()
        for _ in range(14):
            selected,cursor=traffic_window(archive,cursor=cursor,max_branches=2)
            fresh=restore_traffic_window(archive,pp,selected,resume_token=token,max_branches=2)
            self.assertLessEqual(sum(b.lifted is not None for b in fresh.branches),3)
            for b in fresh.branches:
                if b.reference_modes not in selected:continue
                old=originals[b.reference_modes]
                self.assertEqual(b.reference.domain,old.reference.domain)
                self.assertEqual(b.reference.result,old.reference.result)
                self.assertEqual(b.lifted.result,old.lifted.result)
                self.assertEqual(b.lifted.problem.sources,old.lifted.problem.sources)
                self.assertEqual(b.lifted.problem.target_attachments,old.lifted.problem.target_attachments)
                seen.add(b.reference_modes)
        self.assertEqual(seen,{b.reference_modes for b in full.branches if b.feasible})
        self.assertEqual(sum(b.lifted is not None for b in archive.branches),1)
        chosen=next(b for b in archive.branches if isinstance(b,StaticBranchRecord) and b.feasible)
        with self.assertRaises(ValueError):
            restore_traffic_window(archive,pp,(chosen.reference_modes,),resume_token=object())
        with self.assertRaises(ValueError):
            restore_traffic_window(archive,dict(pp),(chosen.reference_modes,),resume_token=token)
        with self.assertRaises(ValueError):
            restore_traffic_window(replace(archive,replay_static=False),pp,(chosen.reference_modes,),resume_token=token)
        corrupted=replace(archive,branches=tuple(
            replace(b,finite_seconds=b.finite_seconds+1.) if b is chosen else b for b in archive.branches))
        with self.assertRaises(ValueError):
            restore_traffic_window(corrupted,pp,(chosen.reference_modes,),resume_token=token)

    def test_archived_traffic_replay_preserves_wider_car_hypothesis(self):
        from tile_test.multimodal_global import restore_traffic_window
        # Small nearest public road versus a longer component outside
        # the initial radius, but within the wider Car comparison radius.
        points=[xy(0),xy(10),xy(0,30),xy(500,30)]
        pp=profiles(raw(points,[((1,2),{}),((3,4),{'maxspeed':'36'})]))
        coverage=TileCoverage(frozenset({KEY}))
        args=(pp,coverage,(points[0],),('taxi',),(1.4,),(5.,100.),(100.,100.))
        token=object()
        plan=plan_joint_domains(*args,car_expanded_radii=(100.,),target_point=xy(200,30),
                                traffic_sources=(0,),resume_token=token,max_branches=3)
        car=next(b for b in plan.branches if b.reference_modes==('car',))
        self.assertTrue(car.feasible)
        self.assertEqual(car.reference.domain.strict_hypotheses[0].radius,100.)
        # Keep the original finite winner and ensure the Car row is
        # archived even if it happens to be the finite winner itself.
        from dataclasses import replace
        record=StaticBranchRecord(car.reference_modes,replace(car.reference,problem=None,result=None),
                                  True,car.lifted.result.travel_seconds)
        archive=replace(plan,branches=tuple(record if b is car else b for b in plan.branches))
        fresh=restore_traffic_window(archive,pp,(('car',),),resume_token=token)
        replay=next(b for b in fresh.branches if b.reference_modes==('car',))
        self.assertEqual(replay.reference.domain,car.reference.domain)
        self.assertEqual(replay.lifted.problem.sources,car.lifted.problem.sources)
        self.assertEqual(replay.lifted.result,car.lifted.result)

    def test_promoted_traffic_winner_needs_no_replay_after_continuation(self):
        from unittest.mock import patch
        from tile_test.multimodal_global import restore_traffic_window
        from tile_test.multimodal_runtime import compact_traffic_baseline,retain_traffic_baseline,best_independent
        from tile_test import multimodal_global as global_module
        pp,coverage,points,modes,foot,normal,expanded=self.args
        token=object()
        kw=dict(self.kw,traffic_sources=(0,1,2),resume_token=token)
        p=compact_traffic_baseline(plan_joint_domains(*self.args,**kw,max_branches=10),modes)
        old_safe=best_independent(p)
        row=next(b for b in p.branches if isinstance(b,StaticBranchRecord) and b.feasible)
        window=(row.reference_modes,)
        full=restore_traffic_window(p,pp,window,resume_token=token)
        promoted=retain_traffic_baseline(p,full,modes,row.reference_modes)
        self.assertLessEqual(sum(b.lifted is not None for b in promoted.branches),5)
        self.assertEqual(p.best.lifted.result.travel_seconds,promoted.best.lifted.result.travel_seconds)
        self.assertEqual(p.floors,promoted.floors)
        self.assertEqual(p.unresolved,promoted.unresolved)
        if old_safe is not None:
            self.assertLessEqual(best_independent(promoted)[1].travel_seconds,old_safe[1].travel_seconds)
        saved=next(b for b in promoted.branches if b.reference_modes==row.reference_modes)
        self.assertIsNotNone(saved.lifted)
        self.assertEqual(saved.lifted.result.travel_seconds,row.finite_seconds)
        continued=compact_traffic_baseline(plan_joint_domains(*self.args,**kw,
            max_branches=5,previous=promoted),modes,winner=row.reference_modes)
        self.assertLessEqual(sum(b.lifted is not None for b in continued.branches),5)
        self.assertLess(len(continued.deferred),len(promoted.deferred))
        with patch.object(global_module,'prepare_local_problem',side_effect=AssertionError('replayed retained winner')):
            restored=restore_traffic_window(continued,pp,window,resume_token=token)
        self.assertIs(next(b for b in restored.branches if b.reference_modes==row.reference_modes),
                      next(b for b in continued.branches if b.reference_modes==row.reference_modes))
        with self.assertRaises(ValueError):
            retain_traffic_baseline(p,plan_joint_domains(*self.args,**dict(kw,resume_token=object())),
                                    modes,row.reference_modes)

    def test_shared_traffic_costs_invalidate_on_exact_evidence_change(self):
        from unittest.mock import patch
        from dataclasses import replace
        from test_traffic import Tile
        from tile_test.tile_grid import xyz
        from tile_test.traffic.matching import Matcher
        from tile_test.traffic import multimodal as traffic
        from tile_test.cancellation import SearchSuperseded
        pp,_,points,*_=self.args
        car=pp['car'];matcher=Matcher(car);tile=xyz(points[0])
        entry=Tile((),300.)
        shared=traffic.SharedTrafficCosts()
        with patch.object(traffic,'build_traffic_costs',wraps=traffic.build_traffic_costs) as build:
            first=shared.read(car,matcher,{tile:entry},{})
            self.assertIs(shared.read(car,matcher,{tile:entry},{}),first)
            self.assertEqual(build.call_count,1)
            for vector,raster,green in (
                    ({tile:replace(entry,expires=301.)},{},False),
                    ({tile:Tile((),301.)},{},False),
                    ({tile:entry,(tile[0],tile[1]+1,tile[2]):entry},{},False),
                    ({},{},False),
                    ({tile:entry},{},True)):
                model=shared.read(car,matcher,vector,raster,green=green)
                direct=traffic.build_traffic_costs(car,matcher,vector,raster,green=green)
                self.assertEqual(model.observations,direct.observations)
                self.assertEqual(model.pieces,direct.pieces)
                self.assertEqual(model.counts,direct.counts)
                self.assertEqual(model.allowed,direct.allowed)
                self.assertEqual(model.stops,direct.stops)
                for name in ('nominal','lower','upper'):
                    self.assertEqual(getattr(model,name).times,getattr(direct,name).times)
                    self.assertEqual(getattr(model,name).pieces,getattr(direct,name).pieces)
                self.assertIs(shared.read(car,matcher,vector,raster,green=green),model)
            self.assertEqual(build.call_count,11)
            changed=shared.read(car,Matcher(car),{tile:entry},{},green=True)
            self.assertIsNot(changed,model)
            self.assertEqual(build.call_count,12)
            with self.assertRaises(SearchSuperseded):
                shared.read(car,matcher,{tile:entry},{},cancel=lambda:True)

    def test_shared_costs_real_joint_routes_match_independent_models(self):
        import asyncio
        import time
        from unittest.mock import patch
        from test_traffic import Tile,FakeClient,Run,Feature
        from tile_test.traffic.matching import Matcher
        from tile_test.traffic import multimodal as traffic
        from tile_test.multimodal_global import refine_joint_domains
        pp,coverage,points,modes,foot,normal,expanded=self.args
        # A fixed target makes branch-specific zone attachments part of the
        # comparison as well. A closed vector segment must remain closed.
        args=(pp,coverage,points,modes,foot,normal+(.1,),expanded+(.1,))
        p=plan_joint_domains(*args,**dict(self.kw,traffic_sources=(0,1,2),target_point=xy(50,50)),max_branches=5)
        matcher=Matcher(pp['car'])
        car=pp['car'];e=car.graph.edges[0]
        feature=Feature((car.graph.nodes[e.u],car.graph.nodes[e.v]),'residential',0.,0.,True,True)
        tiles={tile for j in range(len(car.graph.edges)) for tile in matcher.edge_tiles(j)}
        client=FakeClient({})
        client.cache={('vector',tile):Tile((feature,),time.monotonic()+120.) for tile in tiles}
        settings={'traffic_strategy':'vector','optimization_tolerance':0.}
        async def execute(fn,*a):return fn(*a)
        async def independent(*a,**kw):
            kw.pop('shared_costs',None)
            kw.pop('shared_solves',None)
            return await traffic.refine(*a,**kw)
        async def compare(refine=None):
            return await refine_joint_domains(client,settings,Run.for_refresh(client,settings),matcher,
                execute,p,pp,cache_only=True,_refine=refine)
        with patch.object(traffic,'build_traffic_costs',wraps=traffic.build_traffic_costs) as build:
            shared=asyncio.run(compare())
            self.assertGreater(len(shared.evaluated),1)
            self.assertEqual(build.call_count,1)
            self.assertTrue(all(row.traffic.overlay is shared.evaluated[0].traffic.overlay for row in shared.evaluated))
            self.assertTrue(all(row.traffic.upper_overlay is shared.evaluated[0].traffic.upper_overlay for row in shared.evaluated))
            baseline=asyncio.run(compare(independent))
            self.assertEqual(build.call_count,1+len(baseline.evaluated))
        self.assertEqual(shared.unresolved,baseline.unresolved)
        self.assertEqual(shared.global_lower_seconds,baseline.global_lower_seconds)
        self.assertEqual(shared.chosen.branch.reference_modes,baseline.chosen.branch.reference_modes)
        self.assertEqual(shared.chosen.result,baseline.chosen.result)
        for a,b in zip(shared.evaluated,baseline.evaluated):
            self.assertEqual(a.branch.reference_modes,b.branch.reference_modes)
            self.assertEqual(a.verified,b.verified)
            for k in ('static','optimistic','nominal','upper','allowed','stops','reason','observations','pieces'):
                self.assertEqual(getattr(a.traffic,k),getattr(b.traffic,k))
        self.assertEqual(client.calls,[])

    def test_exact_traffic_solve_reuse_and_domain_invalidation(self):
        from dataclasses import replace
        from unittest.mock import patch
        from test_traffic import Tile
        from tile_test.tile_grid import xyz
        from tile_test.traffic.matching import Matcher
        from tile_test.traffic import multimodal as traffic
        from tile_test.multimodal_split import candidate_transfers,SplitTopology
        from tile_test.cancellation import SearchSuperseded
        pp,coverage,points,modes,foot,normal,expanded=self.args
        p=plan_joint_domains(*self.args,**dict(self.kw,traffic_sources=(0,1,2)))
        problem=p.best.lifted.problem
        matcher=Matcher(pp['car'])
        tile=xyz(points[0])
        entry=Tile((),300.)
        costs=traffic.SharedTrafficCosts()
        model=costs.read(pp['car'],matcher,{tile:entry},{})
        cache=traffic.SharedTrafficSolves()
        cuts=candidate_transfers(pp,problem.sources,target_attachments=problem.target_attachments,
                                 overlays=(model.nominal,model.lower,model.upper),stop_ranges=(model.stops,))
        topo=cache.topology(pp,cuts,model)
        self.assertIs(cache.topology(pp,dict(cuts),model),topo)
        self.assertEqual(cache.topology_hits,1)
        first=cache.solve(topo,problem,'upper')
        self.assertIs(cache.solve(topo,replace(problem),'upper'),first)
        self.assertEqual((cache.solves,cache.hits),(1,1))
        changed=replace(problem,sources=(replace(problem.sources[0],walking_mps=1.1),)+problem.sources[1:])
        got=cache.solve(topo,changed,'upper')
        expected=topo.solve(changed.sources,target_point=changed.target_point,
            target_attachments=changed.target_attachments,geometric=changed.geometric,
            overlay=model.upper,allowed_arcs=model.allowed,stop_ranges=model.stops)
        self.assertEqual(got,expected)
        self.assertEqual(cache.solves,2)
        cache.solve(topo,problem,'lower')
        self.assertEqual(cache.solves,3)
        cache.solve(topo,problem,'upper',open_nodes=((next(iter(pp['walking'].graph.nodes)),
            next(iter(pp['walking'].graph.nodes.values()))),))
        self.assertEqual(cache.solves,4)
        new_model=costs.read(pp['car'],matcher,{tile:Tile((),301.)},{})
        self.assertIs(cache.topology(pp,cuts,new_model),topo)
        self.assertEqual(len(cache.results),0)
        self.assertEqual(cache.solve(topo,problem,'upper'),first)
        self.assertEqual(cache.solves,5)
        with self.assertRaises(SearchSuperseded):
            cache.solve(topo,problem,'upper',cancel=lambda:True)
        # A large boundary array must not get an additional cache owner.
        large=replace(first,boundary=(None,)*4097)
        with patch.object(SplitTopology,'solve',return_value=large) as solve:
            self.assertIs(cache.solve(topo,problem,'nominal'),large)
            self.assertIs(cache.solve(topo,problem,'nominal'),large)
            self.assertEqual(solve.call_count,2)

    def test_geometry_cache_reuses_unchanged_sources_not_old_recovery_results(self):
        from unittest.mock import patch
        from tile_test.multimodal_joint_recovery import RecoveryGeometryCache
        from tile_test import multimodal_recovery as recovery
        pp,coverage,points,modes,foot,normal,expanded=self.args
        cache=RecoveryGeometryCache()
        kw=dict(self.kw,_geometry_cache=cache,max_branches=5)
        with patch.object(recovery,'strict_gps_choices',wraps=recovery.strict_gps_choices) as snap:
            first=plan_joint_domains(*self.args,**kw)
            count=snap.call_count
            self.assertGreater(count,0)
            again=plan_joint_domains(*self.args,**kw)
            self.assertEqual(snap.call_count,count)
            self.assertIsNot(again,first)
            self.assertEqual(again.best.lifted.result.travel_seconds,first.best.lifted.result.travel_seconds)
            # Keep the new root on the same road, inside the 0.1 m
            # fixture radius; a diagonal 3 m offset has no valid snap.
            moved=(xy(3),)+points[1:]
            changed=plan_joint_domains(pp,coverage,moved,modes,foot,normal,expanded,**kw)
            additional=snap.call_count-count
            self.assertGreater(additional,0)
            self.assertLess(additional,count)
            cold=plan_joint_domains(pp,coverage,moved,modes,foot,normal,expanded,
                **dict(self.kw,max_branches=5))
            self.assertIsNotNone(changed.best)
            self.assertIsNotNone(cold.best)
            self.assertEqual(changed.best.lifted.result,cold.best.lifted.result)
        self.assertLessEqual(len(cache.strict),128)
        self.assertLessEqual(len(cache.zones),4)
        strict,zones=cache.for_profiles(dict(pp))
        self.assertEqual(strict,{})
        self.assertEqual(zones,{})
