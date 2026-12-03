"""AP12 optional graph adapter: real mapped egress and work-budget behavior."""
import unittest
from dataclasses import dataclass, replace
from types import SimpleNamespace as NS
from unittest.mock import patch

import test_tiles
from tile_test.multimodal import Attachment
from tile_test.multimodal_refinement import refine_loaded_problem


@dataclass(frozen=True)
class ToyProblem:
    sources: tuple
    target_attachments: tuple
    target_approaches: tuple
    target_point: tuple = (48.,11.001)
    geometric: bool = False

    def with_traffic_targets(self,*args,**kwargs):return self

    def solve(self,profiles,**kwargs):
        target=min(self.target_attachments[0],key=lambda a:10*a.fraction+a.seconds)
        return NS(routes=(target,),travel_seconds=10*target.fraction+target.seconds)


class ContinuousRefinementTests(unittest.TestCase):
    def test_budget_and_verified_target_candidate(self):
        source=NS(mode='car',walking_mps=1.,starts=(Attachment(0,0.),),car_starts=(),car_targets=())
        edge=NS(u=1,v=2)
        graph=NS(edges=(edge,),nodes={1:(48.,11.),2:(48.,11.001)})
        profiles=dict(walking=NS(graph=graph),car=NS(graph=graph))
        approach=NS(radius_domains={0:((.5,1.),)},immediate_cost=lambda j,f:5*(1-f) if .5<=f<=1 else float('inf'))
        p=ToyProblem((source,),((Attachment(0,1.),),),(approach,))
        r=refine_loaded_problem(profiles,p,max_samples=1,batch_size=1,max_graph_settled=0)
        self.assertEqual((r.solves,r.samples,r.scanned),(2,1,1))
        self.assertEqual(r.upper_seconds,7.5)
        self.assertEqual(r.lower_seconds,0.)
        self.assertFalse(r.within_tolerance)
        self.assertEqual(r.result.routes[0].fraction,.5)
        self.assertTrue(r.result.routes[0].mapped_egress)
        self.assertEqual(p.target_attachments[0],(Attachment(0,1.),))
        unchanged=refine_loaded_problem(profiles,p,max_samples=0,max_graph_settled=0)
        self.assertEqual((unchanged.upper_seconds,unchanged.solves),(10.,1))

    def test_rejected_parking_samples_do_not_create_witness_or_certificate(self):
        source=NS(mode='car',walking_mps=1.,starts=(Attachment(0,0.),),car_starts=(),car_targets=())
        graph=NS(edges=(NS(u=1,v=2),),nodes={1:(48.,11.),2:(48.,11.001)})
        profiles=dict(walking=NS(graph=graph),car=NS(graph=graph))
        approach=NS(radius_domains={0:((.5,1.),)},immediate_cost=lambda *args:float('inf'))
        p=ToyProblem((source,),((Attachment(0,1.),),),(approach,))
        r=refine_loaded_problem(profiles,p,max_samples=4,max_graph_settled=0)
        self.assertEqual(r.upper_seconds,10.)
        self.assertEqual(r.solves,1)
        self.assertEqual(r.samples,4)
        self.assertFalse(r.within_tolerance)

    def test_real_fixed_zone_route_is_improved_and_reconstructible(self):
        from test_car_profile import raw,profiles,east
        from tile_test.multimodal_adapters import prepare_local_problem,route_features
        from tile_test.routing import distance,interpolate
        a=(48.,11.);b=east(a,300.)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        p=prepare_local_problem(pp,(a,),('car',),(20.,),(5.,),target_point=b,target_radius=100.)
        # Deliberately omit the AP10 radius boundary from the finite input.
        endpoint=min(p.target_attachments[0],key=lambda a:a.seconds)
        p=replace(p,target_attachments=((endpoint,),))
        base=p.solve(pp)
        r=refine_loaded_problem(pp,p,max_samples=4,batch_size=2,max_graph_settled=0)
        self.assertTrue(r.result.routes)
        self.assertLess(r.upper_seconds,base.travel_seconds)
        self.assertLessEqual(r.lower_seconds,r.upper_seconds)
        route=r.result.routes[0];e=pp['car'].graph.edges[route.target.edge]
        pos=interpolate(pp['car'].graph.nodes[e.u],pp['car'].graph.nodes[e.v],route.target.fraction)
        self.assertLessEqual(distance(pos,b),100.)
        self.assertTrue(route_features(pp,r.problem.sources[0],route,a,b,zone_approach=r.problem.target_approaches[0]))

    def test_real_moving_taxi_keeps_finite_witness_at_zero_extra_budget(self):
        from test_car_profile import raw,profiles,east
        from tile_test.multimodal_adapters import prepare_local_problem
        a=(48.,11.);b=east(a,300.)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        p=prepare_local_problem(pp,(a,b),('taxi','walking'),(1.,1.),(5.,5.))
        base=p.solve(pp)
        r=refine_loaded_problem(pp,p,max_samples=0,max_graph_settled=0)
        self.assertTrue(r.result.routes)
        self.assertAlmostEqual(r.upper_seconds,base.travel_seconds,places=7)
        self.assertLessEqual(r.lower_seconds,r.upper_seconds)
        self.assertFalse(r.within_tolerance)
        self.assertEqual(r.solves,1)


    def test_existing_witness_avoids_baseline_solve_and_tight_floor_skips_all_work(self):
        source=NS(mode='car',walking_mps=1.,starts=(Attachment(0,0.),),car_starts=(),car_targets=())
        graph=NS(edges=(NS(u=1,v=2),),nodes={1:(48.,11.),2:(48.,11.001)})
        pp=dict(walking=NS(graph=graph),car=NS(graph=graph))
        approach=NS(radius_domains={0:((.5,1.),)},immediate_cost=lambda j,f:5*(1-f))
        p=ToyProblem((source,),((Attachment(0,1.),),),(approach,))
        baseline=p.solve(pp)
        with patch.object(ToyProblem,'solve',side_effect=AssertionError('unexpected solve')):
            r=refine_loaded_problem(pp,p,initial_result=baseline,known_lower=9.9,tolerance=.2)
            self.assertIs(r.result,baseline)
            self.assertEqual((r.solves,r.scanned,r.samples),(0,0,0))
            r=refine_loaded_problem(pp,p,initial_result=baseline,known_lower=8.,incumbent_seconds=8.,
                                    max_extra_solves=2)
            self.assertIs(r.result,baseline)
            self.assertEqual(r.solves,0)
        r=refine_loaded_problem(pp,p,initial_result=baseline,known_lower=0.,max_graph_settled=0,
                                max_samples=4,batch_size=1,max_extra_solves=1)
        self.assertEqual(r.solves,1)
        self.assertEqual(r.samples,1)
        self.assertEqual(r.upper_seconds,7.5)
        self.assertEqual(p.target_attachments[0],(Attachment(0,1.),))


    def test_existing_verified_closure_cannot_be_bypassed_by_parking_refinement(self):
        from test_car_profile import raw,profiles,east
        from tile_test.multimodal_adapters import prepare_local_problem
        from tile_test.driving import CostOverlay
        a=(48.,11.);b=east(a,300.)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        p=prepare_local_problem(pp,(a,),('car',),(20.,),(5.,),
                                target_point=b,target_radius=100.,traffic_sources=(0,))
        endpoint=min(p.target_attachments[0],key=lambda a:a.seconds)
        p=replace(p,target_attachments=((endpoint,),))
        # Open traversal, but only the far endpoint is legal for stopping.
        allowed=frozenset(pp['car'].arc_by_key)
        stops={endpoint.edge:((endpoint.fraction,endpoint.fraction),)}
        overlay=CostOverlay(pp['car'])
        base=p.solve(pp,overlay=overlay,allowed_arcs=allowed,stop_ranges=stops)
        self.assertTrue(base.routes)
        r=refine_loaded_problem(pp,p,overlay=overlay,allowed_arcs=allowed,stop_ranges=stops,
                                initial_result=base,max_samples=4,batch_size=2,max_extra_solves=2,
                                known_lower=0.,max_graph_settled=0)
        self.assertIs(r.result,base)
        self.assertEqual(r.result.routes[0].target,base.routes[0].target)
        self.assertLessEqual(r.solves,2)


class StaticRefinementCheckpointTests(unittest.TestCase):
    def test_retains_sampled_cuts_and_interval_queue_without_rescanning(self):
        source=NS(mode='car',walking_mps=1.,starts=(Attachment(0,0.),),car_starts=(),car_targets=())
        graph=NS(edges=(NS(u=1,v=2),),nodes={1:(48.,11.),2:(48.,11.001)})
        pp=dict(walking=NS(graph=graph),car=NS(graph=graph))
        # The best initial sample is .5. The next interval sample (.75)
        # has a lower real cost. Preserve all earlier attachments.
        approach=NS(radius_domains={0:((.5,1.),)},immediate_cost=lambda j,f:100.*abs(f-.75))
        p=ToyProblem((source,),((Attachment(0,1.,25.),),),(approach,))
        baseline=p.solve(pp)
        opts=dict(initial_result=baseline,known_lower=0.,max_graph_settled=0,
                  max_samples=1,batch_size=1,max_extra_solves=1,retain_checkpoint=True)
        a=refine_loaded_problem(pp,p,**opts)
        self.assertIsNotNone(a.checkpoint)
        self.assertEqual(a.scanned,1)
        self.assertEqual(a.samples,1)
        self.assertEqual(a.upper_seconds,30.)
        b=refine_loaded_problem(pp,p,**opts,checkpoint=a.checkpoint)
        self.assertEqual(b.scanned,0)
        self.assertEqual(b.samples,1)
        self.assertAlmostEqual(b.upper_seconds,7.5)
        self.assertEqual(b.checkpoint.total_samples,2)
        self.assertEqual({x.fraction for x in b.checkpoint.sampled_problem.target_attachments[0]},
                         {.5,.75,1.})
        self.assertEqual(p.target_attachments[0],(Attachment(0,1.,25.),))
        with self.assertRaises(ValueError):
            refine_loaded_problem(dict(pp),p,**opts,checkpoint=a.checkpoint)
        with self.assertRaises(ValueError):
            refine_loaded_problem(pp,p,**opts,checkpoint=a.checkpoint,allowed_arcs=frozenset())

    def test_paginated_scan_finds_later_parking_segments_even_without_first_samples(self):
        source=NS(mode='car',walking_mps=1.,starts=(Attachment(0,0.),),car_starts=(),car_targets=())
        graph=NS(edges=(NS(u=1,v=2),NS(u=2,v=3),NS(u=3,v=4)),
                 nodes={i:(48.,11.+i*.001) for i in range(1,5)})
        pp=dict(walking=NS(graph=graph),car=NS(graph=graph))
        # The first isolated point is already present, so the first
        # scanned segment creates no interval and performs no solve.
        # The second segment has a better parking position. The third
        # ensures there is still a continuation after that improvement.
        approach=NS(radius_domains={0:((1.,1.),),1:((.5,.9),),2:((.1,.2),)},
                    immediate_cost=lambda j,f:0. if j==1 else 100.)
        p=ToyProblem((source,),((Attachment(0,1.,25.),),),(approach,))
        opts=dict(initial_result=p.solve(pp),known_lower=0.,max_graph_settled=0,
                  max_segments=1,max_intervals=1,max_samples=1,batch_size=1,
                  max_extra_solves=1,retain_checkpoint=True)
        a=refine_loaded_problem(pp,p,**opts)
        self.assertEqual((a.scanned,a.samples,a.solves),(1,0,0))
        self.assertIsNotNone(a.checkpoint)
        self.assertEqual(a.checkpoint.scan_cursor,1)
        b=refine_loaded_problem(pp,p,**opts,checkpoint=a.checkpoint)
        self.assertEqual((b.scanned,b.samples,b.solves),(1,1,1))
        self.assertEqual(b.upper_seconds,5.)
        self.assertEqual(b.checkpoint.scan_cursor,2)
        self.assertTrue(b.checkpoint.pending_intervals)
        c=refine_loaded_problem(pp,p,**opts,checkpoint=b.checkpoint)
        self.assertEqual(c.scanned,0)
        self.assertEqual(c.checkpoint.scan_cursor,2)
        self.assertEqual(c.upper_seconds,5.)
        self.assertEqual(len(c.checkpoint.pending_intervals),1)
        # Continue across the partial interval and into the next page.
        cp=c.checkpoint
        for _ in range(4):
            r=refine_loaded_problem(pp,p,**opts,checkpoint=cp)
            self.assertLessEqual(r.upper_seconds,5.)
            if r.checkpoint is None:break
            cp=r.checkpoint
            if cp.scan_cursor==3:break
        self.assertEqual(cp.scan_cursor,3)

    def test_zero_budget_retains_previous_improved_witness(self):
        source=NS(mode='car',walking_mps=1.,starts=(Attachment(0,0.),),car_starts=(),car_targets=())
        graph=NS(edges=(NS(u=1,v=2),),nodes={1:(48.,11.),2:(48.,11.001)})
        pp=dict(walking=NS(graph=graph),car=NS(graph=graph))
        approach=NS(radius_domains={0:((.5,1.),)},immediate_cost=lambda j,f:0.)
        p=ToyProblem((source,),((Attachment(0,1.,25.),),),(approach,))
        opts=dict(initial_result=p.solve(pp),known_lower=0.,max_graph_settled=0,
                  max_samples=1,batch_size=1,max_extra_solves=1,retain_checkpoint=True)
        a=refine_loaded_problem(pp,p,**opts)
        b=refine_loaded_problem(pp,p,**dict(opts,max_samples=0),checkpoint=a.checkpoint)
        self.assertEqual(a.upper_seconds,5.)
        self.assertEqual(b.upper_seconds,a.upper_seconds)

    def test_real_shared_road_scan_advances_on_same_graph(self):
        from test_car_profile import raw,profiles
        from test_local_snap_recovery import xy
        from tile_test.multimodal_adapters import prepare_local_problem
        points=(xy(-300),xy(-100),xy(100),xy(300))
        pp=profiles(raw(points,[((1,2,3,4),{'maxspeed':'36'})]))
        p=prepare_local_problem(pp,(points[0],points[-1]),('taxi','taxi'),
                                (1.,1.),(5.,5.))
        base=p.solve(pp)
        opts=dict(initial_result=base,known_lower=0.,max_graph_settled=0,
                  max_segments=1,max_intervals=2,max_samples=1,batch_size=1,
                  max_extra_solves=1,retain_checkpoint=True)
        a=refine_loaded_problem(pp,p,**opts)
        self.assertIsNotNone(a.checkpoint)
        self.assertEqual(a.checkpoint.scan_cursor,1)
        self.assertEqual(a.scanned,1)
        b=refine_loaded_problem(pp,p,**opts,checkpoint=a.checkpoint)
        self.assertIsNotNone(b.checkpoint)
        self.assertEqual(b.checkpoint.scan_cursor,2)
        self.assertEqual(b.scanned,1)
        self.assertEqual(a.checkpoint.preferred,b.checkpoint.preferred)
        self.assertLessEqual(b.upper_seconds,a.upper_seconds+1e-8)
        old={k:set(v) for k,v in a.checkpoint.cuts}
        new={k:set(v) for k,v in b.checkpoint.cuts}
        self.assertTrue(all(v<=new[k] for k,v in old.items()))
