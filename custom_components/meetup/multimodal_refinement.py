"""Budgeted continuous candidate refinement on the real loaded road profiles.

The original solver supplies all upper witnesses. The global loaded-domain
lower bound comes from independent relaxations, NOT from the best finite
candidate solve. Per-cell geometry is used only to order/prune extra work.
No coordinator or traffic scheduler state is mutated.
"""
from dataclasses import dataclass, replace
from heapq import heappop, heappush
from itertools import chain, count, islice
from math import inf, isfinite

from .bounds import geometric_lower_seconds
from .cancellation import check_cancelled
from .driving import CAR_CAP_KMH
from .multimodal import Attachment, Layer, Segment, Transfer
from .multimodal_graph_relaxation import RelaxedGraphBound, relaxed_graph_lower
from .multimodal_partition import partition_fractions
from .multimodal_split import SplitTopology, candidate_transfers, canonical_fraction, canonical_key
from .routing import distance, interpolate
from .search import SAFETY_M


# Optional static sampling remains bounded even across many refreshes.
STATIC_REFINEMENT_TOTAL_SAMPLES=32
STATIC_REFINEMENT_TOTAL_SEGMENTS=8192
STATIC_REFINEMENT_TOTAL_INTERVALS=16384


@dataclass(frozen=True,slots=True,eq=False)
class RefinementCheckpoint:
    profiles: object
    original: object
    open_nodes: tuple
    tolerance: float
    road_cap_mps: float | None
    sampled_problem: object
    best_problem: object
    best: object
    cuts: tuple
    heap: tuple
    graph: object
    total_samples: int
    scan_cursor: int = 0
    scan_done: bool = False
    preferred: tuple = ()
    pending_intervals: tuple = ()
    total_intervals: int = 0
    passes: int = 0


@dataclass(frozen=True, slots=True)
class Refinement:
    problem: object
    result: object
    lower_seconds: float
    graph_bound: object
    scanned: int
    samples: int
    solves: int
    pruned: int
    tolerance: float
    reason: str
    checkpoint: RefinementCheckpoint | None = None

    @property
    def upper_seconds(self):return self.result.travel_seconds

    @property
    def gap(self):return max(0.,self.upper_seconds-self.lower_seconds) if self.result.routes else inf

    @property
    def within_tolerance(self):return bool(self.result.routes) and self.gap<=self.tolerance


def _position(profile,a):
    g=profile.graph;e=g.edges[a.edge]
    return interpolate(g.nodes[e.u],g.nodes[e.v],a.fraction)


def _geometry(profiles,problem,road_cap_mps=None):
    if not problem.geometric:return 0.,lambda *args:0.
    car,walk=profiles['car'],profiles['walking']
    road_cap=CAR_CAP_KMH/3.6 if road_cap_mps is None else road_cap_mps
    caps=tuple((s.walking_mps if s.mode=='walking' else max(s.walking_mps,road_cap))*(1.+1e-9) for s in problem.sources)
    roots=[];free=[]
    for origin,s in zip(problem.origins,problem.sources):
        p=car if s.mode=='car' else walk
        roots.append(tuple((_position(p,a),a.seconds) for a in s.starts)+tuple((_position(car,a),a.seconds) for a in s.car_starts))
        vehicle=s.starts if s.mode=='car' else s.car_starts
        free.append(max((distance(origin,_position(car,a))+SAFETY_M for a in vehicle),default=0.))
    points=problem.origins; speeds=caps
    if problem.target_point is not None:points+=(problem.target_point,);speeds+=(0.,);free.append(0.)
    air=max(0.,geometric_lower_seconds(points,speeds,{'gps_free_snap_m':tuple(free)})-SAFETY_M/min(caps))
    def via(a,b,lo,hi,participants):
        mid=interpolate(a,b,(lo+hi)*.5)
        radius=distance(a,b)*(hi-lo)*.5+SAFETY_M
        metres=tuple(min((v*t+max(0.,distance(p,mid)-radius) for p,t in group),default=0.) for v,group in zip(caps,roots))
        if problem.target_point is not None:
            tail=max(0.,distance(mid,problem.target_point)-radius)
            return max(air,min((metres[i]+tail)/caps[i] for i in participants))
        return max(air,min(max(metres[i]/caps[i],*((metres[i]+metres[j])/(caps[i]+caps[j]) for j in range(len(caps)) if j!=i)) for i in participants))
    return air,via


def refine_loaded_problem(profiles,problem,*,overlay=None,allowed_arcs=None,stop_ranges=None,
                          open_nodes=(),tolerance=0.,max_segments=2048,max_intervals=4096,
                          max_samples=16,batch_size=4,max_graph_settled=20000,cancel=None,
                          initial_result=None,known_lower=None,incumbent_seconds=inf,
                          road_cap_mps=None,max_extra_solves=None,checkpoint=None,retain_checkpoint=False):
    """Return a real finite witness and safe loaded continuous-domain gap.

    A caller may reuse an already verified initial_result from the
    identical graph, problem, overlay and stop/arc model. Subsequent
    traffic-target augmentation only adds attachments. known_lower and
    road_cap_mps are caller-proven bounds for this same loaded model;
    incumbent_seconds is a verified upper from any comparable branch.
    It guides optional work only, never substitutes for this branch's
    actual route. max_extra_solves limits calls beyond the initial solve.
    A bounded scan of shared segments and mapped zone parking intervals
    generates bisection candidates; the existing solver verifies each
    batch in the exact directed/traffic model. The best feasible witness
    is kept even if adding cuts causes numerical or tie differences.
    Unscanned, rejected and unrefined cells are still covered by the
    independent graph/geometric lower bound. No claim is made that the
    scan enumerates all continuous templates or necessarily closes a gap.
    """
    if not isfinite(tolerance) or tolerance<0 or any(type(v) is not int or v<0 for v in (max_segments,max_intervals,max_samples,max_graph_settled)) or type(batch_size) is not int or batch_size<1:
        raise ValueError('Invalid refinement budget')
    if (known_lower is not None and (not isfinite(known_lower) or known_lower<0)) or not (incumbent_seconds>=0) or (road_cap_mps is not None and (not isfinite(road_cap_mps) or road_cap_mps<0)) or (max_extra_solves is not None and (type(max_extra_solves) is not int or max_extra_solves<0)):
        raise ValueError('Invalid refinement proof or solve budget')
    check_cancelled(cancel)
    original=problem
    open_nodes=tuple(open_nodes)
    if retain_checkpoint or checkpoint is not None:
        if overlay is not None or allowed_arcs is not None or stop_ranges is not None:
            raise ValueError('Continuous checkpoint is static-only')
    if retain_checkpoint:max_samples=min(max_samples,STATIC_REFINEMENT_TOTAL_SAMPLES)
    if checkpoint is not None:
        if (not retain_checkpoint or checkpoint.profiles is not profiles
                or checkpoint.original is not original or checkpoint.open_nodes!=open_nodes
                or checkpoint.tolerance!=tolerance or checkpoint.road_cap_mps!=road_cap_mps):
            raise ValueError('Continuous checkpoint generation changed')
        max_samples=min(max_samples,STATIC_REFINEMENT_TOTAL_SAMPLES-checkpoint.total_samples)
    # This fast path avoids even building candidate cuts or running a
    # second Dijkstra when the caller's independent floor already suffices.
    if initial_result is not None and initial_result.routes:
        retained=checkpoint.best if checkpoint is not None else initial_result
        retained_problem=checkpoint.best_problem if checkpoint is not None else problem
        upper=retained.travel_seconds
        lower=0. if known_lower is None else known_lower
        if lower>upper+1e-6:raise ValueError('Continuous lower bound exceeds initial witness')
        threshold=min(upper,incumbent_seconds)
        if lower>=threshold-tolerance or max_extra_solves==0 or not max_samples or not max_segments or not max_intervals:
            return Refinement(retained_problem,retained,min(upper,lower),
                RelaxedGraphBound(0.,0,False,'external_bound'),0,0,0,0,tolerance,
                'lower_within_tolerance' if lower>=threshold-tolerance else 'work_limit')
    allowed_arcs=None if allowed_arcs is None else frozenset(allowed_arcs)
    stop_ranges=None if stop_ranges is None else {j:tuple(rows) for j,rows in stop_ranges.items()}
    if checkpoint is None:
        problem=problem.with_traffic_targets((overlay,),stop_ranges,cancel=cancel)
        cuts={key:set(fs) for key,fs in candidate_transfers(profiles,problem.sources,target_attachments=problem.target_attachments,
                                        overlays=(overlay,),stop_ranges=(stop_ranges,),cancel=cancel).items()}
    else:
        problem=checkpoint.sampled_problem
        cuts={key:set(fs) for key,fs in checkpoint.cuts}
    taxi=any(s.mode=='taxi' for s in problem.sources)
    def solve(p):
        kwargs=dict(overlay=overlay,allowed_arcs=allowed_arcs,stop_ranges=stop_ranges,open_nodes=open_nodes,cancel=cancel)
        if not taxi:return p.solve(profiles,**kwargs)
        return SplitTopology(profiles,{k:tuple(sorted(v)) for k,v in cuts.items() if v},cancel=cancel).solve(
            p.sources,target_point=p.target_point,target_attachments=p.target_attachments,geometric=p.geometric,**kwargs)
    if checkpoint is None:
        best_problem=problem;best=solve(problem) if initial_result is None else initial_result
        solves=int(initial_result is None)
        graph=relaxed_graph_lower(profiles,problem,max_settled=max_graph_settled,cancel=cancel)
    else:
        best_problem,best,graph=checkpoint.best_problem,checkpoint.best,checkpoint.graph
        solves=0
    initial_solves=solves
    air,via=_geometry(profiles,problem,road_cap_mps)
    lower=max(graph.lower_seconds,air,known_lower if known_lower is not None else 0.)
    scanned=samples=pruned=0
    heap=list(checkpoint.heap) if checkpoint is not None else []
    serial=count(1+max((row[1] for row in heap),default=-1))
    prior_samples=checkpoint.total_samples if checkpoint is not None else 0
    scan_cursor=checkpoint.scan_cursor if checkpoint is not None else 0
    scan_done=checkpoint.scan_done if checkpoint is not None else False
    preferred=checkpoint.preferred if checkpoint is not None else ()
    pending_intervals=checkpoint.pending_intervals if checkpoint is not None else ()
    prior_intervals=checkpoint.total_intervals if checkpoint is not None else 0
    passes=checkpoint.passes if checkpoint is not None else 0
    intervals=0
    def scan_pending():
        return (not scan_done and (bool(pending_intervals) or scan_cursor<STATIC_REFINEMENT_TOTAL_SEGMENTS)
                and prior_intervals+intervals<STATIC_REFINEMENT_TOTAL_INTERVALS)
    def threshold():return min(best.travel_seconds if best.routes else inf,incumbent_seconds)
    def can_prune(bound):return isfinite(threshold()) and bound>=threshold()-tolerance
    def finish(reason):
        if best.routes and lower>best.travel_seconds+1e-6:raise ValueError('Continuous lower bound exceeds feasible route')
        saved=None
        if (retain_checkpoint and reason=='continuous_unresolved' and (heap or scan_pending())
                and (samples or scanned or intervals)
                and prior_samples+samples<STATIC_REFINEMENT_TOTAL_SAMPLES):
            saved=RefinementCheckpoint(profiles,original,open_nodes,tolerance,road_cap_mps,
                problem,best_problem,best,tuple((k,tuple(sorted(v))) for k,v in cuts.items()),
                tuple(heap),graph,prior_samples+samples,scan_cursor,scan_done,
                preferred,pending_intervals,prior_intervals+intervals,passes+1)
        return Refinement(best_problem,best,min(lower,best.travel_seconds) if best.routes else lower,
                          graph,scanned,samples,solves,pruned,tolerance,reason,saved)
    def done():return can_prune(lower)
    if done():return finish('lower_within_tolerance')
    if not max_samples or not max_segments or not max_intervals or max_extra_solves==0:return finish('work_limit')
    walk,car=profiles['walking'],profiles['car']
    everyone=tuple(range(len(problem.sources)))
    walk_segments=vars(walk).get('meeting_segments',{})
    car_segments=vars(car).get('meeting_segments',{})
    # (kind,key,source,a,b) keeps the original physical identity. No free
    # connection is ever inserted between unrelated nearby coordinates.
    def add(kind,key,source,a,b,lo,hi):
        nonlocal pruned
        if hi<lo or (hi==lo and kind!='parking'):return
        bound=max(lower,via(a,b,lo,hi,everyone if kind=='shared' else (source,)))
        if can_prune(bound):pruned+=1;return
        heappush(heap,(bound,next(serial),kind,key,source,a,b,lo,hi))
    # Freeze route-prioritized segment order for this generation. Later
    # improvements change the witness, never the meaning of the cursor.
    if checkpoint is None and taxi:
        route_keys={}
        for route in best.routes:
            for n,step in enumerate(getattr(route,'steps',())):
                if n&255==0:check_cancelled(cancel)
                if isinstance(step,Transfer):key=canonical_key(car.graph.edges[step.car_edge])
                elif isinstance(step,Segment):
                    p=car if step.layer==Layer.DRIVE else walk
                    key=canonical_key(p.graph.edges[step.edge])
                else:continue
                if key in walk_segments and key in car_segments:route_keys[key]=None
                if len(route_keys)>=max_segments:break
            if len(route_keys)>=max_segments:break
        preferred=tuple(route_keys)
    preferred_set=set(preferred)

    def segments():
        # Parking first, then route segments, then the remaining loaded
        # walking segments in immutable profile order. No regional index.
        if original.target_point is not None:
            for i,approach in enumerate(original.target_approaches):
                if approach is not None and original.sources[i].mode in ('car','taxi'):
                    for j in approach.radius_domains:yield 'parking',j,i
        if taxi:
            for key in chain(preferred,(k for k in walk_segments if k not in preferred_set)):
                yield 'shared',key,None

    known_parking={}
    def segment_intervals(kind,key,i):
        if kind=='parking':
            source=problem.sources[i];approach=problem.target_approaches[i]
            if i not in known_parking:
                existing=problem.target_attachments[i] if source.mode=='car' else source.car_targets
                by_edge={}
                for n,v in enumerate(existing):
                    if n&255==0:check_cancelled(cancel)
                    by_edge.setdefault(v.edge,set()).add(v.fraction)
                known_parking[i]=by_edge
            known=known_parking[i].get(key,())
            e=car.graph.edges[key]
            a,b=car.graph.nodes[e.u],car.graph.nodes[e.v]
            for lo,hi in approach.radius_domains[key]:
                fs=tuple(sorted({lo,hi,*(f for f in known if lo<f<hi)}))
                for f in (lo,hi) if lo!=hi else (lo,):
                    if f not in known:yield kind,key,i,a,b,f,f
                for l,r in zip(fs,fs[1:]):yield kind,key,i,a,b,l,r
        else:
            u,v=key
            if u<0 or v<0 or key not in car_segments or walk.graph.nodes[u]!=car.graph.nodes[u] or walk.graph.nodes[v]!=car.graph.nodes[v]:return
            fs=partition_fractions(cuts.get(key,()))
            for lo,hi in zip(fs,fs[1:]):
                yield kind,key,i,walk.graph.nodes[u],walk.graph.nodes[v],lo,hi

    if not scan_done:
        # Resume at the next descriptor without repeating geometric scans.
        # A partially consumed segment keeps its frozen interval suffix;
        # newly sampled cuts cannot shift that suffix's cursor.
        stream=islice(segments(),scan_cursor,None)
        segment_limit=max_segments if not retain_checkpoint else min(max_segments,max(0,STATIC_REFINEMENT_TOTAL_SEGMENTS-scan_cursor))
        interval_limit=max_intervals if not retain_checkpoint else min(max_intervals,max(0,STATIC_REFINEMENT_TOTAL_INTERVALS-prior_intervals))
        while intervals<interval_limit:
            if pending_intervals:
                take=min(len(pending_intervals),interval_limit-intervals)
                for args in pending_intervals[:take]:
                    add(*args);intervals+=1
                pending_intervals=pending_intervals[take:]
                continue
            if scanned>=segment_limit:break
            if scanned&127==0:check_cancelled(cancel)
            entry=next(stream,None)
            if entry is None:
                scan_done=True;break
            scanned+=1;scan_cursor+=1
            pending_intervals=tuple(segment_intervals(*entry))
    def add_target(p,i,j,f):
        approach=p.target_approaches[i];source=p.sources[i]
        d=approach.immediate_cost(j,f)
        if not isfinite(d):return p
        a=Attachment(j,f,d/source.walking_mps,Layer.DRIVE if source.mode=='taxi' else None,True)
        if source.mode=='car':
            targets=list(p.target_attachments)
            if any((v.edge,v.fraction)==(j,f) for v in targets[i]):return p
            targets[i]=targets[i]+(a,)
            return replace(p,target_attachments=tuple(targets))
        if any((v.edge,v.fraction)==(j,f) for v in source.car_targets):return p
        sources=list(p.sources);sources[i]=replace(source,car_targets=source.car_targets+(a,))
        # A new mapped target on a shared segment is also a finite cut.
        e=car.graph.edges[j];key=canonical_key(e);u,v=key
        if u>=0 and v>=0 and key in walk_segments and key in car_segments and walk.graph.nodes[u]==car.graph.nodes[u] and walk.graph.nodes[v]==car.graph.nodes[v]:
            x=canonical_fraction(e,f)
            if 0.<x<1. and 0.<1.-x<1.:cuts.setdefault(key,set()).add(x)
        return replace(p,sources=tuple(sources))
    while heap and samples<max_samples and not done() and (max_extra_solves is None or solves-initial_solves<max_extra_solves):
        check_cancelled(cancel);changed=False;batch=0
        while heap and samples<max_samples and batch<batch_size:
            bound,_,kind,key,i,a,b,lo,hi=heappop(heap)
            if can_prune(bound):pruned+=1;continue
            mid=(lo+hi)*.5
            if lo!=hi and not lo<mid<hi:continue
            if kind=='shared' and not 0.<1.-mid<1.:continue
            samples+=1;batch+=1
            if kind=='shared':
                fs=cuts.setdefault(key,set())
                if mid not in fs:fs.add(mid);changed=True
            else:
                updated=add_target(problem,i,key,mid)
                if updated is not problem:problem=updated;changed=True
            if lo<mid<hi:
                add(kind,key,i,a,b,lo,mid);add(kind,key,i,a,b,mid,hi)
        if changed:
            result=solve(problem);solves+=1
            if result.routes and (not best.routes or result.travel_seconds<best.travel_seconds):best_problem,best=problem,result
    return finish('lower_within_tolerance' if done() else 'continuous_unresolved')
