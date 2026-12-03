"""Coordinator adapter for the layered taxi model.

Legacy Walking and strict Car-only dispatch remain untouched. This module
owns no OSM tiles or traffic client; it consumes the coordinator's current
maintenance-locked graph and pinned Run.
"""
from dataclasses import dataclass,replace
from functools import partial
from math import inf,isfinite
import time

from .bounds import geometric_lower_seconds
from .cancellation import check_cancelled,SearchSuperseded
from .const import DEFAULT_SPEED
from .driving import CostOverlay
from .multimodal_recovery import joint_gps_frontier
from .multimodal_joint_recovery import RecoveryGeometryCache
from .multimodal import Layer,Segment,Transfer,_Costs
from .multimodal_adapters import route_features,geographic_proof,_projection
from .multimodal_global import (plan_joint_domains,refine_joint_domains,compact_static_boundaries,
                                compact_static_ledger,traffic_window,restore_traffic_window)
from .multimodal_domain_bounds import continuous_domain_bounds
from .multimodal_proof import proof_metadata
from .multimodal_joint_refinement import Candidate as RefinementCandidate,refine_candidates
from .routing import distance,interpolate,SnapError
from .search import SAFETY_M
from .traffic.lazy import Run
from .traffic.matching import Matcher
from .traffic.multimodal import path_metadata,needed,nominal_uses_missing_traffic
from .traffic.scenario import capture_scenario_traffic
from .uncertainty import empty_estimate


@dataclass(frozen=True,slots=True)
class Inputs:
    points: tuple
    modes: tuple
    foot: tuple
    caps: tuple
    accuracy: tuple
    normal: tuple
    expanded: tuple
    car_expanded: tuple
    mobile: tuple
    anchor: int | None
    traffic: frozenset

    @property
    def order(self):
        return self.mobile+(() if self.anchor is None else (self.anchor,))

    @property
    def target(self):
        return None if self.anchor is None else self.points[self.anchor]

    def ordered(self,values):
        return tuple(values[i] for i in self.order)

    def mobile_values(self,values):
        return tuple(values[i] for i in self.mobile)

    def expand(self,values,default):
        out=[default() if callable(default) else default for _ in self.points]
        for i,v in zip(self.mobile,values):out[i]=v
        return out

    def reorder_candidates(self,candidates):
        from dataclasses import replace
        return tuple(replace(c,clearance_m=self.ordered(c.clearance_m),
                             source_lower_seconds=self.ordered(c.source_lower_seconds) if c.source_lower_seconds else ())
                     for c in candidates)


def inputs(coordinator,points,accuracy=None):
    points=tuple(map(tuple,points));context=getattr(coordinator,'_routing_context',None)
    members=context[0].members if context else tuple((i,) for i in range(len(points)))
    modes=tuple('taxi' if m=='car' and coordinator.physical_mixed_routing()[g[0]] else m
                for m,g in zip(coordinator.active_modes(),members))
    caps=tuple(coordinator.routing_speeds(points))
    foot=tuple((coordinator.settings.get(f'speed_{g[0]+1}') or DEFAULT_SPEED)/3.6 for g in members)
    accuracy=tuple(accuracy if accuracy is not None else context[0].accuracy if context else
                   getattr(coordinator,'gps_accuracy',None) or (0.,)*len(points))
    anchor=modes.index('stationary') if 'stationary' in modes else None
    mobile=tuple(i for i,m in enumerate(modes) if m!='stationary' and
                 (anchor is None or points[i]!=points[anchor]))
    normal=tuple(float(coordinator.settings['max_snap']) for _ in points)
    cap=float(coordinator.settings.get('car_gps_recovery_m',500))
    target=float(coordinator.settings.get('car_target_recovery_m',500))
    expanded=tuple(max(r,target) if m=='stationary' else
                   r+cap if m=='car' else r+min(cap,max(0.,float(accuracy[i] or 0.))) if m=='taxi' else r
                   for i,(r,m) in enumerate(zip(normal,modes)))
    active=coordinator.active_traffic()
    traffic=frozenset(j for j,i in enumerate(mobile) if i in active)
    car_expanded=tuple(r+cap if m in ('car','taxi') else r for m,r in zip(modes,normal))
    return Inputs(points,modes,foot,caps,accuracy,normal,expanded,car_expanded,mobile,anchor,traffic)


def _uses_traffic(problem,result):
    return any(s.traffic and (s.mode=='car' or r.start.layer==Layer.DRIVE or r.car_stop is not None or
                            any(isinstance(v,Transfer) or v.layer==Layer.DRIVE for v in r.steps))
               for s,r in zip(problem.sources,result.routes))


def traffic_independent_witness(branch):
    """Use only routes already proved feasible in the lifted domain.

    Walking-to-Taxi keeps the same roots, targets and route layers.
    Car-to-Taxi changes the root layer, so a raw Car reference witness
    cannot be republished as Taxi without explicit translation.
    """
    outcome=branch.lifted;reference=branch.reference
    candidates=[outcome.result]
    if not any(m=='car' and s.mode=='taxi' for m,s in zip(branch.reference_modes,outcome.problem.sources)):
        candidates.append(reference.result)
    return min((r for r in candidates if r.routes and not _uses_traffic(outcome.problem,r)),
               key=lambda r:r.travel_seconds,default=None)


def displaced_taxi_root(profiles,problem,result):
    """Distinguish a vehicle-position assumption from actual paid access.

    A route can be a valid conditional upper bound while the starting
    vehicle hypothesis is not evidence that the tracker is on that road.
    The tolerance here is numerical only, not a free walking radius.
    """
    return any(s.mode=='taxi' and r.start.layer==Layer.DRIVE
        and distance(p,_projection(profiles['car'],r.start))>.01
        for s,r,p in zip(problem.sources,result.routes,problem.origins))


def physical_access_upper(profiles,candidates):
    return min((r.travel_seconds for p,r in candidates if r.routes
                and not displaced_taxi_root(profiles,p,r)),default=None)


def pack(profiles,inp,outcome,result,overlay=None,*,cancel=None):
    """Translate a local route witness to the existing HA result contract."""
    problem=outcome.problem
    rows=[]
    for i,(source,route,origin) in enumerate(zip(problem.sources,result.routes,problem.origins)):
        check_cancelled(cancel)
        direct_car=source.mode=='car' or route.start.layer==Layer.DRIVE
        profile=profiles['car' if source.mode=='car' else 'walking']
        start=_projection(profiles['car'] if direct_car else profile,route.start)
        car_terminal=source.mode=='car' or (route.target is not None and route.target.layer==Layer.DRIVE)
        target=None if route.target is None else _projection(profiles['car'] if car_terminal else profile,route.target)
        approach=problem.target_approaches[i] if problem.target_approaches else None
        start_m=distance(origin,start);end_m=0. if target is None else (route.target.seconds*source.walking_mps if approach is not None and car_terminal else distance(target,result.point))
        access=route.start.seconds;egress=0. if route.target is None else route.target.seconds
        travelled=(0. if direct_car else start_m)+end_m
        drive=0.;car_start=start if direct_car else None
        car_target=target if car_terminal else None
        if route.car_stop is not None and target is None:
            j,f=route.car_stop;e=profiles['car'].graph.edges[j]
            car_target=interpolate(profiles['car'].graph.nodes[e.u],profiles['car'].graph.nodes[e.v],f)
        car_steps=[];evidence=[]
        costs=_Costs(profiles,source,overlay,None,None)
        if direct_car:evidence.append((route.start.edge,route.start.fraction))
        if route.car_stop is not None:evidence.append(route.car_stop)
        for step in route.steps:
            if isinstance(step,Transfer):
                e=profiles['car'].graph.edges[step.car_edge]
                pos=interpolate(profiles['car'].graph.nodes[e.u],profiles['car'].graph.nodes[e.v],step.fraction)
                evidence.append((step.car_edge,step.fraction))
                if step.after==Layer.DRIVE:
                    car_start=pos;access+=step.seconds
                else:car_target=pos
                continue
            pp=costs.profile(step.layer)
            edge=pp.graph.edges[step.edge]
            length=edge.length*abs(step.end-step.start);travelled+=length
            if step.layer==Layer.DRIVE:
                arc=pp.arc_by_key[step.edge,step.forward]
                drive+=costs.partial(step.layer,arc,step.start,step.end)
                car_steps.append((step.edge,step.forward,step.start,step.end))
            elif step.layer==Layer.WALK_ACCESS:access+=length/source.walking_mps
            else:egress+=length/source.walking_mps
        rows.append(dict(seconds=route.seconds,metres=travelled,offset=start_m,
                         target_offset=end_m,access=access,egress=egress,drive=drive,
                         start=car_start,target=car_target,paths=car_steps,evidence=evidence,
                         gps_correction=start_m if direct_car else 0.,
                         hypothesis='strict_vehicle_position' if direct_car else 'physical_access',
                         geometry=route_features(profiles,source,route,origin,result.point,zone_approach=approach,cancel=cancel)))
    def values(key,default=0.):return inp.expand([r[key] for r in rows],default)
    offsets=values('offset')
    if inp.anchor is not None:offsets[inp.anchor]=max((r['target_offset'] for r in rows),default=0.)
    radii=list(inp.normal)
    for i,r in zip(inp.order,outcome.radii):radii[i]=r
    free=[r if m in ('car','taxi') else 0. for m,r in zip(inp.modes,radii)]
    evidence=values('evidence',list)
    data=dict(latitude=result.point[0],longitude=result.point[1],
              travel_seconds=result.travel_seconds,individual_seconds=values('seconds'),
              distance_m=max(values('metres')),individual_m=values('metres'),snap_m=offsets,
              route_geometry=values('geometry',list),route_paths=values('paths',list),
              traffic_snap_positions=evidence,traffic_snap_edges=[sorted({j for j,_ in v}) for v in evidence],
              snap_domain_m=radii,gps_free_snap_m=free,
              car_start_snap=values('start',None),car_target_snap=values('target',None),
              car_start_walk_seconds=[v if m in ('car','taxi') else 0. for m,v in zip(inp.modes,values('access'))],
              car_target_walk_seconds=[v if m in ('car','taxi') else 0. for m,v in zip(inp.modes,values('egress'))],
              car_drive_seconds=values('drive'),car_start_snap_correction_seconds=[0.]*len(inp.points),
              car_start_walk_enabled=[m=='taxi' and v>0. for m,v in zip(inp.modes,values('access'))],
              car_connector_speed_kmh=[v*3.6 if m in ('car','taxi') else None for m,v in zip(inp.modes,inp.foot)],
              snap_strategy='time_optimized',snap_recovery_stage=outcome.stage,
              snap_recovery_expanded=outcome.stage==5,walking_snap_recovered=bool(outcome.recovered),
              walking_snap_network_pending=outcome.pending,gps_snap_frontier_keys=outcome.frontier,
              settled=result.settled,meeting_candidate_model='layered_shared_segments',
              snap_connector_model='mapped_obstacle_filtered_network_walk',
              multimodal_model='walk_access_drive_walk_egress',
              multimodal_position_hypothesis=values('hypothesis','stationary'),
              multimodal_assumed_gps_correction_m=values('gps_correction'),
              multimodal_position_assumption_uncertain=displaced_taxi_root(profiles,problem,result),
              multimodal_proof_scope='finite_transfer_osm_snapshot')
    # The current alternative/expanded GPS policy has not established
    # invariance under every possible future map or traffic change.
    data['snap_recovery_uncertain']=bool(outcome.recovered or outcome.pending or any(
        offsets[i]>inp.normal[i]+1e-6 for i in inp.mobile))
    return data


def defer_layered_map(*,static_ready,full_snap_coverage,recovery_pending,recovered,
                      reason,outside,local_lower,incumbent,tolerance):
    """Prioritize unresolved local evidence without masking a cheaper frontier."""
    if not full_snap_coverage or recovery_pending or reason=='osm_first':return False
    if recovered:
        # The conditional recovery domain cannot establish an exact global
        # certificate merely by enlarging an already covered snap radius.
        return True
    if not static_ready:return False
    if reason in ('no_api_key','auth_disabled','http_401','http_403','cache_only','ledger_error'):
        return True
    if incumbent is not None and outside>=incumbent-tolerance:return True
    if local_lower is None:
        # Even the optimistic model found no route: an open map frontier
        # can matter, despite an excellent prior static route.
        return not isfinite(outside)
    if outside<local_lower-tolerance:return False
    if incumbent is None:return True
    return incumbent-local_lower>tolerance


# Bound the number of new full solves on a regional graph. Edge count
# is a work proxy, not a reason to stop the recovery ledger progressing.
RESUME_BATCH_EDGE_WORK=200_000

def static_resume_allowed(profiles,inp,clean,defer_wide):
    return not inp.traffic and clean and not defer_wide


def static_resume_batch(profiles):
    edges=sum(len(profiles[k].graph.edges) for k in ('walking','car'))
    return max(1,min(5,RESUME_BATCH_EDGE_WORK//max(1,edges)))


def initial_recovery_batch(profiles,*,resumable):
    """Retain the native and two pure reference opportunities on cold start.

    Additional mixed configurations can wait on large graphs only when
    the current ledger is eligible for exact continuation. A short-lived
    non-resumable graph still uses the original initial search budget.
    """
    return max(3,static_resume_batch(profiles)) if resumable else 5


def recovery_can_continue(plan,tolerance,*,traffic=False):
    if not plan.deferred or plan.resume_token is None:return False
    # Static travel times cannot close a dynamic search gap.
    if traffic or plan.best is None:return True
    upper=plan.best.lifted.result.travel_seconds
    extra=plan.static_refinement
    if extra is not None and extra.improved:
        upper=min(upper,extra.chosen.result.travel_seconds)
    bounds=plan.continuous_bounds
    # Loaded bounds cannot certify geographic completeness, but can make
    # additional static work on this exact loaded model unnecessary.
    return bounds is None or bounds.loaded_seconds>upper+1e-6 or upper-bounds.loaded_seconds>tolerance


def static_refinement_can_continue(plan,tolerance):
    """Unvisited retained branches, not a continuous completeness claim."""
    if plan.best is None or plan.continuous_bounds is None:return False
    extra=plan.static_refinement
    if extra is not None and extra.reason in ('edge_budget','bound_unavailable','loaded_within_tolerance'):
        return False
    upper=plan.best.lifted.result.travel_seconds
    if extra is not None and extra.chosen is not None:
        upper=min(upper,extra.chosen.result.travel_seconds)
    if plan.continuous_bounds.loaded_seconds>upper+1e-6 or upper-plan.continuous_bounds.loaded_seconds<=tolerance:
        return False
    visited=set(extra.visited_modes) if extra is not None else set()
    checkpoints=dict(extra.checkpoints) if extra is not None else {}
    return any(b.feasible and b.lifted is not None and (b.reference_modes not in visited
               or (b.reference_modes in checkpoints and checkpoints[b.reference_modes].original is b.lifted.problem))
               for b in plan.branches)


def best_independent(plan):
    return min(((b,w) for b in plan.branches if b.feasible and b.lifted is not None
                if (w:=traffic_independent_witness(b)) is not None),
               key=lambda row:row[1].travel_seconds,default=None)


def reference_modes_for_traffic(modes):
    return tuple(tuple(m if m!='taxi' else replacement for m in modes)
                 for replacement in ('car','walking'))


def protected_traffic_modes(plan,modes,safe,previous_winner):
    """The actual current reference witnesses, not last refresh's list."""
    required=reference_modes_for_traffic(modes)
    if safe is not None:required+=(safe[0].reference_modes,)
    if previous_winner is not None:required+=(previous_winner,)
    feasible={b.reference_modes for b in plan.branches if b.feasible}
    return tuple(dict.fromkeys(m for m in required if m in feasible))


def select_traffic_window(plan,modes,safe,old_window,cursor,winner,advance,preferred=None):
    protected=protected_traffic_modes(plan,modes,safe,winner)
    feasible={b.reference_modes for b in plan.branches if b.feasible}
    # A resumed static batch can discover a new independent witness
    # after this refresh consumed its rotation budget. Never keep a stale
    # window that omits an available pure reference or that better witness.
    if (advance or not old_window or not set(protected)<=set(old_window)
            or not set(old_window)<=feasible):
        return traffic_window(plan,cursor=cursor,protected=protected,preferred=preferred)
    return old_window,cursor


def compact_traffic_baseline(plan,modes,*,winner=None):
    # The best independent witness must never disappear when a faster
    # (but traffic-dependent) static candidate takes its place.
    safe=best_independent(plan)
    protected=reference_modes_for_traffic(modes)+(() if safe is None else (safe[0].reference_modes,))
    if winner is not None:protected+=(winner,)
    return compact_static_ledger(compact_static_boundaries(plan),protected=protected)


def retain_traffic_baseline(plan,temporary,modes,winner):
    """Promote an archived winning STATIC row into the existing budget.

    The temporary plan must be a replay of this exact generation. Never
    retain a dynamic problem, overlay, result or Run here. Keep the
    static best, independent witness and pure reference rows protected
    as before; the traffic winner takes one of the same five slots.
    """
    if (plan.resume_token is None or temporary.resume_token is not plan.resume_token
            or temporary.resume_profiles is not plan.resume_profiles
            or temporary.resume_inputs!=plan.resume_inputs):
        raise ValueError('Traffic baseline promotion generation changed')
    old=next((b for b in plan.branches if b.reference_modes==winner),None)
    if old is None or not old.feasible:raise ValueError('Missing traffic winner baseline')
    if old.lifted is not None:return plan
    restored=next((b for b in temporary.branches if b.reference_modes==winner),None)
    if (restored is None or not restored.feasible or restored.lifted is None
            or restored.reference.domain!=old.reference.domain
            or abs(restored.lifted.result.travel_seconds-old.finite_seconds)>1e-6):
        raise ValueError('Invalid restored traffic winner baseline')
    promoted=replace(plan,branches=tuple(restored if b is old else b for b in plan.branches))
    return compact_traffic_baseline(promoted,modes,winner=winner)


def retain_static_witness(previous,current):
    """Keep the faster sampled witness, with current-batch accounting."""
    if previous is None or not previous.improved or current is None or current.initial is None:
        return current
    if previous.chosen.result.travel_seconds<current.chosen.result.travel_seconds:
        return replace(current,chosen=previous.chosen)
    return current


def traffic_sample_key(plan,run,client,settings):
    """Fingerprint a pinned cost generation without retaining tile payloads.

    Tile.token identifies immutable observation data (also through TTL
    limiting). Expiry is included conservatively: renewal, removal,
    replacement or added evidence invalidates the sampled witness.
    Run.pin is responsible for freshness at the start of each refresh.
    A non-resumable graph or an unknown tile identity cannot authorize
    reuse. Matching strategy and zoom are part of the cost model.
    """
    if plan.resume_token is None:return None
    entries=[]
    for key,tile in run.snapshot.items():
        token=getattr(tile,'token',None)
        if token is None:return None
        entries.append((key,token,tile.expires))
    return (plan.resume_token,client,settings.get('traffic_strategy','hybrid'),
            settings.get('traffic_zoom',13),frozenset(entries))


TRAFFIC_ROUND_RETRY_SECONDS=60.


@dataclass(frozen=True,slots=True)
class TrafficRound:
    key: tuple
    seen: frozenset
    retry: frozenset
    complete: bool
    retry_at: float | None = None


def traffic_round_key(plan,run,client,settings,cache_only):
    key=traffic_sample_key(plan,run,client,settings)
    return None if key is None else (key,bool(cache_only))


def active_traffic_round(previous,key,now):
    if (previous is None or key is None or previous.key!=key or
            (previous.retry_at is not None and now>=previous.retry_at)):
        return None
    return previous


def advance_traffic_round(previous,key,plan,comparison,now):
    """Track comparisons, not proof, on one immutable traffic generation.

    The final snapshot is the only one that counts. A changed snapshot
    discards all old progress; newly evaluated static rows enlarge the
    required set. Missing or deferred evidence is retried later, not
    silently treated as a certified exclusion. A verified winner is
    required before a completed round can suppress repeated local work.
    """
    if key is None:return None
    previous=active_traffic_round(previous,key,now)
    seen=set() if previous is None else set(previous.seen)
    retry=set() if previous is None else set(previous.retry)
    floors=dict(getattr(plan,'floors',()))
    incumbent=(comparison.chosen.result.travel_seconds
               if comparison.chosen is not None and comparison.chosen.verified
               and getattr(comparison.chosen,'result',None) is not None else inf)
    for row in comparison.evaluated:
        mode=row.branch.reference_modes
        seen.add(mode)
        excluded=isfinite(incumbent) and floors.get(mode,0.)>=incumbent
        if not excluded and (not row.verified or row.traffic.reason not in (
                'local_within_tolerance','no_relevant_car_evidence')):
            retry.add(mode)
        else:retry.discard(mode)
    feasible={b.reference_modes for b in plan.branches if b.feasible}
    seen.intersection_update(feasible);retry.intersection_update(feasible)
    complete=bool(not plan.deferred and feasible and feasible<=seen
                  and comparison.chosen is not None and comparison.chosen.verified)
    # A cache-only round must not authorize new network work. The
    # permission change itself invalidates its comparison key.
    retry_at=None
    if complete and retry and not key[1]:
        retry_at=(previous.retry_at if previous is not None and previous.complete
                  and previous.retry_at is not None else now+TRAFFIC_ROUND_RETRY_SECONDS)
    return TrafficRound(key,frozenset(seen),frozenset(retry),complete,retry_at)


def completed_traffic_round_needs_refresh(state,plan,run,client,settings,now):
    if state is None or not state.complete or run is None or client is None:return False
    key=traffic_round_key(plan,run,client,settings,False)
    return active_traffic_round(state,key,now) is None


def remember_traffic_sample(key,refinement):
    # Store only one verified improved problem/result, not the old traffic
    # row, overlay, snapshot, Run, or branch's complete baseline result.
    if key is None or refinement is None or not refinement.improved:return None
    c=refinement.chosen
    return (key,c.branch.reference_modes,c.problem,c.result)


def retain_traffic_sample(old,key,current,candidates):
    """Reuse a sampled witness only on the exact current pinned model.

    Its branch must have been freshly evaluated and verified in this
    window. Rebind the old problem/result to that CURRENT row, including
    current observations, overlay, stop permissions and expiry metadata.
    Preserve the current batch's work counters and baseline.
    """
    if (old is None or key is None or old[0]!=key or current is None
            or current.initial is None or current.chosen is None):
        return current
    _,mode,problem,result=old
    if not result.routes or result.travel_seconds>=current.chosen.result.travel_seconds:
        return current
    row=next((c for c in candidates if c.branch.reference_modes==mode),None)
    if row is None:return current
    return replace(current,chosen=replace(row,problem=problem,result=result))


def faster_nominal_row(comparison,seconds,eligible):
    """Select an estimated route separately from the verified incumbent."""
    if comparison is None:return None
    return min((row for row in comparison.evaluated
                if row.traffic.nominal is not None and row.traffic.nominal.routes
                and row.traffic.nominal.travel_seconds<seconds-1e-7 and eligible(row)),
               key=lambda row:row.traffic.nominal.travel_seconds,default=None)


def previous_point_candidate(profiles,problem,modes,point,limit,*,overlay=None,
                             allowed=None,stops=None,cancel=None):
    """One exact-terminal recheck using the current legal cost model."""
    from .multimodal_uncertainty import exact_targets,at_exact_point
    if not isfinite(limit):return None
    targets=exact_targets(profiles,modes,point,require_unique=True)
    if not all(targets):return None
    fixed=at_exact_point(problem,point,targets)
    route=fixed.solve(profiles,overlay=overlay,allowed_arcs=allowed,
                      stop_ranges=stops,cancel=cancel)
    if (not route.routes or route.travel_seconds>limit+1e-8
            or displaced_taxi_root(profiles,fixed,route)):
        return None
    return fixed,route


def geographic_work_satisfied(*,sealed,pending,recovery_pending,verified,assumed_position,lower,upper,tolerance):
    """Stop optional map work, not certify stable global GPS recovery.

    The provider-neutral physical floor covers all unknown routes.
    The upper is a current verified physical witness. A sufficiently
    small gap cannot justify additional search for a faster route,
    but this does not prove invariance of a conditional snapping policy.
    """
    return bool(sealed and not pending and not recovery_pending and verified
        and not assumed_position and lower is not None and upper is not None
        and isfinite(lower) and isfinite(upper) and 0<=lower<=upper
        and upper-lower<=tolerance+1e-8)


async def run_layered(c,profiles,index,coverage,points,candidates):
    start=time.monotonic();cancel=c.search_cancel_probe();check_cancelled(cancel)
    inp=inputs(c,points)
    c._fixed_progress={};c._snap_recovery=None;c._frontier_scores={}
    c._layered_uncertainty_context=None
    if not inp.mobile:
        # Exact co-location is handled by the coordinator before graph routing.
        raise ValueError('No mobile source requires network routing')
    clean=not c.map_conflicting()
    ordered_candidates=inp.reorder_candidates(candidates)
    args=(profiles,coverage,inp.mobile_values(inp.points),inp.mobile_values(inp.modes),
          inp.mobile_values(inp.foot),inp.ordered(inp.normal),inp.ordered(inp.expanded))
    # Cache only the exact graph/input generation, including wider Car
    # recovery domains and tolerance. Do not retain cancellation callbacks.
    execute=getattr(c,'_executor_job',c.hass.async_add_executor_job)
    tolerance=c.tolerance_seconds()
    # Share optional work across ALL graph expansions in this map search.
    # Direct solver calls (tests/diagnostics) receive the same small default.
    radii=tuple(max(a,b) for a,b in zip(inp.expanded,inp.car_expanded))
    full_snap_coverage=clean and all(coverage.contains(p) and coverage.clearance(p)>r+SAFETY_M
                                    for p,r in zip(inp.points,radii))
    refinement_budget=getattr(c,'_layered_refinement_budget',None)
    def remaining():
        return dict(refinement_budget) if refinement_budget is not None else dict(max_solves=2,max_samples=8,max_segments=512)
    def charge(result):
        if result is not None and refinement_budget is not None:
            for k,v in (('max_solves',result.solves),('max_samples',result.samples),('max_segments',result.scanned)):
                refinement_budget[k]=max(0,refinement_budget[k]-v)
    refinement_enabled=bool(full_snap_coverage and not getattr(c,'_defer_wide_snap',False)
        and not getattr(c,'_recheck_cache_only',False) and not getattr(c,'_traffic_pause',False))
    # Routing decisions depend only on loaded graph and inputs, never
    # the provider, its index or the region from which a tile came.
    key=(inp,coverage.keys,ordered_candidates,index.nodes,clean,bool(getattr(c,'_defer_wide_snap',False)),tolerance)
    traffic_resume=bool(inp.traffic and clean and not key[-2])
    resume_allowed=traffic_resume or static_resume_allowed(profiles,inp,clean,key[-2])
    def refine_static(p,prior=None):
        return refine_candidates(profiles,
            (RefinementCandidate(b,b.lifted.problem,b.lifted.result) for b in p.branches if b.feasible and b.lifted is not None),
            p.continuous_bounds,p.floors,tolerance=tolerance,open_nodes=index.nodes,
            enabled=refinement_enabled and not any(b.reference.pending for b in p.branches),
            cancel=cancel,previous=prior,retain_checkpoints=True,**remaining())
    memo=getattr(c,'_layered_static_memo',None)
    same=memo is not None and memo[0] is profiles and memo[1]==key
    previous=memo[2] if same else None
    geometry_cache=getattr(c,'_layered_recovery_geometry',None)
    if geometry_cache is None:c._layered_recovery_geometry=geometry_cache=RecoveryGeometryCache()
    # One extra batch per map refresh, never one per tile-loop evaluation.
    resume=bool(same and resume_allowed and getattr(c,'_layered_resume_budget',0)
                and recovery_can_continue(previous,tolerance,traffic=traffic_resume))
    if same and not resume:
        plan=previous
        extra=plan.static_refinement
        if not inp.traffic and refinement_enabled and all(remaining().values()) and static_refinement_can_continue(plan,tolerance):
            extra=await execute(partial(refine_static,plan,extra))
            check_cancelled(cancel);charge(extra)
            extra=retain_static_witness(plan.static_refinement,extra)
            plan=replace(plan,static_refinement=extra)
            c._layered_static_memo=(profiles,key,plan)
    else:
        token=previous.resume_token if resume else object() if resume_allowed else None
        rotation_hint=getattr(c,'_layered_traffic_rotation',None)
        retained_winner=(rotation_hint[2] if resume and rotation_hint is not None
                         and rotation_hint[0] is token else None)
        def build_plan():
            car_expanded=inp.mobile_values(inp.car_expanded)
            p=plan_joint_domains(*args,car_expanded_radii=car_expanded,
                    target_point=inp.target,traffic_sources=inp.traffic,candidates=ordered_candidates,
                    clean=clean,defer_wide=key[-2],open_nodes=index.nodes,
                    tolerance=tolerance,physical_geometry=True,cancel=cancel,
                    previous=previous if resume else None,resume_token=token,_geometry_cache=geometry_cache,
                    factor_normal=True,
                    max_branches=static_resume_batch(profiles) if resume else initial_recovery_batch(profiles,resumable=resume_allowed))
            if not inp.traffic:p=compact_static_boundaries(p)
            if p.best is None:return compact_static_ledger(p) if resume_allowed or not inp.traffic else p
            bounds=continuous_domain_bounds(profiles,p,*args[2:],
                    car_expanded,target_point=inp.target,clean=clean,open_nodes=index.nodes,
                    physical_geometry=True,cancel=cancel,traffic=bool(inp.traffic))
            p=replace(p,continuous_bounds=bounds)
            if inp.traffic:return compact_traffic_baseline(p,inp.mobile_values(inp.modes),winner=retained_winner) if traffic_resume else p
            extra=refine_static(p,previous.static_refinement if resume else None)
            if resume:extra=retain_static_witness(previous.static_refinement,extra)
            return compact_static_ledger(replace(p,static_refinement=extra))
        plan=await execute(build_plan)
        check_cancelled(cancel)
        charge(plan.static_refinement)
        if resume:c._layered_resume_budget-=1
        c._layered_static_memo=(profiles,key,plan) if plan.best is not None or token is not None else None
    recovery_pending=bool(resume_allowed and recovery_can_continue(plan,tolerance,traffic=traffic_resume))
    refinement=plan.static_refinement
    branch=plan.best
    outcome=plan.native if branch is None else branch.lifted
    # The winning branch cannot shrink the map-search envelope.
    free=tuple(r if m in ('car','taxi') else 0. for m,r in zip(inp.modes,radii))
    frontier={k for b in plan.branches for k in b.reference.frontier}
    walking_pending=any(b.reference.pending for b in plan.branches)
    # Include competitors from ALL examined reference domains, even
    # failed ones. The selected route is not the complete GPS search.
    gps_pending=False
    if any(h.competing_components or (not b.feasible and h.projections)
           for b in plan.branches if b.reference.domain is not None
           for h in b.reference.domain.strict_hypotheses):
        gps_pending,keys,_=await execute(partial(joint_gps_frontier,profiles['car'],
            plan.branches,index.nodes,ordered_candidates,cancel=cancel))
        check_cancelled(cancel);frontier.update(keys)
    frontier=tuple(sorted(frontier))
    pending=walking_pending or gps_pending
    def progress():
        c._fixed_progress.update(snap_m=radii,recovery_stage=outcome.stage,
            walking_snap_network_pending=walking_pending,gps_snap_network_pending=gps_pending,
            gps_snap_frontier_keys=frontier,
            multimodal_recovery_local_pending=recovery_pending)
        if key[-2] and any(not b.feasible for b in plan.branches) and radii!=inp.normal:
            c._fixed_progress['wide_snap_deferred']=True
    progress()
    if branch is None:
        c.boundary_details={'graph_skip_reason':'joint_recovery_unresolved','snap_covered':False}
        # A failed source in one branch is not a joint snap failure.
        return None,False
    problem=outcome.problem
    static=outcome.result
    static_with_labels=static
    static_problem=problem
    static_outcome=outcome
    def proof(r,upper=inf,proof_outcome=None):
        o=outcome if proof_outcome is None else proof_outcome
        return geographic_proof(profiles,o.problem,r,coverage,ordered_candidates,
                    inp.mobile_values(inp.caps),o.radii,
                    clean=clean and not o.pending and not o.recovered,
                    upper_seconds=upper,open_nodes=index.nodes,cancel=cancel)
    static_proof=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(proof,static)
    # Already computed on the selected static finite branch. Ordering
    # evidence only; expand back to coordinator participant order.
    c._frontier_scores={k:tuple(inp.expand(row,inf))
                        for k,row in getattr(static_proof,'frontier_scores',{}).items()
                        if any(isfinite(v) for v in row)}
    static_ready=not gps_pending and static_proof.snap_covered and static.travel_seconds-static_proof.lower_seconds<=tolerance+1e-8
    # A usable static route with fully covered snap domains is enough
    # to START local traffic evidence. Do not require a global geometric
    # proof before even requesting traffic on an available route.
    static_usable=bool(full_snap_coverage and not pending and not static_proof.frontier_pending
                       and not key[-2] and not c._fixed_progress.get('wide_snap_deferred') and static.routes)
    selected=static;overlay=None;allowed=None;stops=None
    finite_outcome=None
    traffic=None;verified=not inp.traffic
    no_car_traffic=bool(inp.traffic and not _uses_traffic(problem,static))
    joint_traffic=None
    traffic_sample=None
    traffic_round=None
    retained_baseline=None
    verified_upper_seconds=None
    nominal_selected=False
    all_no_car=bool(inp.traffic) and all(b.lifted is not None and not _uses_traffic(b.lifted.problem,b.lifted.result)
                   for b in plan.branches if b.feasible)
    client=getattr(c,'traffic_client',None)
    meta={}
    if inp.traffic:
        safe=best_independent(plan)
        if client is None:
            # Missing provider data is free-flow, not a requirement to
            # abandon the fastest available route in favour of walking.
            verified=not _uses_traffic(problem,selected)
            no_car_traffic=verified
            if safe is not None:verified_upper_seconds=safe[1].travel_seconds
            if verified:verified_upper_seconds=selected.travel_seconds
            meta=dict(traffic_status='not_required' if verified else 'unavailable',
                      traffic_reason='no_api_key',traffic_verified=verified,
                      traffic_path_model_complete=verified)
        else:
            run=getattr(c,'_traffic_run',None)
            if run is None:c._traffic_run=run=Run.for_refresh(client,c.settings)
            if getattr(c,'_traffic_map_first',False) and not (static_ready or static_usable) and not run.snapshot and not no_car_traffic and not (outcome.recovered and full_snap_coverage):
                verified=not _uses_traffic(problem,selected)
                no_car_traffic=verified
                if safe is not None:verified_upper_seconds=safe[1].travel_seconds
                if verified:verified_upper_seconds=selected.travel_seconds
                meta=dict(traffic_status='partial' if verified else 'pending',traffic_reason='osm_first',
                          traffic_verified=verified,traffic_path_model_complete=verified,traffic_pending=True)
            else:
                matcher=getattr(c,'_traffic_matcher',None)
                if matcher is None or matcher.profile is not profiles['car'] or matcher.zoom!=c.settings.get('traffic_zoom',13):
                    previous=matcher
                    matcher=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(Matcher,profiles['car'],c.settings.get('traffic_zoom',13),previous,c.settings.get('traffic_geometry_cache_mib',32))
                    if previous is not None:await getattr(c,'_executor_job',c.hass.async_add_executor_job)(matcher.transfer_vector_cache,previous,run.snapshot)
                    c._traffic_matcher=matcher
                async def before_fetch(candidate_branch,candidate):
                    # An actual incomplete static map gets priority.
                    # Covered recovery hypotheses can finish their evidence.
                    if not getattr(c,'_traffic_map_first',False) or (full_snap_coverage and (static_ready or static_usable or outcome.recovered or all_no_car)):
                        return True
                    priority=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(partial(pack,profiles,inp,outcome,static_with_labels,cancel=cancel))
                    priority.update(optimal_travel_seconds=static_with_labels.travel_seconds,
                                    lower_bound_seconds=plan.global_lower_seconds,upper_bound_seconds=None,
                                    multimodal_joint_domain=True,multimodal_search_snap_domain_m=list(radii),
                                    gps_free_snap_m=free,
                                    gps_snap_frontier_keys=frontier,gps_snap_network_pending=pending)
                    c._map_priority_result=priority
                    return False
                old=getattr(c,'_layered_traffic_witness',None)
                witness_key=(inp.modes,inp.foot,inp.traffic,inp.target,client)
                previous_items=old[2] if old is not None and old[0]==witness_key and len(old[1])==len(inp.points) and all(distance(a,b)<=3000. for a,b in zip(old[1],inp.points)) else ()
                if not (full_snap_coverage and (static_ready or static_usable or outcome.recovered)):previous_items=()
                traffic_plan=plan;selected_modes=None;rotation=None
                cache_only=bool(getattr(c,'_recheck_cache_only',False) or getattr(c,'_traffic_pause',False))
                old_round=None
                if traffic_resume:
                    round_key=traffic_round_key(plan,run,client,c.settings,cache_only)
                    old_round=active_traffic_round(getattr(c,'_layered_traffic_round',None),
                                                   round_key,time.monotonic())
                    token=plan.resume_token
                    old_rotation=getattr(c,'_layered_traffic_rotation',None)
                    if old_rotation is None or old_rotation[0] is not token:
                        old_rotation=(token,0,None,())
                    _,cursor,old_winner,old_window=old_rotation
                    advance=bool(getattr(c,'_layered_traffic_window_budget',0)
                                 and not (old_round is not None and old_round.complete))
                    unseen=None if old_round is None else {
                        b.reference_modes for b in plan.branches if b.feasible
                        and b.reference_modes not in old_round.seen}
                    selected_modes,cursor=select_traffic_window(plan,inp.mobile_values(inp.modes),
                        safe,old_window,cursor,old_winner,advance,preferred=unseen)
                    traffic_plan=await execute(partial(restore_traffic_window,plan,profiles,selected_modes,
                        resume_token=token,open_nodes=index.nodes,cancel=cancel))
                    check_cancelled(cancel)
                    rotation=(token,cursor,old_winner,selected_modes)
                joint_traffic=await refine_joint_domains(client,c.settings,run,matcher,execute,
                            traffic_plan,profiles,selected_modes=selected_modes,cache_only=cache_only,
                            allow_network=lambda:cancel is None or not cancel(),cancel=cancel,
                            open_nodes=index.nodes,before_fetch=before_fetch,previous_witness=previous_items,
                            independent_upper=traffic_independent_witness)
                c._layered_traffic_witness=(witness_key,inp.points,run.witness_items) if run.witness_items else None
                check_cancelled(cancel)
                c._traffic_expiry=min(run.used_expiries,default=None)
                chosen=joint_traffic.chosen
                if rotation is not None:
                    # Only commit rotation after a completed comparison.
                    # Never retain dynamic costs or the temporary ledger.
                    token,cursor,winner,window=rotation
                    c._layered_traffic_rotation=(token,cursor,
                        chosen.branch.reference_modes if chosen is not None and chosen.verified else winner,window)
                    c._layered_traffic_window_budget=0
                    final_key=traffic_round_key(plan,run,client,c.settings,cache_only)
                    traffic_round=advance_traffic_round(old_round,final_key,plan,joint_traffic,time.monotonic())
                    omitted=any(b.feasible and b.reference_modes not in window for b in plan.branches)
                    recovery_pending=recovery_pending or (
                        not traffic_round.complete if traffic_round is not None else omitted)
                    # Preserve expiry of observations used by losing
                    # windows too; never let a late walking winner hide
                    # the expiry of a previously compared road route.
                    c._traffic_expiry=min((*run.used_expiries,
                        *(tile.expires for tile in run.snapshot.values())),default=None)
                    progress()
                if chosen is None:
                    reasons=tuple(r.traffic.reason for r in joint_traffic.evaluated)
                    blocked=next((v for v in reasons if v in ('auth_disabled','http_401','http_403','ledger_error','cache_only','osm_first')), 'traffic_no_route')
                    c._traffic_meta=dict(traffic_status='unavailable',traffic_reason=blocked,traffic_verified=False,
                        traffic_map_deferred=False)
                    return None,False
                # Every candidate below was verified against the same
                # final pinned snapshot by refine_joint_domains.
                if chosen.verified:
                    rows=tuple(RefinementCandidate(row.branch,
                        row.traffic.problem if row.traffic.problem is not None else row.branch.lifted.problem,
                        row.result,row.traffic.upper_overlay,row.traffic.allowed,row.traffic.stops,row)
                        for row in joint_traffic.evaluated if row.verified)
                    refinement=await execute(partial(refine_candidates,profiles,rows,plan.continuous_bounds,
                        plan.floors,tolerance=tolerance,open_nodes=index.nodes,
                        enabled=refinement_enabled and bool(run.snapshot) and not pending,
                        cancel=cancel,**remaining()))
                    check_cancelled(cancel)
                    charge(refinement)
                    sample_key=traffic_sample_key(plan,run,client,c.settings)
                    refinement=retain_traffic_sample(getattr(c,'_layered_traffic_sample',None),
                        sample_key,refinement,rows)
                    traffic_sample=remember_traffic_sample(sample_key,refinement)
                    if refinement.improved:chosen=refinement.chosen.payload
                if rotation is not None and chosen.verified:
                    c._layered_traffic_rotation=(rotation[0],rotation[1],chosen.branch.reference_modes,rotation[3])
                    retained_baseline=retain_traffic_baseline(plan,traffic_plan,
                        inp.mobile_values(inp.modes),chosen.branch.reference_modes)
                branch=chosen.branch;outcome=branch.lifted;traffic=chosen.traffic
                static=traffic.static
                problem=traffic.problem if traffic.problem is not None else outcome.problem
                outcome=replace(outcome,problem=problem)
                finite_outcome=outcome
                selected=chosen.result;verified=chosen.verified
                if verified:overlay=traffic.upper_overlay;allowed=traffic.allowed;stops=traffic.stops
                else:overlay=traffic.overlay
                improved=bool(refinement and refinement.improved)
                path_traffic=traffic
                if improved:
                    selected=refinement.chosen.result;problem=refinement.chosen.problem
                    outcome=replace(outcome,problem=problem)
                    # Keep finite optimistic/static diagnostics on their
                    # ORIGINAL domain. Only the path metadata uses the new
                    # upper witness. No new network data are requested.
                    path_traffic=replace(traffic,upper=selected,problem=problem)
                    used=await execute(needed,selected,problem.sources,matcher)
                    if used:
                        items=tuple(('vector',t) for t in sorted(used&traffic.vector_tiles))
                        run.witness_items=tuple(dict.fromkeys(items+run.witness_items))[:run.max_requests]
                        expiries=tuple(v.expires for (k,t),v in run.snapshot.items()
                            if (k=='vector' and t in traffic.vector_tiles) or (k=='raster' and t in traffic.raster_tiles))
                        run.used_expiries=tuple(sorted(set(run.used_expiries+expiries)))
                        c._traffic_expiry=min(run.used_expiries,default=None)
                        c._layered_traffic_witness=(witness_key,inp.points,run.witness_items) if run.witness_items else None
                if verified:verified_upper_seconds=selected.travel_seconds
                # Preserve the verified winner/rotation and sampled upper
                # separately. Publish the fastest current point estimate
                # if its free-flow/nominal model improves the displayed ETA.
                nominal_row=faster_nominal_row(joint_traffic,selected.travel_seconds,lambda row:
                    nominal_uses_missing_traffic(row.traffic.nominal,
                        row.traffic.problem if row.traffic.problem is not None else row.branch.lifted.problem,
                        profiles['car'],row.traffic.observations))
                if nominal_row is not None:
                    branch=nominal_row.branch;traffic=nominal_row.traffic
                    outcome=branch.lifted
                    static=traffic.static
                    problem=traffic.problem if traffic.problem is not None else outcome.problem
                    outcome=replace(outcome,problem=problem);finite_outcome=outcome
                    selected=traffic.nominal;overlay=traffic.overlay
                    allowed=stops=None
                    verified=False;nominal_selected=True
                    refinement=None;improved=False;path_traffic=traffic
                no_car_traffic=not _uses_traffic(problem,selected)
                details=await execute(path_metadata,selected,problem,profiles,path_traffic,matcher)
                local_complete=bool(not improved and verified and traffic.gap is not None and traffic.gap<=tolerance+1e-8)
                status=('green_interval_model' if details['traffic_path_states'].get('raster_green') else 'vector_model') if local_complete else ('partial' if verified or any(v for k,v in details['traffic_path_states'].items() if k!='unknown') else 'pending')
                meta=dict(details,traffic_status=status,traffic_reason=traffic.reason,traffic_verified=verified,
                          traffic_model_complete=local_complete,traffic_path_model_complete=verified,
                          traffic_estimate_selected=nominal_selected,
                          traffic_local_lower_seconds=traffic.optimistic.travel_seconds if not improved and traffic.optimistic.routes else None,
                          traffic_local_gap_seconds=None if improved else traffic.gap,
                          traffic_pending=traffic.reason in ('osm_first','refresh_limit'))
                for name in ('traffic_green_nominal_individual_seconds','traffic_green_upper_individual_seconds'):
                    if name in meta:meta[name]=inp.expand(meta[name],0.)
    if not inp.traffic and refinement is not None and refinement.improved:
        branch=refinement.chosen.branch;finite_outcome=branch.lifted
        static=finite_outcome.result;problem=refinement.chosen.problem
        outcome=replace(finite_outcome,problem=problem)
        selected=refinement.chosen.result
    if finite_outcome is None:finite_outcome=outcome
    improved=bool(refinement is not None and refinement.improved)
    c._traffic_meta=meta
    data=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(partial(pack,profiles,inp,outcome,selected,overlay,cancel=cancel))
    check_cancelled(cancel)
    # Keep the finite proof solely as a diagnostic; it cannot exclude
    # continuous transfers or other conditional GPS domains.
    bound=(static_proof if static is static_with_labels and finite_outcome.problem is static_problem and finite_outcome is static_outcome else
           await execute(proof,static,selected.travel_seconds,finite_outcome))
    speedup=bool(inp.traffic and await execute(lambda:bool(profiles['car'].speedup_floor_times)))
    # Static graph labels need not lower-bound a faster traffic model.
    finite_lower=plan.global_lower_seconds if speedup else bound.lower_seconds
    if not speedup and traffic is not None and bound.snap_covered and traffic.optimistic.routes:
        finite_lower=max(finite_lower,min(traffic.optimistic.travel_seconds,bound.outside_seconds))
    continuous=plan.continuous_bounds
    global_lower=continuous.global_seconds if continuous is not None else plan.global_lower_seconds
    if not isfinite(global_lower) or global_lower>selected.travel_seconds+1e-7:
        raise ValueError('Joint global lower bound exceeds selected witness')
    lower=min(selected.travel_seconds,global_lower)
    gap=max(0.,selected.travel_seconds-lower) if verified else None
    sealed=full_snap_coverage and not pending and not bound.frontier_pending and not data['snap_recovery_uncertain']
    # Root tile clearance is not invariance of the public main component
    # or global completeness. A small numerical gap is not a certificate
    # when its upper witness belongs to a different recovery scope.
    within=False;checked=False
    optimal_seconds=selected.travel_seconds
    optimal_point=selected.point
    optimal_distance=data['distance_m']
    held=False
    previous=getattr(c,'last_result',None) or {}
    optimal_candidate=(outcome.problem,selected)
    if (verified and not pending and not recovery_pending and inp.anchor is None and tolerance>0
            and not data['snap_recovery_uncertain'] and not data['multimodal_position_assumption_uncertain']
            and previous.get('multimodal_model') and not c.mode_changed_since(previous)
            and previous.get('latitude') is not None and previous.get('longitude') is not None
            and getattr(c,'_layered_hysteresis_budget',1)>0
            and sum(len(profiles[k].graph.edges) for k in ('walking','car'))<=50000
            and (not inp.traffic or (traffic is not None and 'traffic_green_nominal_individual_seconds' not in meta))):
        old_point=(previous['latitude'],previous['longitude'])
        if old_point!=selected.point:
            # Hysteresis is allowed relative to the current best witness,
            # but must not exceed an already-known pure reference upper.
            pure=set(reference_modes_for_traffic(inp.mobile_values(inp.modes)))
            if inp.traffic:
                reference_upper=min((row.result.travel_seconds for row in joint_traffic.evaluated
                    if row.verified and row.branch.reference_modes in pure),default=inf)
            else:
                reference_upper=min((b.reference.result.travel_seconds if b.reference.result is not None else b.finite_seconds
                    for b in plan.branches if b.feasible and b.reference_modes in pure),default=inf)
            limit=min(optimal_seconds+tolerance,reference_upper)
            if hasattr(c,'_layered_hysteresis_budget'):c._layered_hysteresis_budget-=1
            preferred=await execute(partial(previous_point_candidate,profiles,outcome.problem,
                inp.mobile_values(inp.modes),old_point,limit,overlay=overlay,
                allowed=allowed,stops=stops,cancel=cancel))
            check_cancelled(cancel)
            if preferred is not None:
                fixed,route=preferred
                candidate_outcome=replace(outcome,problem=fixed)
                candidate_data=await execute(partial(pack,profiles,inp,candidate_outcome,route,overlay,cancel=cancel))
                candidate_meta={} if traffic is None else await execute(path_metadata,route,fixed,profiles,
                    replace(traffic,upper=route,problem=fixed),matcher)
                if (not candidate_data['snap_recovery_uncertain']
                        and 'traffic_green_nominal_individual_seconds' not in candidate_meta):
                    selected=route;outcome=candidate_outcome;problem=fixed;data=candidate_data;held=True
                    gap=max(0.,selected.travel_seconds-lower)
                    if inp.traffic:
                        no_car_traffic=not _uses_traffic(problem,selected)
                        meta.update(candidate_meta,traffic_model_complete=False,traffic_local_gap_seconds=None)
    search_satisfied=geographic_work_satisfied(sealed=sealed,pending=pending,
        recovery_pending=recovery_pending,verified=verified,
        assumed_position=data['multimodal_position_assumption_uncertain'],
        lower=lower,upper=selected.travel_seconds,tolerance=tolerance)
    progress()
    refinement_pending=bool(not inp.traffic and refinement_enabled and not search_satisfied
                            and not pending and static_refinement_can_continue(plan,tolerance))
    c._fixed_progress['multimodal_refinement_local_pending']=refinement_pending
    # A conditional minimum across GPS hypotheses is not the measured
    # physical access time. Also expose a verified charged-access upper
    # whenever one is available on THIS model; do not copy old estimates.
    physical_candidates=[]
    if not inp.traffic:
        physical_candidates.extend((b.lifted.problem,b.lifted.result) for b in plan.branches
            if b.feasible and b.lifted is not None)
    elif joint_traffic is not None:
        physical_candidates.extend((row.traffic.problem if row.traffic.problem is not None else row.branch.lifted.problem,row.result)
            for row in joint_traffic.evaluated if row.verified)
    if verified:physical_candidates.extend((optimal_candidate,(outcome.problem,selected)))
    if inp.traffic and safe is not None:physical_candidates.append((safe[0].lifted.problem,safe[1]))
    physical_upper=physical_access_upper(profiles,physical_candidates)
    data.update(multimodal_eta_scope=('conditional_vehicle_gps_hypothesis'
                    if data['multimodal_position_assumption_uncertain'] else 'physical_access_model'),
                multimodal_physical_access_upper_seconds=physical_upper)
    data.update(multimodal_joint_domain=True,multimodal_proof_scope='joint_recovery_continuous_geometric',
                multimodal_search_satisfied=search_satisfied,
                multimodal_refinement_local_pending=refinement_pending,
                multimodal_reference_modes=inp.expand(branch.reference_modes,'stationary'),
                multimodal_recovery_branches=len(plan.configurations),
                multimodal_recovery_evaluated=len(plan.branches),
                multimodal_recovery_pruned=len(plan.pruned),
                multimodal_recovery_normal_subsumed=len(plan.normal_subsumed),
                multimodal_recovery_deferred=len(plan.deferred),
                multimodal_recovery_full_witnesses=sum(b.feasible and b.lifted is not None for b in plan.branches),
                multimodal_traffic_compared_branches=len(joint_traffic.evaluated) if joint_traffic is not None else 0,
                multimodal_traffic_round_seen=len(traffic_round.seen) if traffic_round is not None else 0,
                multimodal_traffic_round_complete=bool(traffic_round is not None and traffic_round.complete),
                multimodal_traffic_round_retry=len(traffic_round.retry) if traffic_round is not None else 0,
                multimodal_recovery_local_pending=recovery_pending,
                multimodal_recovery_unresolved=len(joint_traffic.unresolved if joint_traffic else plan.unresolved),
                multimodal_recovery_solves=plan.solves,multimodal_recovery_cache_hits=plan.cache_hits,
                multimodal_finite_lower_seconds=None if improved else min(finite_lower,selected.travel_seconds),
                multimodal_finite_within_tolerance=bool(not improved and bound.snap_covered and verified and
                    not speedup and selected.travel_seconds-finite_lower<=tolerance+1e-8),
                multimodal_global_lower_seconds=lower,
                multimodal_selected_snap_domain_m=list(data['snap_domain_m']),
                multimodal_search_snap_domain_m=list(radii),gps_free_snap_m=free,
                gps_snap_frontier_keys=frontier,gps_snap_network_pending=pending,
                walking_snap_network_pending=walking_pending)
    if refinement is not None:
        data.update(multimodal_refinement_reason=refinement.reason,
                    multimodal_refinement_attempted=refinement.attempted,
                    multimodal_refinement_solves=refinement.solves,
                    multimodal_refinement_samples=refinement.samples,
                    multimodal_refinement_scanned=refinement.scanned,
                    multimodal_refinement_pruned=refinement.pruned,
                    multimodal_refinement_improved=improved,
                    multimodal_refinement_gain_seconds=refinement.initial.result.travel_seconds-optimal_seconds
                        if improved else 0.)
    if continuous is not None:
        # Distinguish loaded-map bounds from bounds conditional on a
        # full-way extension with known source edges. Neither can prove
        # away a currently unseen GPS root; the public global floor stays
        # rematching-safe physical geometry.
        local_consistent=continuous.loaded_seconds<=selected.travel_seconds+1e-6
        conditional_consistent=continuous.conditional_seconds<=selected.travel_seconds+1e-6
        loaded=min(selected.travel_seconds,continuous.loaded_seconds) if local_consistent else None
        conditional=min(selected.travel_seconds,continuous.conditional_seconds) if conditional_consistent else None
        data.update(multimodal_loaded_continuous_lower_seconds=loaded,
                    multimodal_loaded_continuous_gap_seconds=max(0.,selected.travel_seconds-loaded) if verified and loaded is not None else None,
                    multimodal_loaded_continuous_within_tolerance=bool(verified and loaded is not None and
                        selected.travel_seconds-loaded<=tolerance+1e-8),
                    multimodal_loaded_graph_lower_seconds=continuous.graph_seconds if isfinite(continuous.graph_seconds) else None,
                    multimodal_loaded_road_cap_kmh=continuous.road_cap_mps*3.6,
                    multimodal_continuous_graph_settled=continuous.settled,
                    multimodal_continuous_graph_reason=continuous.graph_reason,
                    multimodal_known_start_extension_lower_seconds=conditional,
                    multimodal_known_start_extension_scope='conditional_additive_full_way_known_source_edges',
                    multimodal_known_start_outside_lower_seconds=continuous.outside_seconds if isfinite(continuous.outside_seconds) else None,
                    multimodal_known_start_outside_infinite=continuous.outside_seconds==inf,
                    multimodal_known_start_outside_reason=continuous.outside_reason)
    data.update(proof_metadata(global_lower=lower,
        loaded_lower=continuous.loaded_seconds if continuous is not None else None,
        seconds=selected.travel_seconds,verified=verified,tolerance=tolerance))
    data.update(multimodal_gap_scope='physical_floor_vs_loaded_witness' if verified else 'unavailable')
    data.update(optimal_travel_seconds=optimal_seconds,optimal_distance_m=optimal_distance,
                optimal_latitude=optimal_point[0],optimal_longitude=optimal_point[1],
                lower_bound_seconds=lower,upper_bound_seconds=selected.travel_seconds if verified else None,optimality_gap_seconds=gap,within_tolerance=within,
                held_previous_point=held,car_unsupported_restrictions=profiles['car'].unsupported,
                car_model='osm_traffic_estimate' if inp.traffic and (verified or overlay is not None) else 'osm_static_estimate')
    if inp.traffic:
        data.update(meta,multimodal_no_car_traffic=no_car_traffic,
                    traffic_joint_lower_seconds=lower,traffic_global_lower_seconds=lower,
                    traffic_global_lower_scope='joint_recovery_continuous_geometric',
                    traffic_bound_scope='joint_recovery_continuous_geometric',
                    traffic_incumbent_seconds=selected.travel_seconds if verified else verified_upper_seconds,
                    traffic_joint_model_within_tolerance=within,
                    traffic_model_local_within_tolerance=bool(not held and not improved and traffic is not None and traffic.gap is not None
                                                               and traffic.gap<=tolerance+1e-8) or bool(traffic is None and verified and all_no_car),
                    traffic_model_complete=within,
                    traffic_model_gap_seconds=gap if verified else None,
                    traffic_geographic_sealed=False,
                    traffic_outside_lower_seconds=0.)
        if within:data['traffic_reason']='local_within_tolerance'
        elif traffic is not None and traffic.reason=='local_within_tolerance':data['traffic_reason']='optimality_unproven'
        # Schedule optional geographic work separately from certificates.
        # Missing API evidence is not repaired by downloading more OSM.
        c._traffic_meta.update({k:data[k] for k in ('traffic_reason','traffic_map_deferred') if k in data})
        c.detail('TAXI PROOF static_lower_s=%.3f local_lower_s=%s outside_s=%.3f joint_s=%.3f upper_s=%s gap_s=%s deferred=%s',
                 lower,data.get('traffic_local_lower_seconds'),0.,lower,data.get('traffic_incumbent_seconds'),gap,data.get('traffic_map_deferred',False))
    optional_ready=bool(full_snap_coverage and not pending and not bound.frontier_pending
                        and not key[-2] and not c._fixed_progress.get('wide_snap_deferred'))
    pause=None
    if optional_ready and not search_satisfied:
        if recovery_pending or refinement_pending:pause='local_work'
        elif not inp.traffic and static_ready:pause='finite_static_model'
        elif (verified and continuous is not None and continuous.outside_reason=='complete'
              and continuous.outside_seconds>=selected.travel_seconds-tolerance):
            pause='conditional_outside_bound'
        elif inp.traffic and defer_layered_map(static_ready=static_usable,full_snap_coverage=full_snap_coverage,
                    recovery_pending=False,recovered=bool(outcome.recovered),reason=meta.get('traffic_reason'),
                    outside=continuous.outside_seconds if continuous is not None else 0.,
                    local_lower=meta.get('traffic_local_lower_seconds'),incumbent=verified_upper_seconds,
                    tolerance=tolerance):
            pause='local_traffic_evidence'
    data.update(multimodal_optional_map_ready=optional_ready,multimodal_optional_map_pause=pause)
    # Retain static attachment scores solely for frontier ordering. They
    # never enter the joint geographic/continuous proof metadata.
    c.boundary_details=dict(checked=checked,snap_covered=sealed,
                            escape_lower_seconds=0.,graph_skip_reason='joint_continuous_geometric',
                            graph_checked=False,graph_lower_seconds=0.,
                             graph_no_route=False)
    if bound.frontier_pending:
        c._fixed_progress['gps_snap_network_pending']=True
        frontier=tuple(sorted(set(frontier)|set(bound.frontier)))
        c._fixed_progress['gps_snap_frontier_keys']=frontier
        data['gps_snap_frontier_keys']=frontier
        data['gps_snap_network_pending']=True
    # Only the final common traffic snapshot can be used for sensitivity.
    # Do not publish an upper-model sensitivity around a different
    # displayed nominal raster ETA.
    if verified and not pending and not data['gps_snap_network_pending']:
        model=None
        if inp.traffic and joint_traffic is not None and 'traffic_green_nominal_individual_seconds' not in meta:
            model=capture_scenario_traffic(profiles['car'],joint_traffic.evaluated,run)
        if not inp.traffic or model is not None:
            c._layered_uncertainty_context=(profiles,inp,coverage.keys,index.nodes,
                selected.point,selected.travel_seconds,model,object())
    check_cancelled(cancel)
    if retained_baseline is not None:
        c._layered_static_memo=(profiles,key,retained_baseline)
    c._layered_traffic_sample=traffic_sample
    c._layered_traffic_round=traffic_round
    if traffic_round is not None:
        c._traffic_expiry=min((*run.used_expiries,
            *(tile.expires for tile in run.snapshot.values())),default=None)
    perf=getattr(c,'_search_perf',None)
    if perf is not None:perf['mixed_solver_seconds']+=time.monotonic()-start
    c.detail('TAXI INCUMBENT access_s=%s drive_s=%s egress_s=%s total_s=%s',data['car_start_walk_seconds'],data['car_drive_seconds'],data['car_target_walk_seconds'],data['travel_seconds'])
    c.log('LAYERED solver elapsed=%.3fs settled=%d gap_s=%s verified=%s',time.monotonic()-start,selected.settled,gap,verified)
    return data,checked


async def estimate_layered(c,points,result,accuracy):
    from .multimodal_joint_uncertainty import estimate_joint,METHOD,TRAFFIC_METHOD,TRAFFIC_SCOPE
    ctx=getattr(c,'_layered_uncertainty_context',None)
    saved=getattr(c,'_layered_uncertainty_checkpoint',None)
    c._layered_uncertainty_checkpoint=None
    base=empty_estimate(accuracy,fixed=0 in c.routing_speeds(points))
    base.update(uncertainty_method=METHOD,uncertainty_scope='loaded_joint_finite_sampled_model')
    if c.active_traffic():
        base.update(uncertainty_method=TRAFFIC_METHOD,uncertainty_scope=TRAFFIC_SCOPE)
    if ctx is None or c._profiles_cache is None or ctx[0] is not c._profiles_cache[1]:
        base['uncertainty_status']='incomplete_scenarios';return base
    profiles,inp,keys,open_nodes,selected,seconds,model,token=ctx
    if (c._profiles_cache[0] is not c.graph or keys!=c.coverage().keys
            or inp.points!=tuple(map(tuple,points)) or inp.accuracy!=tuple(accuracy)
            or selected!=(result['latitude'],result['longitude'])
            or seconds!=result['travel_seconds'] or len(inp.order)!=len(points)
            or inputs(c,points,accuracy)!=inp
            or (inp.traffic and (model is None or not model.matches(getattr(c,'_traffic_run',None))))
            or not result.get('multimodal_route_verified') or result.get('gps_snap_network_pending')
            or c.map_conflicting()):
        base['uncertainty_status']='incomplete_scenarios';return base
    optimal_seconds=result.get('optimal_travel_seconds',seconds)
    key=('joint_layered',inp,tuple(accuracy),selected,seconds,optimal_seconds,keys,open_nodes,token if model is not None else None)
    if c.uncertainty_key is not None and c.uncertainty_key[0] is c.graph and c.uncertainty_key[1]==key:
        return c.uncertainty_result
    if getattr(c,'_recheck_cache_only',False):
        base['uncertainty_status']='deferred_gps_change';return base
    checkpoint=saved[2] if not inp.traffic and saved is not None and saved[0] is c.graph and saved[1]==key else None
    memo=getattr(c,'_layered_static_memo',None)
    center_plan=None
    if (not inp.traffic and memo is not None and memo[0] is profiles
            and memo[1][0]==inp and memo[1][1]==keys and memo[1][3]==open_nodes
            and memo[1][4] and not memo[1][5]):
        center_plan=memo[2]
    started=time.monotonic()
    try:
        data=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(partial(estimate_joint,
            profiles,c.coverage(),inp.mobile_values(inp.points),inp.mobile_values(inp.modes),
            inp.mobile_values(inp.foot),inp.ordered(accuracy),selected,seconds,
            inp.ordered(inp.normal),inp.ordered(inp.expanded),
            car_expanded_radii=inp.mobile_values(inp.car_expanded),target_point=inp.target,
            clean=True,open_nodes=open_nodes,traffic_sources=inp.traffic,traffic_evidence=model,
            optimal_seconds=optimal_seconds,checkpoint=checkpoint,allow_checkpoint=not inp.traffic,
            center_plan=center_plan,regional_time_budget=1.5,
            cancel=c.search_cancel_probe()))
        if model is not None and not model.matches(getattr(c,'_traffic_run',None)):
            data=base;data['uncertainty_status']='incomplete_scenarios'
    except SearchSuperseded:raise
    except Exception:
        import logging
        logging.getLogger(__name__).exception('Joint layered GPS sensitivity failed')
        data=base;data['uncertainty_status']='error'
    checkpoint=data.pop('_scenario_checkpoint',None)
    if checkpoint is not None:c._layered_uncertainty_checkpoint=(c.graph,key,checkpoint)
    if 'uncertainty_hypothesis_seconds' in data:
        data['uncertainty_hypothesis_seconds']=inp.expand(data['uncertainty_hypothesis_seconds'],None)
    data['input_gps_accuracy_m']=list(accuracy)
    c._uncertainty_elapsed=time.monotonic()-started
    if data['uncertainty_status']!='time_limit':
        c.uncertainty_key=(c.graph,key);c.uncertainty_result=data
    return data
