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
from .multimodal import Layer,Segment,Transfer,_Costs
from .multimodal_adapters import route_features,geographic_proof,_projection
from .multimodal_recovery import recover
from .routing import distance,interpolate,SnapError
from .search import SAFETY_M
from .traffic.lazy import Run
from .traffic.matching import Matcher
from .traffic.multimodal import refine,path_metadata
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
    return Inputs(points,modes,foot,caps,accuracy,normal,expanded,mobile,anchor,traffic)


def _uses_traffic(problem,result):
    return any(s.traffic and (s.mode=='car' or r.car_stop is not None or any(isinstance(v,Segment) and v.layer==Layer.DRIVE and v.start!=v.end
                                                   for v in r.steps))
               for s,r in zip(problem.sources,result.routes))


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
    # Keep one immutable static result per exact graph/input generation.
    # No old cancellation callback is stored in this memo.
    key=(inp,coverage.keys,clean,bool(getattr(c,'_defer_wide_snap',False)))
    memo=getattr(c,'_layered_static_memo',None)
    if memo is not None and memo[0] is profiles and memo[1]==key:
        outcome=memo[2]
    else:
        outcome=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(partial(recover,*args,target_point=inp.target,
                    traffic_sources=inp.traffic,candidates=ordered_candidates,clean=clean,
                    defer_wide=key[-1],open_nodes=index.nodes,cancel=cancel))
        check_cancelled(cancel)
        c._layered_static_memo=(profiles,key,outcome) if outcome.feasible else None
    radii=list(inp.normal)
    for i,r in zip(inp.order,outcome.radii):radii[i]=r
    c._fixed_progress.update(snap_m=tuple(radii),recovery_stage=outcome.stage,
        walking_snap_network_pending=outcome.pending,gps_snap_frontier_keys=outcome.frontier)
    if not outcome.feasible:
        c.boundary_details={'graph_skip_reason':'layered_route_or_snap_unresolved','snap_covered':False}
        if key[-1] and inp.expanded!=inp.normal:c._fixed_progress['wide_snap_deferred']=True
        if outcome.failed_index is not None and not outcome.pending:
            raise SnapError(inp.order[outcome.failed_index],outcome.reason or 'No admissible layered attachment')
        return None,False
    problem=outcome.problem
    static=outcome.result
    static_with_labels=static
    def proof(r,upper=inf):
        return geographic_proof(profiles,problem,r,coverage,ordered_candidates,
                    inp.mobile_values(inp.caps),outcome.radii,
                    clean=clean and not outcome.pending and not outcome.recovered,
                    upper_seconds=upper,open_nodes=index.nodes,cancel=cancel)
    static_proof=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(proof,static)
    tolerance=c.tolerance_seconds()
    static_ready=static_proof.snap_covered and static.travel_seconds-static_proof.lower_seconds<=tolerance+1e-8
    full_snap_coverage=clean and all(coverage.contains(p) and coverage.clearance(p)>r+SAFETY_M
                                    for p,r in zip(inp.points,radii))
    selected=static;overlay=None;allowed=None;stops=None
    traffic=None;verified=not inp.traffic
    no_car_traffic=bool(inp.traffic and not _uses_traffic(problem,static))
    client=getattr(c,'traffic_client',None)
    meta={}
    if inp.traffic:
        if no_car_traffic:
            verified=True
            meta=dict(traffic_status='not_required',traffic_reason='local_within_tolerance',
                      traffic_model_complete=True,traffic_path_model_complete=True,traffic_verified=True)
        elif client is None:
            meta=dict(traffic_status='unavailable',traffic_reason='no_api_key',traffic_verified=False)
        else:
            run=getattr(c,'_traffic_run',None)
            if run is None:c._traffic_run=run=Run.for_refresh(client,c.settings)
            if getattr(c,'_traffic_map_first',False) and not static_ready and not run.snapshot and not (outcome.recovered and full_snap_coverage):
                meta=dict(traffic_status='pending',traffic_reason='osm_first',traffic_verified=False,traffic_pending=True)
            else:
                matcher=getattr(c,'_traffic_matcher',None)
                if matcher is None or matcher.profile is not profiles['car'] or matcher.zoom!=c.settings.get('traffic_zoom',13):
                    previous=matcher
                    matcher=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(Matcher,profiles['car'],c.settings.get('traffic_zoom',13),previous,c.settings.get('traffic_geometry_cache_mib',32))
                    if previous is not None:await getattr(c,'_executor_job',c.hass.async_add_executor_job)(matcher.transfer_vector_cache,previous,run.snapshot)
                    c._traffic_matcher=matcher
                async def before_fetch(candidate):
                    # An actual incomplete static map gets priority.
                    # Covered recovery hypotheses can finish their evidence.
                    if full_snap_coverage and (static_ready or outcome.recovered):return True
                    priority=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(partial(pack,profiles,inp,outcome,static_with_labels,cancel=cancel))
                    priority.update(optimal_travel_seconds=static_with_labels.travel_seconds,
                                    lower_bound_seconds=static_proof.lower_seconds,upper_bound_seconds=static_with_labels.travel_seconds)
                    c._map_priority_result=priority
                    return False
                old=getattr(c,'_layered_traffic_witness',None)
                witness_key=(inp.modes,inp.foot,inp.traffic,inp.target,client)
                previous_items=old[2] if old is not None and old[0]==witness_key and len(old[1])==len(inp.points) and all(distance(a,b)<=3000. for a,b in zip(old[1],inp.points)) else ()
                if not (full_snap_coverage and (static_ready or outcome.recovered)):previous_items=()
                traffic=await refine(client,c.settings,run,matcher,getattr(c,'_executor_job',c.hass.async_add_executor_job),
                            problem,profiles,cache_only=getattr(c,'_recheck_cache_only',False) or getattr(c,'_traffic_pause',False),
                            allow_network=lambda:cancel is None or not cancel(),cancel=cancel,
                            static_base=static_with_labels,open_nodes=index.nodes,before_fetch=before_fetch,previous_witness=previous_items)
                c._layered_traffic_witness=(witness_key,inp.points,run.witness_items) if run.witness_items else None
                check_cancelled(cancel)
                static=traffic.static
                if traffic.problem is not None:
                    problem=traffic.problem
                    outcome=replace(outcome,problem=problem)
                if traffic.upper.routes:
                    selected=traffic.upper;overlay=traffic.upper_overlay;allowed=traffic.allowed;stops=traffic.stops;verified=True
                elif traffic.nominal is not None and traffic.nominal.routes:
                    selected=traffic.nominal;overlay=traffic.overlay
                else:
                    blocked=traffic.reason if traffic.reason in ('auth_disabled','http_401','http_403','ledger_error','cache_only','osm_first') else 'traffic_no_route'
                    c._traffic_meta=dict(traffic_status='unavailable',traffic_reason=blocked,traffic_verified=False,
                        traffic_map_deferred=defer_layered_map(static_ready=static_ready,full_snap_coverage=full_snap_coverage,
                            recovery_pending=outcome.pending or bool(outcome.frontier),recovered=bool(outcome.recovered),
                            reason=traffic.reason,outside=static_proof.outside_seconds,
                            local_lower=traffic.optimistic.travel_seconds if traffic.optimistic.routes else None,
                            incumbent=None,tolerance=tolerance))
                    c._traffic_expiry=min(traffic.used_expiries,default=None)
                    return None,False
                c._traffic_expiry=min(traffic.used_expiries,default=None)
                details=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(path_metadata,selected,problem,profiles,traffic,matcher)
                local_complete=bool(verified and traffic.gap is not None and traffic.gap<=tolerance+1e-8)
                status=('green_interval_model' if details['traffic_path_states'].get('raster_green') else 'vector_model') if local_complete else ('partial' if verified or any(v for k,v in details['traffic_path_states'].items() if k!='unknown') else 'pending')
                meta=dict(details,traffic_status=status,traffic_reason=traffic.reason,traffic_verified=verified,
                          traffic_model_complete=local_complete,traffic_path_model_complete=verified,
                          traffic_local_lower_seconds=traffic.optimistic.travel_seconds if traffic.optimistic.routes else None,
                          traffic_local_gap_seconds=traffic.gap,
                          traffic_pending=traffic.reason in ('osm_first','refresh_limit'))
                for name in ('traffic_green_nominal_individual_seconds','traffic_green_upper_individual_seconds'):
                    if name in meta:meta[name]=inp.expand(meta[name],0.)
    c._traffic_meta=meta
    data=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(partial(pack,profiles,inp,outcome,selected,overlay,cancel=cancel))
    check_cancelled(cancel)
    # Reuse the static proof if traffic has not introduced a different
    # transfer domain. A newly cut graph needs its own conservative proof.
    bound=(static_proof if static is static_with_labels and (not any(problem.target_approaches) or selected.travel_seconds<=static.travel_seconds) else
           await getattr(c,'_executor_job',c.hass.async_add_executor_job)(proof,static,selected.travel_seconds))
    # The local provider lower model may be stronger, but unknown OSM
    # ways can change matching even on a previously loaded arc. Until
    # matching-domain stability has been proved, do not promote the
    # frozen local traffic bound into a global rematching-safe bound.
    # Local proof and geographic sealing are still reported separately.
    global_lower=bound.lower_seconds
    global_scope='conditional_static_transfer_model'
    if not isfinite(global_lower) or global_lower>selected.travel_seconds+1e-7:
        global_lower=min(selected.travel_seconds,geometric_lower_seconds(inp.points,inp.caps,data))
        global_scope='geometric'
    lower=global_lower
    # Frozen traffic costs are a lower model only for this matched domain.
    # Outside alternatives still use the independently safe static frontier.
    if traffic is not None and bound.snap_covered and traffic.optimistic.routes:
        lower=max(lower,min(traffic.optimistic.travel_seconds,bound.outside_seconds))
    if not isfinite(lower) or lower>selected.travel_seconds+1e-7:
        lower=geometric_lower_seconds(inp.points,inp.caps,data)
    lower=min(selected.travel_seconds,lower)
    gap=max(0.,selected.travel_seconds-lower)
    sealed=bound.snap_covered and not data['snap_recovery_uncertain'] and not bound.frontier_pending
    within=bool(sealed and verified and gap<=tolerance+1e-8 and meta.get('traffic_reason')!='osm_first')
    checked=within and gap<=1e-8
    optimal_seconds=selected.travel_seconds
    optimal_point=selected.point
    optimal_distance=data['distance_m']
    held=False
    previous=c.last_result or {}
    # Reuse a previous exact meeting only if the global error budget can
    # still certify it. Never hold a nominal or unverified traffic point.
    if (within and not inp.traffic and inp.anchor is None and tolerance>0
            and previous.get('multimodal_model') and not c.mode_changed_since(previous)
            and previous.get('latitude') is not None and previous.get('longitude') is not None):
        old_point=(previous['latitude'],previous['longitude'])
        if old_point!=selected.point:
            def at_previous():
                from dataclasses import replace
                from .multimodal_uncertainty import exact_targets,at_exact_point
                targets=exact_targets(profiles,inp.mobile_values(inp.modes),old_point)
                if not all(targets):return None
                fixed=at_exact_point(problem,old_point,targets)
                result=fixed.solve(profiles,cancel=cancel)
                return result if result.routes else None
            preferred=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(at_previous)
            if preferred is not None and preferred.travel_seconds-lower<=tolerance+1e-8:
                preferred_data=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(partial(pack,profiles,inp,outcome,preferred,cancel=cancel))
                if not preferred_data['snap_recovery_uncertain']:
                    selected=preferred;data=preferred_data;held=True
                    gap=max(0.,selected.travel_seconds-lower)
                    checked=gap<=1e-8
    data.update(optimal_travel_seconds=optimal_seconds,optimal_distance_m=optimal_distance,
                optimal_latitude=optimal_point[0],optimal_longitude=optimal_point[1],
                lower_bound_seconds=lower,upper_bound_seconds=selected.travel_seconds if verified else None,optimality_gap_seconds=gap,within_tolerance=within,
                held_previous_point=held,car_unsupported_restrictions=profiles['car'].unsupported,
                car_model='osm_traffic_estimate' if inp.traffic and (verified or overlay is not None) else 'osm_static_estimate')
    if inp.traffic:
        data.update(meta,multimodal_no_car_traffic=no_car_traffic,
                    traffic_joint_lower_seconds=lower,traffic_global_lower_seconds=global_lower,
                    traffic_global_lower_scope=global_scope,
                    traffic_bound_scope='frozen_matched_model' if traffic is not None else 'static',
                    traffic_incumbent_seconds=selected.travel_seconds if verified else None,
                    traffic_joint_model_within_tolerance=within,
                    traffic_model_local_within_tolerance=bool(traffic is not None and traffic.gap is not None
                                                               and traffic.gap<=tolerance+1e-8) or no_car_traffic,
                    traffic_model_gap_seconds=gap if verified else None,
                    traffic_geographic_sealed=bool(sealed and verified and bound.outside_seconds>=selected.travel_seconds-tolerance),
                    traffic_outside_lower_seconds=bound.outside_seconds)
        if within:data['traffic_reason']='local_within_tolerance'
        elif traffic is not None and traffic.reason=='local_within_tolerance':data['traffic_reason']='optimality_unproven'
        if not within and defer_layered_map(static_ready=static_ready,full_snap_coverage=full_snap_coverage,
                recovery_pending=outcome.pending or bound.frontier_pending or bool(outcome.frontier),
                recovered=bool(outcome.recovered),reason=data.get('traffic_reason'),outside=bound.outside_seconds,
                local_lower=(traffic.optimistic.travel_seconds if traffic is not None and traffic.optimistic.routes
                             else static.travel_seconds if no_car_traffic else None),
                incumbent=selected.travel_seconds if verified else None,tolerance=tolerance):
            data['traffic_map_deferred']=True
        c._traffic_meta.update({k:data[k] for k in ('traffic_reason','traffic_map_deferred') if k in data})
        c.detail('TAXI PROOF static_lower_s=%.3f local_lower_s=%s outside_s=%.3f joint_s=%.3f upper_s=%s gap_s=%.3f deferred=%s',
                 global_lower,data.get('traffic_local_lower_seconds'),bound.outside_seconds,lower,data.get('traffic_incumbent_seconds'),gap,data.get('traffic_map_deferred',False))
    c._frontier_scores={k:inp.expand(v,inf) for k,v in bound.frontier_scores.items()}
    c.boundary_details=dict(checked=checked,snap_covered=bound.snap_covered,
                            escape_lower_seconds=bound.outside_seconds,graph_skip_reason=bound.reason,
                            graph_checked=bool(static.boundary),graph_lower_seconds=bound.outside_seconds,
                             graph_no_route=False)
    if bound.frontier_pending:
        c._fixed_progress['gps_snap_network_pending']=True
        frontier=tuple(sorted(set(outcome.frontier)|set(bound.frontier)))
        c._fixed_progress['gps_snap_frontier_keys']=frontier
        data['gps_snap_frontier_keys']=frontier
        data['gps_snap_network_pending']=True
    # Do not keep full scenario/solver states in HA data; only a bounded
    # model context owned by this coordinator and exact graph identity.
    c._layered_uncertainty_context=(profiles,inp,overlay,allowed,stops,selected.point,selected.travel_seconds,verified)
    perf=getattr(c,'_search_perf',None)
    if perf is not None:perf['mixed_solver_seconds']+=time.monotonic()-start
    c.detail('TAXI INCUMBENT access_s=%s drive_s=%s egress_s=%s total_s=%s',data['car_start_walk_seconds'],data['car_drive_seconds'],data['car_target_walk_seconds'],data['travel_seconds'])
    c.log('LAYERED solver elapsed=%.3fs settled=%d gap_s=%.3f verified=%s',time.monotonic()-start,selected.settled,gap,verified)
    return data,checked


async def estimate_layered(c,points,result,accuracy):
    from .multimodal_uncertainty import estimate
    ctx=getattr(c,'_layered_uncertainty_context',None)
    base=empty_estimate(accuracy,fixed=0 in c.routing_speeds(points))
    base['uncertainty_method']='gps_layered_static_scenarios'
    if ctx is None or c._profiles_cache is None or ctx[0] is not c._profiles_cache[1]:
        base['uncertainty_status']='incomplete_scenarios';return base
    profiles,inp,overlay,allowed,stops,selected,seconds,verified=ctx
    if (inp.points!=tuple(map(tuple,points)) or selected!=(result['latitude'],result['longitude'])
            or seconds!=result['travel_seconds'] or (inp.traffic and not verified)):
        base['uncertainty_status']='incomplete_scenarios';return base
    if len(inp.order)!=len(points):
        # A coincident mobile start was omitted from the zero-length nominal
        # route. Perturbing it needs a separate scenario dimension.
        base['uncertainty_status']='incomplete_scenarios';return base
    key=('layered',inp,tuple(accuracy),selected,seconds,overlay,allowed,stops)
    if c.uncertainty_key is not None and c.uncertainty_key[0] is c.graph and c.uncertainty_key[1]==key:
        return c.uncertainty_result
    if getattr(c,'_recheck_cache_only',False):
        base['uncertainty_status']='deferred_gps_change';return base
    started=time.monotonic()
    try:
        data=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(partial(estimate,profiles,c.coverage(),inp.mobile_values(inp.points),
            inp.mobile_values(inp.modes),inp.mobile_values(inp.foot),inp.ordered(accuracy),selected,seconds,
            inp.ordered(inp.normal),inp.ordered(inp.expanded),target_point=inp.target,
            traffic_sources=inp.traffic,overlay=overlay,allowed_arcs=allowed,stop_ranges=stops,
            clean=not c.map_conflicting(),cancel=c.search_cancel_probe()))
    except SearchSuperseded:raise
    except Exception:
        import logging
        logging.getLogger(__name__).exception('Layered GPS sensitivity failed')
        data=base;data['uncertainty_status']='error'
    data['input_gps_accuracy_m']=list(accuracy)
    c._uncertainty_elapsed=time.monotonic()-started
    if data['uncertainty_status']!='time_limit':
        c.uncertainty_key=(c.graph,key);c.uncertainty_result=data
    return data
