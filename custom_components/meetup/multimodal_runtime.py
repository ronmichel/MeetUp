"""Coordinator adapter for the layered taxi model.

Legacy Walking and strict Car-only dispatch remain untouched. This module
owns no OSM tiles or traffic client; it consumes the coordinator's current
maintenance-locked graph and pinned Run.
"""
from dataclasses import dataclass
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
from .traffic.multimodal import refine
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
    return any(s.traffic and (s.mode=='car' or any(isinstance(v,Transfer) or v.layer==Layer.DRIVE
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
        target=None if route.target is None else _projection(profile,route.target)
        approach=problem.target_approaches[i] if problem.target_approaches else None
        start_m=distance(origin,start);end_m=0. if target is None else (route.target.seconds*source.walking_mps if approach is not None else distance(target,result.point))
        access=route.start.seconds;egress=0. if route.target is None else route.target.seconds
        travelled=(0. if direct_car else start_m)+end_m
        drive=0.;car_start=start if direct_car else None
        car_target=target if source.mode=='car' else None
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
            if getattr(c,'_traffic_map_first',False) and not static_ready and not run.snapshot:
                meta=dict(traffic_status='pending',traffic_reason='osm_first',traffic_verified=False,traffic_pending=True)
            else:
                matcher=getattr(c,'_traffic_matcher',None)
                if matcher is None or matcher.profile is not profiles['car'] or matcher.zoom!=c.settings.get('traffic_zoom',13):
                    previous=matcher
                    matcher=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(Matcher,profiles['car'],c.settings.get('traffic_zoom',13),previous,c.settings.get('traffic_geometry_cache_mib',32))
                    if previous is not None:await getattr(c,'_executor_job',c.hass.async_add_executor_job)(matcher.transfer_vector_cache,previous,run.snapshot)
                    c._traffic_matcher=matcher
                traffic=await refine(client,c.settings,run,matcher,getattr(c,'_executor_job',c.hass.async_add_executor_job),
                            problem,profiles,cache_only=getattr(c,'_recheck_cache_only',False) or getattr(c,'_traffic_pause',False),
                            allow_network=lambda:cancel is None or not cancel(),cancel=cancel)
                check_cancelled(cancel)
                static=traffic.static
                if traffic.upper.routes:
                    selected=traffic.upper;overlay=traffic.upper_overlay;allowed=traffic.allowed;stops=traffic.stops;verified=True
                elif traffic.nominal.routes:
                    selected=traffic.nominal;overlay=traffic.overlay
                else:
                    c._traffic_meta=dict(traffic_status='unavailable',traffic_reason='traffic_no_route',traffic_verified=False)
                    c._traffic_expiry=min(traffic.used_expiries,default=None)
                    return None,False
                c._traffic_expiry=min(traffic.used_expiries,default=None)
                # Until a nominal route has an observed complete witness,
                # keep it hidden by the existing presentation gate.
                meta=dict(traffic_status='vector_model' if verified else 'pending',
                          traffic_reason=traffic.reason,traffic_verified=verified,
                          traffic_model_complete=verified,traffic_path_model_complete=verified,
                          traffic_local_lower_seconds=traffic.optimistic.travel_seconds if traffic.optimistic.routes else None,
                          traffic_local_gap_seconds=traffic.gap)
                if traffic.reason=='local_within_tolerance':meta['traffic_reason']='optimality_unproven'
    c._traffic_meta=meta
    data=await getattr(c,'_executor_job',c.hass.async_add_executor_job)(partial(pack,profiles,inp,outcome,selected,overlay,cancel=cancel))
    check_cancelled(cancel)
    # Reuse the static proof if traffic has not introduced a different
    # transfer domain. A newly cut graph needs its own conservative proof.
    bound=(static_proof if static is static_with_labels else
           await getattr(c,'_executor_job',c.hass.async_add_executor_job)(proof,static,selected.travel_seconds))
    # The local provider lower model may be stronger, but unknown OSM
    # ways can change matching even on a previously loaded arc. Until
    # matching-domain stability has been proved, do not promote the
    # frozen local traffic bound into a global rematching-safe bound.
    # Local proof and geographic sealing are still reported separately.
    lower=bound.lower_seconds
    if not isfinite(lower) or lower>selected.travel_seconds+1e-7:
        lower=geometric_lower_seconds(inp.points,inp.caps,data)
    lower=min(selected.travel_seconds,lower)
    gap=max(0.,selected.travel_seconds-lower)
    sealed=bound.snap_covered and not data['snap_recovery_uncertain'] and not bound.frontier_pending
    within=bool(sealed and verified and gap<=tolerance+1e-8)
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
                from .multimodal_uncertainty import exact_targets
                targets=exact_targets(profiles,inp.mobile_values(inp.modes),old_point)
                if not all(targets):return None
                fixed=replace(problem,target_point=old_point,target_attachments=targets)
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
                lower_bound_seconds=lower,optimality_gap_seconds=gap,within_tolerance=within,
                held_previous_point=held,car_unsupported_restrictions=profiles['car'].unsupported,
                car_model='osm_traffic_estimate' if inp.traffic and (verified or overlay is not None) else 'osm_static_estimate')
    if inp.traffic:
        data.update(meta,multimodal_no_car_traffic=no_car_traffic,
                    traffic_joint_lower_seconds=lower,
                    traffic_incumbent_seconds=selected.travel_seconds if verified else None,
                    traffic_joint_model_within_tolerance=within,
                    traffic_model_local_within_tolerance=bool(traffic is not None and traffic.gap is not None
                                                               and traffic.gap<=tolerance+1e-8) or no_car_traffic,
                    traffic_model_gap_seconds=gap if verified else None,
                    traffic_geographic_sealed=bool(sealed and verified and bound.outside_seconds>=selected.travel_seconds-tolerance),
                    traffic_outside_lower_seconds=bound.outside_seconds)
        if within:data['traffic_reason']='local_within_tolerance'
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
    c.log('LAYERED solver elapsed=%.3fs settled=%d gap_s=%.3f verified=%s',time.monotonic()-start,selected.settled,gap,verified)
    return data,checked


async def estimate_layered(c,points,result,accuracy):
    from .multimodal_uncertainty import estimate
    ctx=getattr(c,'_layered_uncertainty_context',None)
    base=empty_estimate(accuracy,fixed=0 in c.routing_speeds(points))
    base['uncertainty_method']='gps_layered_static_scenarios'
    if ctx is None or ctx[0] is not c._profiles_cache[1]:
        base['uncertainty_status']='incomplete_scenarios';return base
    profiles,inp,overlay,allowed,stops,selected,seconds,verified=ctx
    if (inp.points!=tuple(map(tuple,points)) or selected!=(result['latitude'],result['longitude'])
            or seconds!=result['travel_seconds'] or (inp.traffic and not verified)):
        base['uncertainty_status']='incomplete_scenarios';return base
    if len(inp.order)!=len(points):
        # A coincident mobile start was omitted from the zero-length nominal
        # route. Perturbing it needs a separate scenario dimension.
        base['uncertainty_status']='incomplete_scenarios';return base
    key=('layered',inp,tuple(accuracy),selected,seconds,overlay,allowed)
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
    c.uncertainty_key=(c.graph,key);c.uncertainty_result=data
    return data
