"""Deterministic GPS sensitivity analysis; estimates, not confidence bounds."""
import logging
from itertools import combinations
from math import asin, atan2, ceil, cos, degrees, isfinite, radians, sin
from .routing import R, distance, solve, solve_zone, nearest, travel_speeds, fixed_scenario_costs, SnapError
from .cancellation import check_cancelled, SearchSuperseded
from .search import SAFETY_M

_LOGGER=logging.getLogger(__name__)
_SCENARIO_LOGGER=logging.getLogger(__name__ + ".scenarios")
MAX_SCENARIO_EDGES = 100_000
# Baseline work budget from the existing three-source limit. This is an
# estimate of graph work, not a hard CPU-time guarantee.
SCENARIO_WORK_BUDGET = MAX_SCENARIO_EDGES * 3 * 56


def scenario_count(n):
    return 8 * (n + n * (n - 1) // 2 + 1)


def scenario_edge_limit(n, fixed=False):
    if n < 2:
        raise ValueError('Expected at least two effective sources')
    return MAX_SCENARIO_EDGES if fixed else min(MAX_SCENARIO_EDGES, SCENARIO_WORK_BUDGET // (n * scenario_count(n)))


def accuracy_value(value):
    """HA uses zero as the default when accuracy isn't supplied."""
    if isinstance(value,bool):
        return None
    try:
        n=float(value)
        return n if isfinite(n) and n>0 else None
    except (TypeError,ValueError,OverflowError):
        return None


def offset_point(p, radius, bearing):
    if radius==0: return tuple(p)  # do not move an exact configured anchor by rounding
    lat,lon=map(radians,p)
    a=radius/R
    b=radians(bearing)
    phi=asin(max(-1.,min(1.,sin(lat)*cos(a)+cos(lat)*sin(a)*cos(b))))
    lam=lon+atan2(sin(b)*sin(a)*cos(lat),cos(a)-sin(lat)*sin(phi))
    return degrees(phi), (degrees(lam)+180)%360-180


def scenarios(points,accuracy):
    if len(points) != len(accuracy):
        raise ValueError('Scenario accuracy count mismatch')
    rings=[[offset_point(p,a,k*45) for k in range(8)] for p,a in zip(points,accuracy)]
    for i in range(len(points)):
        for k in range(8):
            q=list(points)
            q[i]=rings[i][k]
            yield q
    # Each unordered pair gets every opposing direction, with other
    # sources nominal. The set is invariant under tracker permutations.
    for i,j in combinations(range(len(points)),2):
        for k in range(8):
            q=list(points)
            q[i]=rings[i][k]
            q[j]=rings[j][(k+4)%8]
            yield q
    for k in range(8):
        yield [ring[k] for ring in rings]


def empty_estimate(accuracy, *, fixed=False):
    return {'input_gps_accuracy_m':list(accuracy),'uncertainty_method':'gps_fixed_target_scenarios' if fixed else 'gps_network_scenarios_v2',
          'meeting_accuracy_m':None,'time_uncertainty_seconds':None,'optimal_time_uncertainty_seconds':None,
          'sampled_earliest_seconds':None,'sampled_latest_seconds':None,
          'uncertainty_scenarios_planned':0,'uncertainty_scenarios':0,'uncertainty_failed_scenarios':0,'uncertainty_recovered_scenarios':0,'uncertainty_status':'unknown'}


def zone_scenario_costs(graph,cases,speeds,max_snap,target_radius,*,alternative=False,cancel=None,prefer_nearest_target=False):
    """Batch all scenario starts sharing an exact zone into one reverse search."""
    anchor=speeds.index(0)
    batches={}
    for q in cases:
        target=tuple(q[anchor])
        batches.setdefault(target,{target:None}).update((tuple(p),None) for i,p in enumerate(q) if i!=anchor)
    answers={}
    for q in cases:
        check_cancelled(cancel)
        target=tuple(q[anchor])
        if target not in answers:
            positions=list(batches[target])
            if len(positions)==1:
                answers[target]={target:(0.,0.,0.)}
            else:
                try:
                    result=solve_zone(graph,positions,[0.]+[1.]*(len(positions)-1),max_snap,target_radius,alternative=alternative,cancel=cancel,
                        prefer_nearest_target=prefer_nearest_target,allow_target_recovery=False)
                except SnapError:
                    result=None
                answers[target]=None if result is None else {p:(result['individual_m'][i],result['snap_m'][i] if i else 0.,
                                   result.get('zone_target_walk_seconds',[0.]*len(positions))[i])
                                 for i,p in enumerate(positions)}
        if answers[target] is None:
            yield None
            continue
        lengths=[answers[target][tuple(p)] for p in q]
        times=[d/v if v else 0. for (d,_,_),v in zip(lengths,speeds)]
        offsets=[offset for _,offset,_ in lengths]
        offsets[anchor]=max(end for _,_,end in lengths)
        yield {'latitude':target[0],'longitude':target[1],'travel_seconds':max(times),
               'individual_seconds':times,'snap_m':offsets}


def estimate(graph, coverage, points, accuracy, selected, speeds, max_snap, *, cancel=None,
             recovery_allowed=True, zone_recovery_radius=None):
    check_cancelled(cancel)
    speeds = travel_speeds(points, speeds)
    if len(accuracy) != len(points):
        raise ValueError('Scenario accuracy count mismatch')
    fixed = 0 in speeds
    zone=fixed and selected.get('snap_strategy')=='zone_target_optimized'
    target_radius=selected['snap_domain_m'][speeds.index(0)] if zone else max_snap
    extended_radius=max(target_radius,zone_recovery_radius or max_snap) if zone else max_snap
    base = empty_estimate(accuracy, fixed=fixed)
    if zone: base['uncertainty_method']='gps_zone_attachment_scenarios'
    if any(a is None for a in accuracy):
        base['uncertainty_status']='missing_gps_accuracy'
        return base
    if len(graph.edges) > scenario_edge_limit(len(points), fixed):
        base['uncertainty_status']='graph_too_large'
        return base
    if any(a>=100000 for a in accuracy):
        base['uncertainty_status']='gps_accuracy_too_large'
        return base
    point=(selected['latitude'],selected['longitude'])
    ref = selected['travel_seconds']
    exact = selected['optimal_travel_seconds']
    if fixed:
        base['meeting_accuracy_m'] = ceil(accuracy[speeds.index(0)])
    nominal=(selected['optimal_latitude'],selected['optimal_longitude'])
    spatial=0. if fixed else distance(point,nominal)
    temporal=0.
    optimal_temporal=0.
    failures=0
    count=0
    min_time=max_time=ref
    cases=list(scenarios(points,accuracy))
    base["uncertainty_scenarios_planned"]=len(cases)
    unique={tuple(p) for q in cases for p in q}
    mobile_positions={tuple(p) for q in cases for i,p in enumerate(q) if speeds[i] and (not fixed or p!=q[speeds.index(0)])}
    zone_targets={tuple(q[speeds.index(0)]) for q in cases} if zone else set()
    # Check each distinct location once; invalid coverage makes the entire
    # estimate unavailable regardless of successful remaining scenarios.
    clearances={p: coverage.clearance(p) for p in unique}
    # Warm the snap cache and reject all invalid ring positions before any
    # expensive shortest-path simulation. Keep the explicit coverage test:
    # clearance alone is not an inside/outside predicate for all callers.
    invalid = set()
    for p in unique:
        check_cancelled(cancel)
        if not coverage.contains(p) or clearances[p] <= 0:
            invalid.add(p)
            continue
        if zone:
            # Zone attachments are optimized over the whole selected radius;
            # mobile starts still require a valid ordinary nearest snap.
            radius=max(target_radius if p in zone_targets else 0.,max_snap if p in mobile_positions else 0.)
            if clearances[p]<=radius+SAFETY_M:
                invalid.add(p)
                continue
            if p not in mobile_positions:
                continue
        try:
            _, _, offset = nearest(graph, p,max_distance=max_snap)
        except ValueError:
            invalid.add(p)
            continue
        if offset > max_snap or clearances[p] <= offset:
            invalid.add(p)
    if invalid:
        base.update(uncertainty_status='incomplete_scenarios',
                    uncertainty_failed_scenarios=sum(any(tuple(p) in invalid for p in q) for q in cases))
        _SCENARIO_LOGGER.debug('UNCERTAINTY preflight failed: %d unavailable or uncovered positions',len(invalid))
        return base
    kw={'cancel':cancel} if cancel is not None else {}
    # Use the nominal zone's attachment domain for the fast reverse batch.
    # An expanded nominal radius is not a recovered GPS sample.
    fixed_results = (zone_scenario_costs(graph,cases,speeds,max_snap,target_radius,prefer_nearest_target=bool(selected.get('zone_prefer_nearest_target')),**kw)
                     if zone else fixed_scenario_costs(graph,cases,speeds,max_snap,**kw)) if fixed else None
    recovered=0
    # Recovery is intentionally offline: use exactly the nominal routing
    # helpers on the current coverage, never move the GPS sample or assume
    # that an open component is disconnected.
    from .snap_recovery import recover_local_snap, walking_start_recovery
    def normal(q,choices=None):
        return solve(graph,q,max_snap,preferred=None if fixed else point,
                     evaluate_preferred=not fixed,trace=False,speeds=speeds,
                     snap_choices=choices,**kw)
    def zone_sample(q,radius):
        try:
            return solve_zone(graph,q,speeds,max_snap,radius,prefer_nearest_target=bool(selected.get('zone_prefer_nearest_target')),**kw)
        except SnapError as exc:
            # The normal zone strategy widens only the target radius.
            if exc.index!=speeds.index(0): raise
            return None
    def recover(q):
        if not recovery_allowed:
            return None,'map_conflict'
        if zone:
            # Follow the normal zone solver: widen only the target's
            # attachment domain, then recover pedestrian starts if needed.
            if extended_radius>target_radius:
                r=zone_sample(q,extended_radius)
                if r is not None:
                    return r,'expanded_zone'
            anchor=speeds.index(0)
            slots=[i for i,v in enumerate(speeds) if v and q[i]!=q[anchor]]
            plan,pending,_=walking_start_recovery(graph,coverage,q,slots,max_snap,(),
                       target=q[anchor],target_radius=extended_radius,**kw)
            if pending or not plan:
                return None,'network_pending' if pending else 'no_alternative'
            return solve_zone(graph,q,speeds,max_snap,extended_radius,start_choices=plan,prefer_nearest_target=bool(selected.get('zone_prefer_nearest_target')),**kw),'alternative_local'
        recovery=recover_local_snap(graph,coverage,q,speeds,max_snap,**kw)
        if recovery.pending or recovery.choices is None:
            return None,'network_pending' if recovery.pending else 'no_alternative'
        return normal(q,recovery.choices),'alternative_local'
    for q in cases:
        check_cancelled(cancel)
        count+=1
        try:
            # A zone batch may fail because another start in the batch is
            # disconnected; retry this exact scenario individually.
            if fixed:
                r=next(fixed_results,None)
                if r is None and zone:
                    r=zone_sample(q,target_radius)
            else:
                r=normal(q)
            recovery_success=False
            reason=None
            if r is None or (not fixed and not r.get('preferred')):
                r,reason=recover(q)
                if r is not None and (fixed or r.get('preferred')):
                    recovery_success=True
                    _SCENARIO_LOGGER.debug('UNCERTAINTY scenario=%d recovered=%s offsets_m=%r',count,reason,r['snap_m'])
                else:
                    _SCENARIO_LOGGER.debug('UNCERTAINTY scenario=%d recovery failed: %s',count,reason)
        except SearchSuperseded: raise
        except ValueError as exc:
            failures+=1
            _SCENARIO_LOGGER.debug('UNCERTAINTY scenario=%d failed: %s',count,exc)
            break
        if not r or (not fixed and not r.get('preferred')):
            failures+=1
            _SCENARIO_LOGGER.debug('UNCERTAINTY scenario=%d no route to selected point',count)
            break
        # Require simulated snap connectors to remain inside the known region.
        # Extended zone attachments require full target-domain coverage,
        # not just coverage of the chosen connector.
        if (any(clearances[tuple(p)]<=o for p,o in zip(q,r['snap_m'])) or
                (recovery_success and reason=='alternative_local' and
                 any(clearances[tuple(p)]<=max_snap+SAFETY_M for p in q)) or
                (zone and clearances[tuple(q[speeds.index(0)])]<=
                 (r.get('snap_domain_m') or (target_radius,)*len(q))[speeds.index(0)]+SAFETY_M)):
            failures+=1
            _SCENARIO_LOGGER.debug('UNCERTAINTY scenario=%d snap outside covered region',count)
            break
        recovered+=int(recovery_success)
        displacement = None if fixed else distance(point, (r['latitude'], r['longitude']))
        selected_cost=r['travel_seconds'] if fixed else r['preferred']['travel_seconds']
        if displacement is not None:
            spatial = max(spatial, displacement)
        temporal=max(temporal,abs(selected_cost-ref))
        optimal_temporal=max(optimal_temporal,abs(r['travel_seconds']-exact))
        min_time=min(min_time,selected_cost)
        max_time=max(max_time,selected_cost)
        _SCENARIO_LOGGER.debug('UNCERTAINTY scenario=%d optimal_shift_m=%s selected_cost_s=%.2f optimal_cost_s=%.2f',
                      count, displacement, selected_cost, r['travel_seconds'])
    base.update(uncertainty_scenarios=count-failures,uncertainty_failed_scenarios=failures,
                uncertainty_recovered_scenarios=recovered)
    # A failed simulation can conceal an arbitrarily large error. Don't
    # publish the successful subset as if it were a complete estimate.
    if failures or not count:
        base['uncertainty_status']='incomplete_scenarios'
        return base
    base.update(uncertainty_status='estimated',meeting_accuracy_m=base['meeting_accuracy_m'] if fixed else ceil(spatial),
                time_uncertainty_seconds=ceil(temporal),
                optimal_time_uncertainty_seconds=ceil(optimal_temporal),
                sampled_earliest_seconds=round(min_time,2),sampled_latest_seconds=round(max_time,2))
    return base


# Static mixed simulations are optional sensitivity estimates. Keep a much
# smaller work budget than the optimized pedestrian solver; never let large
# car maps spend seconds on every GPS sample merely to estimate uncertainty.
MIXED_SCENARIO_WORK=160_000

def fixed_car_batch_eligible(accuracy,selected,modes,speeds):
    return (0 in speeds and accuracy[speeds.index(0)]==0
            and selected.get('zone_target_mixed') and selected.get('snap_strategy')=='time_optimized'
            and all(m in ('car','stationary') for m in modes)
            and len(selected.get('car_start_walk_enabled',()))==len(modes)
            and not any(selected['car_start_walk_enabled']))


def mixed_preflight(profiles,points,accuracy,selected,modes,speeds):
    """Cheap eligibility check shared by the solver and coordinator retry."""
    fixed=0 in speeds
    base=empty_estimate(accuracy,fixed=fixed)
    base['uncertainty_method']='gps_mixed_static_scenarios'
    if selected.get('traffic_gps_recovery_assumed'):
        base['uncertainty_status']='alternative_snap';return base
    if any(a is None for a in accuracy):
        base['uncertainty_status']='missing_gps_accuracy';return base
    if any(a>=100000 for a in accuracy):
        base['uncertainty_status']='gps_accuracy_too_large';return base
    if fixed: base['meeting_accuracy_m']=ceil(accuracy[speeds.index(0)])
    edges=sum(len(profiles[m].graph.edges) for m in set(modes) if m!='stationary')
    if not fixed_car_batch_eligible(accuracy,selected,modes,speeds) and edges*scenario_count(len(points))*len(points)>MIXED_SCENARIO_WORK:
        base['uncertainty_status']='graph_too_large';return base
    if selected.get('snap_strategy')=='alternative_local':
        base['uncertainty_status']='alternative_snap';return base
    return base


def estimate_mixed(profiles,coverage,points,accuracy,selected,modes,speeds,max_snap, *, cancel=None,optimize_car_snaps=False,connector_speeds=None,snap_radii=None,car_start_walk=None,recover_car_start=False,optimize_zone_target=False,traffic_reference=False,traffic_overlay=None,traffic_sources=(),zone_walking_graph=None,zone_approach_cache=None,open_node_index=None):
    check_cancelled(cancel)
    from .driving import solve_profiles
    base=mixed_preflight(profiles,points,accuracy,selected,modes,speeds)
    if traffic_reference:
        base['uncertainty_method']='gps_pinned_traffic_scenarios' if traffic_overlay is not None else 'gps_static_delta_traffic_eta'
    if base['uncertainty_status']!='unknown': return base
    fixed=0 in speeds
    cases=list(scenarios(points,accuracy))
    base['uncertainty_scenarios_planned']=len(cases)
    radii=tuple(snap_radii or (max_snap,)*len(points))
    unique={(i,tuple(p)) for q in cases for i,p in enumerate(q)}
    clearance={p:coverage.clearance(p) if coverage.contains(p) else 0. for _,p in unique}
    invalid={(i,p) for i,p in unique if clearance[p]<=radii[i]+2}
    if invalid:
        base['uncertainty_status']='incomplete_scenarios'
        base['uncertainty_failed_scenarios']=sum(any((i,tuple(p)) in invalid for i,p in enumerate(q)) for q in cases)
        return base
    if fixed_car_batch_eligible(accuracy,selected,modes,speeds):
        from .fixed_car_sensitivity import fixed_car_batch
        foot=tuple(connector_speeds or (5./3.6,)*len(points))
        batch,work,status=fixed_car_batch(profiles,coverage,points,accuracy,selected,modes,speeds,radii,foot,cases,
            traffic_overlay=traffic_overlay,traffic_sources=traffic_sources,zone_walking_graph=zone_walking_graph,
            zone_approach_cache=zone_approach_cache,cancel=cancel,index=open_node_index)
        base.update(uncertainty_solver='batched_fixed_car_reverse',uncertainty_work=work,uncertainty_status=status)
        if batch is None:
            base['uncertainty_failed_scenarios']=len(cases)
            return base
        centre,values=batch
        if not traffic_reference and abs(centre-selected['travel_seconds'])>1e-5:
            base.update(uncertainty_status='incomplete_scenarios',uncertainty_failed_scenarios=len(cases))
            return base
        deltas=[v-centre for v in values]
        ref=selected['travel_seconds'];eta=[max(0.,ref+d) for d in deltas]+[ref]
        delta=ceil(max(map(abs,deltas),default=0.))
        base.update(uncertainty_scenarios=len(cases),time_uncertainty_seconds=delta,optimal_time_uncertainty_seconds=delta,
                    sampled_earliest_seconds=round(min(eta),2),sampled_latest_seconds=round(max(eta),2))
        return base
    point=(selected['latitude'],selected['longitude'])
    ref=selected['travel_seconds'];exact=selected['optimal_travel_seconds']
    spatial=0. if fixed else distance(point,(selected['optimal_latitude'],selected['optimal_longitude']))
    temporal=optimal_temporal=0.;lo=hi=ref
    kwargs=({'cancel':cancel} if cancel is not None else {})
    if optimize_car_snaps:
        kwargs.update(optimize_car_snaps=True,connector_speeds=connector_speeds,snap_radii=snap_radii,
                      car_start_walk=car_start_walk,recover_car_start=recover_car_start,optimize_zone_target=optimize_zone_target,
                      zone_walking_graph=zone_walking_graph,zone_approach_cache=zone_approach_cache)
        if car_start_walk is not None and any(m=='car' and not enabled for m,enabled in zip(modes,car_start_walk)):
            kwargs['coverage']=coverage
    if traffic_overlay is not None:
        kwargs.update(overlay=traffic_overlay,traffic_sources=traffic_sources)
    def sample(q):
        return solve_profiles(profiles,q,modes,speeds,max_snap,preferred=None if fixed else point,
                              preference_extra_seconds=0. if fixed else float('inf'),**kwargs)[0]
    def valid(result):
        return result is not None and not result.get('gps_snap_network_pending') and (fixed or result.get('preferred') is not None)
    def selected_cost(result):
        return result['travel_seconds'] if fixed else result['preferred']['travel_seconds']
    # The published traffic ETA can be a pessimistic incumbent. Compare GPS
    # perturbations with a separately solved nominal center in the SAME frozen
    # cost model, then apply only the GPS delta to the published ETA. Never
    # mistake the difference between optimistic and pessimistic costs for GPS.
    center_ref,center_opt=ref,exact
    if traffic_reference:
        try: center=sample(points)
        except SearchSuperseded: raise
        except ValueError: center=None
        if not valid(center):
            base.update(uncertainty_status='incomplete_scenarios',uncertainty_failed_scenarios=1)
            return base
        center_ref,center_opt=selected_cost(center),center['travel_seconds']
    seen={}
    for q in cases:
        check_cancelled(cancel)
        key=tuple(map(tuple,q))
        if key not in seen:
            try:
                result=sample(q)
            except SearchSuperseded: raise
            except ValueError: result=None
            seen[key]=result
        result=seen[key]
        if not valid(result):
            base.update(uncertainty_status='incomplete_scenarios',uncertainty_failed_scenarios=1)
            return base
        delta=selected_cost(result)-center_ref
        cost=max(0.,ref+delta)
        if not fixed: spatial=max(spatial,distance(point,(result['latitude'],result['longitude'])))
        temporal=max(temporal,abs(delta));optimal_temporal=max(optimal_temporal,abs(result['travel_seconds']-center_opt))
        lo=min(lo,cost);hi=max(hi,cost);base['uncertainty_scenarios']+=1
    base.update(uncertainty_status='estimated',meeting_accuracy_m=base['meeting_accuracy_m'] if fixed else ceil(spatial),
                time_uncertainty_seconds=ceil(temporal),optimal_time_uncertainty_seconds=ceil(optimal_temporal),
                sampled_earliest_seconds=round(lo,2),sampled_latest_seconds=round(hi,2))
    return base
