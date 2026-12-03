"""Joint-domain GPS sensitivity on a frozen, provider-neutral static graph.

Sampled sensitivity is not a confidence interval or a continuous
optimality proof. Re-run every conditional reference, not the native
Taxi model or the selected branch alone. Never translate deviations
from an unrelated center model onto the published route.
"""
from math import ceil,isfinite
from time import monotonic

from .cancellation import check_cancelled
from .driving import CAR_CAP_KMH
from .multimodal_joint_recovery import iter_joint_recoveries,reference_configurations
from .multimodal_recovery import joint_gps_frontier
from .multimodal_uncertainty import (SensitivityBudgetExceeded,at_exact_point,exact_targets)
from .routing import distance
from .search import SAFETY_M
from .uncertainty import empty_estimate,scenarios,SCENARIO_WORK_BUDGET


METHOD='gps_joint_static_scenarios'
TRAFFIC_METHOD='gps_joint_verified_traffic_scenarios'
TRAFFIC_SCOPE='loaded_joint_finite_verified_traffic_model'


def estimate_joint(profiles,coverage,points,modes,walking_mps,accuracy,selected_point,selected_seconds,
                   normal_radii,expanded_radii,*,car_expanded_radii,target_point=None,
                   clean=True,open_nodes=(),traffic_sources=(),traffic_model=None,traffic_evidence=None,
                   time_budget=.5,clock=monotonic,cancel=None,_iter=None):
    """All reference configurations for each unique sampled GPS position.

    Work-limited scenarios return no numeric uncertainty. Both normal
    and wider Car comparison balls must be covered, regardless of which
    root the nominal winner selected. The selected-point cost minimizes
    over every feasible recovered domain, not only the branch winning
    the newly optimized rendezvous. Failed but locally closed references
    are retained as infeasible in this frozen finite model; unresolved
    open components invalidate the estimate. No new map/traffic I/O.
    """
    points=tuple(map(tuple,points));modes=tuple(modes);accuracy=tuple(accuracy)
    selected_point=tuple(selected_point)
    fixed=target_point is not None
    all_points=points+((tuple(target_point),) if fixed else ())
    normal=tuple(normal_radii);expanded=tuple(expanded_radii);car_expanded=tuple(car_expanded_radii)
    if (len(accuracy)!=len(all_points) or len(normal)!=len(all_points)
            or len(expanded)!=len(normal) or len(car_expanded)!=len(points)
            or len(modes)!=len(points) or len(walking_mps)!=len(points)):
        raise ValueError('Joint sensitivity dimension mismatch')
    base=empty_estimate(accuracy,fixed=fixed)
    traffic_sources=frozenset(traffic_sources)
    if not traffic_sources<=set(range(len(points))):raise ValueError('Invalid traffic sources')
    base['uncertainty_method']=TRAFFIC_METHOD if traffic_sources else METHOD
    base['uncertainty_scope']=TRAFFIC_SCOPE if traffic_sources else 'loaded_joint_finite_sampled_model'
    def unavailable(reason,failed=0):
        return dict(base,uncertainty_status=reason,uncertainty_failed_scenarios=failed)
    check_cancelled(cancel)
    if any(a is None for a in accuracy):return unavailable('missing_gps_accuracy')
    if any(not isfinite(a) or a<0 or a>=100000 for a in accuracy):return unavailable('gps_accuracy_too_large')
    if not clean:return unavailable('incomplete_scenarios')
    evidence=traffic_evidence if traffic_evidence is not None else traffic_model
    if traffic_sources and (evidence is None or evidence.profile is not profiles['car']):
        return unavailable('incomplete_scenarios')
    if not isfinite(selected_seconds) or selected_seconds<0:raise ValueError('Invalid selected time')
    if any(not isfinite(n) or not isfinite(e) or n<0 or e<n for n,e in zip(normal,expanded)) or any(
            not isfinite(r) or r<normal[i] for i,r in enumerate(car_expanded)):
        raise ValueError('Invalid joint sensitivity radii')
    configurations=reference_configurations(modes)
    envelope=tuple(max(a,b) for a,b in zip(expanded,car_expanded))+expanded[len(points):]
    cases=tuple(tuple(map(tuple,q)) for q in scenarios(all_points,accuracy))
    unique=tuple(dict.fromkeys((all_points,)+cases))
    base['uncertainty_scenarios_planned']=len(cases)
    # Each branch may need three recovery solves, one lifted solve and
    # one exact-target solve; traffic adds a verified solve. This is a graph-work estimate,
    # not a hard CPU guarantee; the cooperative deadline remains active.
    edges=2*len(profiles['walking'].graph.edges)+len(profiles['car'].graph.edges)
    work=edges*len(points)*len(configurations)*len(unique)*((4 if fixed else 5)+int(bool(traffic_sources)))
    if work>SCENARIO_WORK_BUDGET:return unavailable('graph_too_large')
    deadline=clock()+max(0.,time_budget)
    def budget_cancel():
        check_cancelled(cancel)
        if clock()>=deadline:raise SensitivityBudgetExceeded()
        return False
    call=iter_joint_recoveries if _iter is None else _iter
    caps=tuple(v if m=='walking' else max(v,CAR_CAP_KMH/3.6)
               for m,v in zip(modes,walking_mps))+((0.,) if fixed else ())
    open_nodes=tuple(open_nodes)
    try:
        # Check each distinct coordinate once, including the nominal
        # center even when all requested ring points happen to be valid.
        for i,p in dict.fromkeys((i,p) for q in unique for i,p in enumerate(q)):
            budget_cancel()
            if not coverage.contains(p) or coverage.clearance(p)<=envelope[i]+SAFETY_M:
                return unavailable('incomplete_scenarios',1)
        if traffic_sources and traffic_evidence is not None:
            traffic_model=traffic_evidence.prepare(cancel=budget_cancel)
            if traffic_model is None:return unavailable('incomplete_scenarios')
            budget_cancel()
        targets=None if fixed else exact_targets(profiles,modes,selected_point,require_unique=True)
        if not fixed and not all(targets):return unavailable('incomplete_scenarios',1)
        def sample(q):
            budget_cancel()
            target=q[-1] if fixed else None
            mobile=q[:-1] if fixed else q
            # Recompute frontier clearances for perturbed coordinates.
            # Do not reuse the nominal candidate's clearance tuple.
            candidates=coverage.candidates(q,caps)
            branches=tuple(call(profiles,coverage,mobile,modes,walking_mps,normal,expanded,
                car_expanded_radii=car_expanded,target_point=target,clean=True,
                candidates=candidates,open_nodes=open_nodes,traffic_sources=traffic_sources,cancel=budget_cancel))
            if (len(branches)!=len(configurations) or
                    {b.reference_modes for b in branches}!=set(configurations)
                    or any(b.reference.pending for b in branches)):
                return None
            pending,_,_=joint_gps_frontier(profiles['car'],branches,open_nodes,candidates,cancel=budget_cancel)
            if pending:return None
            feasible=tuple(b for b in branches if b.feasible)
            if not feasible:return None
            def verified(problem):
                budget_cancel()
                return traffic_model.solve(profiles,problem,open_nodes=open_nodes,cancel=budget_cancel)
            if traffic_sources:
                # The actual recovery stages depend on static feasibility,
                # just as in production. Never recover a new GPS root
                # merely because an arc lacks traffic evidence.
                rows=[]
                for b in feasible:
                    route=verified(b.lifted.problem)
                    if route.routes:rows.append((b,route))
                if not rows:return None
                winner,best=min(rows,key=lambda row:row[1].travel_seconds)
            else:
                winner=min(feasible,key=lambda b:b.lifted.result.travel_seconds)
                best=winner.lifted.result
            if not isfinite(best.travel_seconds):return None
            if fixed:return best.travel_seconds,best.travel_seconds,best.point,winner.reference.stage>1
            at=[]
            for b in feasible:
                budget_cancel()
                # Attach to the identical physical target identity, not
                # an independently snapped or merely coincident road.
                local=at_exact_point(b.lifted.problem,selected_point,targets)
                route=verified(local) if traffic_sources else local.solve(profiles,cancel=budget_cancel)
                if route.routes and isfinite(route.travel_seconds):at.append(route.travel_seconds)
            if not at:return None
            return min(at),best.travel_seconds,best.point,winner.reference.stage>1
        center=sample(all_points)
        if center is None:return unavailable('incomplete_scenarios',1)
        # Exact nominal reproduction is a prerequisite. A refined or
        # budget-limited incumbent may not be reproduced by this finite
        # sampling model. Do not mask that mismatch with a delta shift.
        numeric_margin=max(1e-6,1e-10*selected_seconds)
        if any(not isfinite(v) or abs(v-selected_seconds)>numeric_margin for v in center[:2]):
            return unavailable('incomplete_scenarios',1)
        seen={all_points:center}
        for q in unique[1:]:
            value=sample(q)
            if value is None:return unavailable('incomplete_scenarios',1)
            seen[q]=value
        budget_cancel()
        values=tuple(seen[q] for q in cases)
        # Numerical noise alone must not round up to one second of
        # GPS uncertainty, especially for the exact zero-accuracy case.
        def deviation(t):
            delta=abs(t-selected_seconds)
            return 0. if delta<=numeric_margin else delta
        costs=(selected_seconds,center[0],*(v[0] for v in values))
        opts=(selected_seconds,center[1],*(v[1] for v in values))
        # Count original deterministic scenarios, but solve each unique
        # coordinate tuple once. Include the center in every range.
        return dict(base,uncertainty_status='estimated',
            meeting_accuracy_m=ceil(accuracy[-1] if fixed else max(distance(selected_point,v[2]) for v in seen.values())),
            time_uncertainty_seconds=ceil(max(map(deviation,costs))),
            optimal_time_uncertainty_seconds=ceil(max(map(deviation,opts))),
            sampled_earliest_seconds=round(min(costs),2),sampled_latest_seconds=round(max(costs),2),
            uncertainty_scenarios=len(cases),uncertainty_recovered_scenarios=sum(int(v[3]) for v in values),
            uncertainty_unique_scenarios=len(unique),uncertainty_reference_configurations=len(configurations))
    except SensitivityBudgetExceeded:
        return unavailable('time_limit')
