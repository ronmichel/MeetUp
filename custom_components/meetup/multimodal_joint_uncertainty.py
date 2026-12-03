"""Joint-domain GPS sensitivity on a frozen, provider-neutral static graph.

Sampled sensitivity is not a confidence interval or a continuous
optimality proof. Cover every conditional reference, either by a fresh
solve or a proven containing normal domain. Never translate deviations
from an unrelated center model onto the published route.
"""
from dataclasses import dataclass,replace
from math import ceil,isfinite
from time import monotonic

from .cancellation import check_cancelled
from .driving import CAR_CAP_KMH
from .multimodal_joint_recovery import iter_joint_recoveries,reference_configurations,RecoveryGeometryCache
from .multimodal_recovery import joint_gps_frontier
from .multimodal_global import plan_joint_domains
from .multimodal_uncertainty import (SensitivityBudgetExceeded,at_exact_point,exact_targets)
from .routing import distance
from .search import SAFETY_M
from .uncertainty import empty_estimate,scenarios,SCENARIO_WORK_BUDGET


METHOD='gps_joint_static_scenarios'
TRAFFIC_METHOD='gps_joint_verified_traffic_scenarios'
TRAFFIC_SCOPE='loaded_joint_finite_verified_traffic_model'


class ScenarioWorkExceeded(Exception):
    """The actual scenario solve budget is exhausted."""


@dataclass(frozen=True,slots=True,eq=False)
class ScenarioCheckpoint:
    """Completed static scenario values, never a partial uncertainty range.

    Retain the exact profile identity and immutable input signature. No
    search labels, incomplete solves, live traffic or cancel callbacks.
    """
    profiles: object
    signature: tuple
    seen: tuple
    work: int
    solves: int
    subsumed: int
    native_center: object
    center_reused: bool = False
    fixed_source_rows: tuple = ()
    fixed_source_hits: int = 0
    fixed_source_stalled_slices: int = 0
    fixed_potential_hits: int = 0
    moving_sample: tuple | None = None
    moving_rows: tuple = ()
    moving_hits: int = 0
    moving_stalled_slices: int = 0


def reusable_static_center(plan,profiles,coverage,points,modes,walking_mps,normal,expanded,car_expanded,target):
    """Reuse a complete normal finite ledger, never a pruned optimum.

    The caller owns the same immutable graph/open-node generation.
    In stage 1 recovery returns before inspecting any frontier cells;
    the caller still runs the ordinary joint GPS-frontier check.
    """
    if (plan is None or plan.resume_profiles is not profiles or not plan.replay_static
            or plan.resume_inputs is None or plan.deferred
            or set(plan.pruned)!=set(plan.normal_subsumed)):
        return None
    expected=(points,modes,tuple(walking_mps),normal,expanded,car_expanded,
              None if target is None else tuple(target),frozenset())
    if plan.resume_inputs[:8]!=expected or plan.resume_inputs[10]!=coverage.keys:
        return None
    rows=plan.branches
    if not rows or any(not b.feasible or b.lifted is None or b.reference.stage!=1
                       or b.reference.pending or b.reference.recovered or b.reference.radii!=normal
                       for b in rows):
        return None
    return plan


def native_hypothesis_times(profiles,problem,*,traffic_model=None,charge=None,charge_result=None,cancel=None):
    """Conditional individual ETAs at one fixed target on the native domain.

    Keep the joint transfer topology unchanged while restricting only
    the initial roots. A pedestrian can still board and a vehicle can
    still alight. None means no witness in this particular finite model,
    not that the physical occupancy hypothesis is impossible.
    """
    from .multimodal_split import SplitTopology,candidate_transfers
    if problem.target_point is None or problem.target_attachments is None:
        raise ValueError('Hypothesis sensitivity requires an exact target')
    if traffic_model is None:
        overlays=(None,);overlay=allowed=stops=None
    else:
        overlays=(traffic_model.nominal,traffic_model.lower,traffic_model.upper)
        overlay,allowed,stops=traffic_model.upper,traffic_model.allowed,traffic_model.stops
        problem=problem.with_traffic_targets(overlays,stops,cancel=cancel)
    cuts=candidate_transfers(profiles,problem.sources,target_attachments=problem.target_attachments,
                             overlays=overlays,stop_ranges=(stops,),cancel=cancel)
    topology=SplitTopology(profiles,cuts,cancel=cancel)
    result=[]
    for i,source in enumerate(problem.sources):
        check_cancelled(cancel)
        if source.mode!='taxi':
            result.append(None);continue
        row={}
        for name,restricted in (('pedestrian',replace(source,car_starts=())),
                                ('vehicle',replace(source,starts=()))):
            if not (restricted.starts or restricted.car_starts):
                row[name]=None;continue
            if charge is not None:charge()
            route=topology.solve((restricted,),target_point=problem.target_point,
                target_attachments=(problem.target_attachments[i],),geometric=problem.geometric,
                overlay=overlay,allowed_arcs=allowed,stop_ranges=stops,cancel=cancel)
            if charge_result is not None:charge_result(route)
            row[name]=round(route.travel_seconds,3) if route.routes and isfinite(route.travel_seconds) else None
        a,b=row['pedestrian'],row['vehicle']
        row['difference_seconds']=round(abs(a-b),3) if a is not None and b is not None else None
        result.append(row)
    return result


def estimate_joint(profiles,coverage,points,modes,walking_mps,accuracy,selected_point,selected_seconds,
                   normal_radii,expanded_radii,*,car_expanded_radii,target_point=None,
                   clean=True,open_nodes=(),traffic_sources=(),traffic_model=None,traffic_evidence=None,
                   time_budget=.5,clock=monotonic,cancel=None,_iter=None,optimal_seconds=None,
                   checkpoint=None,allow_checkpoint=False,center_plan=None,regional_time_budget=None):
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
    if optimal_seconds is None:optimal_seconds=selected_seconds
    if not isfinite(optimal_seconds) or not 0<=optimal_seconds<=selected_seconds+1e-6:
        raise ValueError('Invalid optimal time')
    if any(not isfinite(n) or not isfinite(e) or n<0 or e<n for n,e in zip(normal,expanded)) or any(
            not isfinite(r) or r<normal[i] for i,r in enumerate(car_expanded)):
        raise ValueError('Invalid joint sensitivity radii')
    configurations=reference_configurations(modes)
    envelope=tuple(max(a,b) for a,b in zip(expanded,car_expanded))+expanded[len(points):]
    cases=tuple(tuple(map(tuple,q)) for q in scenarios(all_points,accuracy))
    unique=tuple(dict.fromkeys((all_points,)+cases))
    base['uncertainty_scenarios_planned']=len(cases)
    # The former 3^N worst-case preflight rejected even normal domains.
    # Charge actual solver invocations instead, including optional proof,
    # recovery, verified traffic and exact-point solves. The independent
    # cooperative time budget still limits wall-clock work.
    edges=2*len(profiles['walking'].graph.edges)+len(profiles['car'].graph.edges)
    work_per_solve=max(1,edges*len(points))
    over_preflight=work_per_solve*len(unique)*(1 if fixed else 2)>SCENARIO_WORK_BUDGET
    # For resumable static layered searches the graph-size proxy can
    # overestimate actual work by orders of magnitude. Permit measured
    # accounting also for moving meetings, including all additional
    # endpoint proof and exact selected-point solves. These latter
    # searches are never reused as independent participant optima.
    # Charge setup on EVERY attempt (including cancelled solves) and
    # settled states on return; this remains a work proxy.
    regional=bool(over_preflight and allow_checkpoint and not traffic_sources
                  and _iter is None)
    if over_preflight and not regional:return unavailable('graph_too_large')
    attempt_work=max(1,work_per_solve//32) if regional else work_per_solve
    if attempt_work>SCENARIO_WORK_BUDGET:return unavailable('graph_too_large')
    base['uncertainty_work_accounting']='settled_plus_attempt_setup' if regional else 'profile_edge_proxy'
    work=solves=subsumed=hypothesis_solves=0
    native_center=None
    center_reused=False
    slice_seconds=max(time_budget,regional_time_budget) if regional and regional_time_budget is not None else time_budget
    deadline=clock()+max(0.,slice_seconds)
    def budget_cancel():
        check_cancelled(cancel)
        if clock()>=deadline:raise SensitivityBudgetExceeded()
        return False
    def charge(*,hypothesis=False,source_count=None):
        nonlocal work,solves,hypothesis_solves
        budget_cancel()
        units=attempt_work if source_count is None else max(1,ceil(attempt_work*source_count/len(points)))
        if work+units>SCENARIO_WORK_BUDGET:raise ScenarioWorkExceeded()
        work+=units
        if hypothesis:
            hypothesis_solves+=1
            base['uncertainty_hypothesis_solves']=hypothesis_solves
        else:solves+=1
        base.update(uncertainty_reference_solves=solves,uncertainty_work_units=work)
    def charge_result(result):
        nonlocal work
        if regional:
            work+=result.settled
            base['uncertainty_work_units']=work
            if work>SCENARIO_WORK_BUDGET:raise ScenarioWorkExceeded()
    geometry=RecoveryGeometryCache()
    caps=tuple(v if m=='walking' else max(v,CAR_CAP_KMH/3.6)
               for m,v in zip(modes,walking_mps))+((0.,) if fixed else ())
    open_nodes=tuple(open_nodes)
    signature=(coverage.keys,points,modes,tuple(walking_mps),accuracy,selected_point,
               selected_seconds,optimal_seconds,normal,expanded,car_expanded,
               all_points,open_nodes,unique,_iter,regional)
    if checkpoint is not None:
        if (not allow_checkpoint or traffic_sources or checkpoint.profiles is not profiles
                or checkpoint.signature!=signature):
            raise ValueError('Scenario checkpoint generation changed')
        work,solves,subsumed=checkpoint.work,checkpoint.solves,checkpoint.subsumed
        native_center=checkpoint.native_center
        center_reused=checkpoint.center_reused
        if center_reused:base['uncertainty_center_reused']=True
        seen=dict(checkpoint.seen)
        if (tuple(seen)!=unique[:len(seen)] or (not seen and not
                (regional and ((fixed and len(points)>1 and checkpoint.fixed_source_rows and checkpoint.fixed_source_stalled_slices)
                 or (not fixed and checkpoint.moving_rows and checkpoint.moving_stalled_slices))))):
            raise ValueError('Invalid completed scenario ledger')
        base.update(uncertainty_reference_solves=solves,uncertainty_reference_subsumed=subsumed,
                    uncertainty_work_units=work)
    else:seen={}
    initial_completed=len(seen)
    fixed_cache=None
    initial_cache_keys=set()
    stalled_slices=checkpoint.fixed_source_stalled_slices if checkpoint is not None else 0
    if regional and fixed and len(points)>1:
        from .multimodal_fixed_cache import FixedSourceCache
        fixed_cache=FixedSourceCache(profiles,checkpoint.fixed_source_rows if checkpoint is not None else ())
        fixed_cache.hits=checkpoint.fixed_source_hits if checkpoint is not None else 0
        fixed_cache.potential_hits=checkpoint.fixed_potential_hits if checkpoint is not None else 0
        initial_cache_keys=set(fixed_cache.rows)
        base['uncertainty_fixed_source_cache_hits']=fixed_cache.hits
        base['uncertainty_fixed_potential_hits']=fixed_cache.potential_hits
    moving_cache=None
    moving_initial_keys=set()
    moving_initial_sample=None
    moving_stalled=checkpoint.moving_stalled_slices if checkpoint is not None else 0
    if regional and not fixed:
        from .multimodal_scenario_cache import ScenarioSolveCache
        if checkpoint is not None and checkpoint.moving_rows and (len(seen)>=len(unique) or checkpoint.moving_sample!=unique[len(seen)]):
            raise ValueError('Moving sample checkpoint changed')
        moving_cache=ScenarioSolveCache(profiles,checkpoint.moving_sample if checkpoint is not None else None,
                                        checkpoint.moving_rows if checkpoint is not None else (),
                                        checkpoint.moving_hits if checkpoint is not None else 0)
        moving_initial_keys=set(moving_cache.rows)
        moving_initial_sample=moving_cache.sample
        base['uncertainty_moving_cache_hits']=moving_cache.hits
    def solve_complete(problem,*,cancel):
        result=moving_cache.solve(problem,charge=charge,charge_result=charge_result,cancel=cancel)
        base['uncertainty_moving_cache_hits']=moving_cache.hits
        return result
    try:
        # Check each distinct coordinate once, including the nominal
        # center even when all requested ring points happen to be valid.
        for i,p in (() if seen else dict.fromkeys((i,p) for q in unique for i,p in enumerate(q))):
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
            nonlocal subsumed,native_center,center_reused
            budget_cancel()
            if moving_cache is not None:moving_cache.begin(q)
            target=q[-1] if fixed else None
            mobile=q[:-1] if fixed else q
            # Recompute frontier clearances for perturbed coordinates.
            # Do not reuse the nominal candidate's clearance tuple.
            candidates=coverage.candidates(q,caps)
            kw=dict(car_expanded_radii=car_expanded,target_point=target,clean=True,
                candidates=candidates,open_nodes=open_nodes,traffic_sources=traffic_sources,cancel=budget_cancel)
            represented=set()
            if _iter is not None:
                # Independent exhaustive/injected reference for regressions.
                branches=tuple(_iter(profiles,coverage,mobile,modes,walking_mps,normal,expanded,**kw))
            else:
                plan=(reusable_static_center(center_plan,profiles,coverage,mobile,modes,walking_mps,
                            normal,expanded,car_expanded,target)
                      if not traffic_sources and q==all_points else None)
                if plan is not None:
                    center_reused=True
                    base['uncertainty_center_reused']=True
                    base.setdefault('uncertainty_reference_solves',0)
                else:
                    plan=plan_joint_domains(profiles,coverage,mobile,modes,walking_mps,normal,expanded,
                        **kw,max_branches=len(configurations),tolerance=0.,physical_geometry=False,
                        factor_normal=True,_disable_floor_pruning=True,
                        _geometry_cache=geometry,_charge_solve=charge,
                        _charge_result=charge_result if regional else None,
                        _fixed_source_cache=fixed_cache,
                        _solve_complete=solve_complete if moving_cache is not None else None)
                if fixed_cache is not None:
                    base['uncertainty_fixed_source_cache_hits']=fixed_cache.hits
                    base['uncertainty_fixed_potential_hits']=fixed_cache.potential_hits
                branches=plan.branches;represented=set(plan.normal_subsumed)
                if plan.deferred or set(plan.pruned)!=represented:return None
                # Count represented rows only when the whole sample finishes.
            evaluated={b.reference_modes for b in branches}
            if (len(evaluated)!=len(branches) or evaluated&represented
                    or evaluated|represented!=set(configurations)
                    or any(b.reference.pending for b in branches)):
                return None
            pending,_,_=joint_gps_frontier(profiles['car'],branches,open_nodes,candidates,cancel=budget_cancel)
            if pending:return None
            feasible=tuple(b for b in branches if b.feasible)
            if not feasible:return None
            if _iter is None and q==all_points:
                native=next((b for b in feasible if b.reference_modes==modes),None)
                if native is not None and native.reference.stage==1 and not native.reference.recovered:
                    native_center=native.lifted.problem
            def verified(problem):
                charge()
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
            if fixed:
                subsumed+=len(represented)
                base['uncertainty_reference_subsumed']=subsumed
                return best.travel_seconds,best.travel_seconds,best.point,winner.reference.stage>1
            at=[]
            # Native exact containment means that a second selected-point
            # solve of a normal subset cannot improve the native result.
            # Apply this only to real static problems, not injected or
            # changing traffic models. Fall back if native has no witness.
            native=None;native_has_witness=False
            if _iter is None and not traffic_sources:
                from .multimodal_joint_recovery import _contains_lifted_domain
                native=next((b for b in feasible if b.reference_modes==modes),None)
                if native is not None:feasible=(native,)+tuple(b for b in feasible if b is not native)
            for b in feasible:
                if (native_has_witness and b is not native
                        and _contains_lifted_domain(native.lifted.problem,b.lifted.problem)):
                    continue
                budget_cancel()
                # Attach to the identical physical target identity, not
                # an independently snapped or merely coincident road.
                local=at_exact_point(b.lifted.problem,selected_point,targets)
                if traffic_sources:route=verified(local)
                elif moving_cache is not None:route=solve_complete(local,cancel=budget_cancel)
                else:
                    charge()
                    route=local.solve(profiles,cancel=budget_cancel)
                    if regional:charge_result(route)
                if route.routes and isfinite(route.travel_seconds):
                    at.append(route.travel_seconds)
                    if b is native:native_has_witness=True
            if not at:return None
            subsumed+=len(represented)
            base['uncertainty_reference_subsumed']=subsumed
            return min(at),best.travel_seconds,best.point,winner.reference.stage>1
        center=seen.get(all_points)
        if center is None:center=sample(all_points)
        if center is None:return unavailable('incomplete_scenarios',1)
        # Exact nominal reproduction is a prerequisite. A refined or
        # budget-limited incumbent may not be reproduced by this finite
        # sampling model. Do not mask that mismatch with a delta shift.
        numeric_margin=max(1e-6,1e-10*selected_seconds)
        if any(not isfinite(v) or abs(v-expected)>numeric_margin
               for v,expected in zip(center[:2],(selected_seconds,optimal_seconds))):
            return unavailable('incomplete_scenarios',1)
        seen[all_points]=center
        for q in unique[1:]:
            if q in seen:continue
            value=sample(q)
            if value is None:return unavailable('incomplete_scenarios',1)
            seen[q]=value
        budget_cancel()
        values=tuple(seen[q] for q in cases)
        # Numerical noise alone must not round up to one second of
        # GPS uncertainty, especially for the exact zero-accuracy case.
        def deviation(t,reference=selected_seconds):
            delta=abs(t-reference)
            return 0. if delta<=numeric_margin else delta
        costs=(selected_seconds,center[0],*(v[0] for v in values))
        opts=(optimal_seconds,center[1],*(v[1] for v in values))
        # Occupancy sensitivity is separate from GPS variation. It is
        # optional, at the nominal coordinates and the published target,
        # not a probability or a bound on all conditional recovery roots.
        # If the shared budget is exhausted, preserve the complete GPS
        # result and report no partial hypothesis table.
        if _iter is None and 'taxi' in modes:
            base['uncertainty_hypothesis_status']='native_normal_unavailable'
            base['uncertainty_hypothesis_scope']=(
                'native_normal_verified_traffic_at_selected_target' if traffic_sources
                else 'native_normal_static_at_selected_target')
            if native_center is not None:
                try:
                    budget_cancel()
                    local=native_center if fixed else at_exact_point(native_center,selected_point,targets)
                    times=native_hypothesis_times(profiles,local,
                        traffic_model=traffic_model if traffic_sources else None,
                        charge=lambda:charge(hypothesis=True),charge_result=charge_result if regional else None,
                        cancel=budget_cancel)
                    budget_cancel()
                    base.update(uncertainty_hypothesis_seconds=times,
                                uncertainty_hypothesis_status='estimated' if all(
                                    r is None or r['difference_seconds'] is not None for r in times)
                                else 'incomplete_hypotheses')
                except SensitivityBudgetExceeded:
                    base['uncertainty_hypothesis_status']='time_limit'
                except ScenarioWorkExceeded:
                    base['uncertainty_hypothesis_status']='graph_too_large'
        # Count original deterministic scenarios, but solve each unique
        # coordinate tuple once. Include the center in every range.
        return dict(base,uncertainty_status='estimated',
            meeting_accuracy_m=ceil(accuracy[-1] if fixed else max(distance(selected_point,v[2]) for v in seen.values())),
            time_uncertainty_seconds=ceil(max(map(deviation,costs))),
            optimal_time_uncertainty_seconds=ceil(max(deviation(v,optimal_seconds) for v in opts)),
            sampled_earliest_seconds=round(min(costs),2),sampled_latest_seconds=round(max(costs),2),
            uncertainty_scenarios=len(cases),uncertainty_recovered_scenarios=sum(int(v[3]) for v in values),
            uncertainty_unique_scenarios=len(unique),uncertainty_reference_configurations=len(configurations),
            uncertainty_completed_unique_scenarios=len(unique),uncertainty_local_pending=False)
    except SensitivityBudgetExceeded:
        if fixed_cache is not None:
            base['uncertainty_fixed_source_cache_hits']=fixed_cache.hits
            base['uncertainty_fixed_potential_hits']=fixed_cache.potential_hits
        if moving_cache is not None:base['uncertainty_moving_cache_hits']=moving_cache.hits
        result=unavailable('time_limit')
        if seen:result['uncertainty_completed_unique_scenarios']=len(seen)
        # Regional fixed-goal work can finish a participant before the
        # entire scenario fits. Persist that exact witness, not a partial
        # search or a partial range. Bound cache-only progress to two
        # consecutive slices to avoid cycling on LRU eviction.
        completed=len(seen)>initial_completed
        new_source=bool(fixed_cache is not None and set(fixed_cache.rows)-initial_cache_keys)
        source_progress=new_source and stalled_slices<2
        # Only the next unfinished sample can be replayed. A completed
        # sample's witnesses need not occupy the bounded replay cache.
        moving_current=bool(moving_cache is not None and len(seen)<len(unique)
                            and moving_cache.sample==unique[len(seen)])
        moving_new=bool(moving_current and (set(moving_cache.rows)-
                        (moving_initial_keys if moving_cache.sample==moving_initial_sample else set())))
        moving_progress=moving_new and moving_stalled<4
        if allow_checkpoint and not traffic_sources and (completed or source_progress or moving_progress):
            result.update(uncertainty_local_pending=True,uncertainty_completed_unique_scenarios=len(seen),
                          _scenario_checkpoint=ScenarioCheckpoint(profiles,signature,tuple(seen.items()),
                                                                  work,solves,subsumed,native_center,center_reused,
                                                                  fixed_cache.snapshot() if fixed_cache is not None else (),
                                                                  fixed_cache.hits if fixed_cache is not None else 0,
                                                                  0 if completed else stalled_slices+1,
                                                                  fixed_cache.potential_hits if fixed_cache is not None else 0,
                                                                  moving_cache.sample if moving_current else None,
                                                                  moving_cache.snapshot() if moving_current else (),
                                                                  moving_cache.hits if moving_cache is not None else 0,
                                                                  0 if completed else moving_stalled+1 if moving_progress else 0))
        return result
    except ScenarioWorkExceeded:
        return unavailable('graph_too_large')
