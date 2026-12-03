"""AP13 joint conditional-domain ledger and shared traffic scheduling.

Finite candidate times are upper witnesses, never continuous-domain lower
bounds. Keep complete branch identities and geometric floors even when a
branch is not solved. Only compare traffic witnesses on one final snapshot.
"""
from dataclasses import dataclass,field,replace
from math import inf, isfinite

from .cancellation import check_cancelled
from .multimodal_joint_recovery import (JointRecoveryBranch, iter_joint_recoveries,
                                        lift_reference_problem, reference_configurations, reference_lower_bounds, normal_domain_dominance,
                                        partial_normal_subsumed)
from .multimodal_adapters import prepare_local_problem
from .traffic.multimodal import refine,SharedTrafficCosts,SharedTrafficSolves


@dataclass(frozen=True, slots=True)
class StaticBranchRecord:
    """An evaluated static row, not a route that can be published or refined.

    Its finite time is a historical upper witness in the identical
    generation, never a lower bound. Keep GPS/domain/frontier metadata
    even for failed references. Full witnesses live in other ledger rows.
    """
    reference_modes: tuple
    reference: object
    feasible: bool
    finite_seconds: float
    lifted: None = None


@dataclass(frozen=True, slots=True)
class JointPlan:
    configurations: tuple
    branches: tuple
    floors: tuple
    deferred: tuple
    pruned: tuple
    solves: int
    cache_hits: int
    continuous_bounds: object = None
    static_refinement: object = None
    # Opaque caller-owned identity for one immutable solver generation.
    resume_token: object = field(default=None,repr=False,compare=False)
    resume_profiles: object = field(default=None,repr=False,compare=False)
    resume_inputs: object = field(default=None,repr=False,compare=False)
    replay_static: bool = field(default=False,repr=False,compare=False)
    # Subset of pruned rows: represented by the native normal domain,
    # not discarded by their geometric floors.
    normal_subsumed: tuple = ()

    @property
    def native(self):
        return next((b.reference for b in self.branches if b.reference_modes==self.configurations[0]),None)

    @property
    def best(self):
        return min((b for b in self.branches if b.feasible and b.lifted is not None),
                   key=lambda b:b.lifted.result.travel_seconds,default=None)

    @property
    def global_lower_seconds(self):
        return min((v for _,v in self.floors),default=0.)

    @property
    def unresolved(self):
        return self.deferred+tuple(b.reference_modes for b in self.branches if not b.feasible or b.reference.pending)


def compact_static_boundaries(plan):
    """Drop redundant prefix-label arrays on a static runtime ledger.

    Keep the finite winner's full labels. Other results retain their
    route witnesses, cutoffs, recovery domains and problems. A missing
    boundary array is NOT proof that there are no open nodes: consumers
    must use geographic_proof with the full open index and its geometric
    fallback, never first_attachment_lower directly on compacted rows.
    Traffic refinement is deliberately outside this policy.
    """
    winner=plan.best
    keep=winner.lifted.result if winner is not None else None
    def compact(outcome):
        if outcome is None:return None
        result=outcome.result
        if result is None or result is keep or not result.boundary:return outcome
        return replace(outcome,result=replace(result,boundary=()))
    rows=[]
    for b in plan.branches:
        reference=compact(b.reference)
        lifted=reference if b.lifted is b.reference else compact(b.lifted)
        rows.append(b if reference is b.reference and lifted is b.lifted else
                    replace(b,reference=reference,lifted=lifted))
    # Call before constructing sampled refinement candidates so that they
    # cannot retain all the original branch objects through their payload.
    return replace(plan,branches=tuple(rows))


def compact_static_ledger(plan,*,max_full=5,protected=()):
    """Bound retained full static branches, not the evaluated domain.

    Always retain the finite winner, plus up to max_full-1 candidates
    ordered by their independent floor and then finite time. Newly
    evaluated branches must have had their opportunity for optional
    refinement before this call. No compact record is a solver input.
    Any already improved sampled witness is retained separately by the
    plan's static_refinement. All omitted continuous alternatives stay
    in the independent bounds; this is a memory/work policy, not pruning.
    """
    if type(max_full) is not int or max_full<1:raise ValueError('Invalid full branch retention')
    winner=plan.best
    floors=dict(plan.floors)
    candidates=sorted((b for b in plan.branches if b.feasible and b.lifted is not None
                       and b is not winner),
                      key=lambda b:(floors[b.reference_modes],b.lifted.result.travel_seconds))
    available={b.reference_modes for b in candidates}
    keep=set(protected)&available
    if winner is not None:keep.add(winner.reference_modes)
    if len(keep)>max_full:raise ValueError('Too many protected static witnesses')
    for b in candidates:
        if len(keep)>=max_full:break
        keep.add(b.reference_modes)
    rows=[]
    for b in plan.branches:
        if isinstance(b,StaticBranchRecord) or b.reference_modes in keep:
            rows.append(b);continue
        seconds=b.lifted.result.travel_seconds if b.feasible else inf
        rows.append(StaticBranchRecord(b.reference_modes,
            replace(b.reference,problem=None,result=None),b.feasible,seconds))
    return replace(plan,branches=tuple(rows))


def plan_joint_domains(profiles,coverage,points,modes,walking_mps,normal_radii,expanded_radii,
                       *,car_expanded_radii,target_point=None,traffic_sources=(),
                       tolerance=0.,max_branches=5,physical_geometry=False,cancel=None,
                       previous=None,resume_token=None,factor_normal=False,_disable_floor_pruning=False,**kwargs):
    """Native, all-Car and all-Walking references first, then mixed cases.

    Keep every configuration's geometry floor, including pruned, failed
    and unexamined references. AP9 finite optima cannot replace these.
    Pure-mode references are pruned only by strict dominance, not by
    tolerance. A static incumbent may prune only without traffic. With
    traffic, keep alternative branches alive even if the native static
    route is already excellent, except for proven normal-domain containment.
    Never union conditional per-person recovery roots.
    A continuation evaluates at most max_branches NEW configurations.
    Its caller must keep the graph, coverage, candidate/open-node sets,
    eligibility and costs immutable for the lifetime of resume_token.
    Prior witnesses and exclusions are reusable only in that generation.
    Bounds and static refinements are deliberately not carried forward.
    Solve and cache-hit counts are cumulative across continuation batches.
    The recovery policy itself is the existing static policy; this is not
    yet a proof of its stability under map expansion or rematching.
    """
    if type(max_branches) is not int or max_branches<1 or not isfinite(tolerance) or tolerance<0:
        raise ValueError('Invalid joint domain budget')
    if _disable_floor_pruning and (previous is not None or resume_token is not None):
        raise ValueError('Unpruned comparison cannot resume a production ledger')
    points=tuple(map(tuple,points));modes=tuple(modes);walking_mps=tuple(walking_mps)
    normal=tuple(normal_radii);expanded=tuple(expanded_radii);car_expanded=tuple(car_expanded_radii)
    traffic_sources=frozenset(traffic_sources)
    configurations=reference_configurations(modes)
    floors=reference_lower_bounds(points,modes,walking_mps,normal,expanded,car_expanded,target_point=target_point)
    if not physical_geometry:floors=dict.fromkeys(configurations,0.)
    first=tuple(dict.fromkeys((modes,tuple('car' if m=='taxi' else m for m in modes),
                               tuple('walking' if m=='taxi' else m for m in modes))))
    order=first+tuple(sorted((r for r in configurations if r not in first),key=floors.__getitem__))
    signature=None if resume_token is None else (
        points,modes,walking_mps,normal,expanded,car_expanded,
        None if target_point is None else tuple(target_point),traffic_sources,
        tolerance,physical_geometry,coverage.keys,bool(factor_normal))
    branches=[];deferred=[];pruned=[];upper=inf;stats={'solves':0,'cache_hits':0}
    completed=set();normal_subsumed=[]
    try_factor=bool(factor_normal and previous is None and modes.count('taxi')>=2
        and max_branches>=len(first) and kwargs.get('clean',True) and not kwargs.get('defer_wide',False)
        and all(kwargs.get(k) is None for k in ('overlay','allowed_arcs','stop_ranges')))
    if previous is not None:
        if (resume_token is None or previous.resume_token is not resume_token
                or previous.resume_profiles is not profiles
                or previous.resume_inputs!=signature or previous.configurations!=configurations
                or previous.floors!=tuple(floors.items())):
            raise ValueError('Joint continuation generation changed')
        branches=list(previous.branches);pruned=list(previous.pruned)
        normal_subsumed=list(previous.normal_subsumed)
        rows=[b.reference_modes for b in branches]+pruned+list(previous.deferred)
        if len(rows)!=len(configurations) or set(rows)!=set(configurations):
            raise ValueError('Invalid joint continuation ledger')
        completed={b.reference_modes for b in branches}|set(pruned)
        if previous.best is not None:upper=previous.best.lifted.result.travel_seconds
        stats={'solves':previous.solves,'cache_hits':previous.cache_hits}
    initial_count=len(branches)
    def admit(row):
        if row in completed:return False
        if row in normal_subsumed:
            pruned.append(row);return False
        # The pure-mode references enforce strict dominance, not merely
        # dominance within the user's optimization tolerance.
        threshold=upper if row in first else upper-tolerance
        if (not _disable_floor_pruning and not traffic_sources and isfinite(upper)
                and floors[row]>=threshold and not (try_factor and row in first)):
            pruned.append(row);return False
        if len(branches)-initial_count>=max_branches:
            deferred.append(row);return False
        return True
    for branch in iter_joint_recoveries(profiles,coverage,points,modes,walking_mps,normal,expanded,
              car_expanded_radii=car_expanded,target_point=target_point,traffic_sources=traffic_sources,
              cancel=cancel,_order=order,_admit=admit,_stats=stats,_previous_branches=tuple(branches),**kwargs):
        branches.append(branch)
        if branch.feasible:
            value=branch.lifted.result.travel_seconds
            if floors[branch.reference_modes]>value+1e-7:raise ValueError('Joint geometry exceeds feasible witness')
            upper=min(upper,value)
        if try_factor and len(branches)==len(first):
            if normal_domain_dominance(profiles,branches,modes,normal,cancel=cancel,stats=stats,
                                       before_solve=kwargs.get('_charge_solve'),after_solve=kwargs.get('_charge_result'),
                                       solve_complete=kwargs.get('_solve_complete')):
                normal_subsumed.extend(row for row in configurations if row not in first)
            else:
                normal_subsumed.extend(partial_normal_subsumed(profiles,branches,modes,normal,cancel=cancel,stats=stats,
                                                                   before_solve=kwargs.get('_charge_solve'),after_solve=kwargs.get('_charge_result'),
                                                                   solve_complete=kwargs.get('_solve_complete')))
            try_factor=False
    return JointPlan(configurations,tuple(branches),tuple(floors.items()),tuple(deferred),tuple(pruned),stats['solves'],stats['cache_hits'],
                     resume_token=resume_token,resume_profiles=profiles if resume_token is not None else None,
                     resume_inputs=signature if resume_token is not None else None,
                     replay_static=bool(resume_token is not None and
                         all(kwargs.get(k) is None for k in ('overlay','allowed_arcs','stop_ranges'))
                         and (previous is None or previous.replay_static)),
                     normal_subsumed=tuple(normal_subsumed))


@dataclass(frozen=True, slots=True)
class BranchTraffic:
    branch: object
    traffic: object
    witness_items: tuple
    used_expiries: tuple
    snapshot: int

    @property
    def verified(self):return bool(self.traffic.upper.routes)

    @property
    def result(self):
        return self.traffic.upper if self.verified else self.traffic.nominal


@dataclass(frozen=True, slots=True)
class JointTraffic:
    chosen: BranchTraffic | None
    evaluated: tuple
    global_lower_seconds: float
    unresolved: tuple


class _SnapshotVersion:
    """Identity comparison with live references, immune to reused object IDs."""
    def __init__(self):self.entries={};self.generation=0

    def read(self,run):
        if len(self.entries)!=len(run.snapshot) or any(self.entries.get(k) is not v for k,v in run.snapshot.items()):
            self.entries=dict(run.snapshot);self.generation+=1
        return self.generation


def restore_traffic_window(plan,profiles,selected_modes,*,resume_token,open_nodes=(),
                           max_branches=5,cancel=None):
    """Materialize selected archived rows on their original static graph.

    A caller must own the same immutable generation token as the static
    planner. Only the unoverlaid baseline can be reconstructed by this
    function. A successful reference is replayed with its exact recorded
    conditional domain, not by repeating or widening GPS recovery.
    Neither the archive nor a prior traffic result is a dynamic witness.
    Return a temporary plan; do not retain all reconstructed rows in the
    persistent ledger. Use its selected_modes for the traffic comparison.
    """
    if (resume_token is None or plan.resume_token is not resume_token
            or plan.resume_profiles is not profiles or not plan.replay_static):
        raise ValueError('Invalid traffic replay generation')
    points,modes,foot,_,_,_,target,traffic,_,_,_,_=plan.resume_inputs
    if not traffic:raise ValueError('Traffic replay requires traffic sources')
    selected=tuple(selected_modes)
    if (type(max_branches) is not int or max_branches<1 or not selected
            or len(selected)>max_branches or len(set(selected))!=len(selected)):
        raise ValueError('Invalid replay window')
    eligible={b.reference_modes:b for b in plan.branches if b.feasible}
    if any(row not in eligible for row in selected):
        raise ValueError('Unknown or infeasible replay branch')
    zone_cache={}
    open_nodes=tuple(open_nodes)
    if target is not None:
        from .zone_approach import remember_approach
        for b in plan.branches:
            check_cancelled(cancel)
            p=b.reference.problem
            if p is None:continue
            for approach in p.target_approaches:
                if approach is not None and approach.car is profiles['car'] and approach.walk is profiles['walking'].graph:
                    remember_approach(zone_cache,approach)
    restored={}
    for row in selected:
        check_cancelled(cancel)
        b=eligible[row]
        if not isinstance(b,StaticBranchRecord):
            if b.lifted is None:raise ValueError('Missing full traffic branch')
            continue
        domain=b.reference.domain
        if domain is None or domain.radii!=b.reference.radii:
            raise ValueError('Missing archived recovery domain')
        strict=domain.strict_choices()
        if set(strict)!={i for i,m in enumerate(row) if m in ('car','taxi')}:
            raise ValueError('Incomplete archived strict GPS domain')
        ref_traffic=tuple(i for i in traffic if row[i]!='walking')
        problem=prepare_local_problem(profiles,points,row,foot,domain.radii[:len(points)],
            target_point=target,target_radius=domain.radii[-1] if target is not None else None,
            traffic_sources=ref_traffic,alternative_walk=domain.alternative_walk,
            strict_starts=strict,zone_cache=zone_cache,cancel=cancel)
        result=problem.solve(profiles,open_nodes=open_nodes,cancel=cancel)
        if not result.routes:raise ValueError('Archived reference is no longer feasible')
        reference=replace(b.reference,problem=problem,result=result)
        if row==modes:
            lifted=reference
        else:
            p=lift_reference_problem(problem,modes,traffic)
            r=p.solve(profiles,open_nodes=open_nodes,cancel=cancel)
            if not r.routes or r.travel_seconds>result.travel_seconds+max(1e-7,1e-12*result.travel_seconds):
                raise ValueError('Restored reference embedding failed')
            lifted=replace(reference,problem=p,result=r)
        if (not isfinite(b.finite_seconds) or
                abs(lifted.result.travel_seconds-b.finite_seconds)>max(1e-7,1e-12*b.finite_seconds)):
            raise ValueError('Archived finite travel time changed')
        restored[row]=JointRecoveryBranch(row,reference,lifted)
    check_cancelled(cancel)
    return replace(plan,branches=tuple(restored.get(b.reference_modes,b) for b in plan.branches))


def traffic_window(plan,*,cursor=0,protected=(),preferred=None,max_branches=5):
    """Select a bounded, rotating set of feasible static branch identities.

    Protected identities (e.g. the previous traffic winner and the best
    traffic-independent witness) consume the same budget as other rows.
    Their prior dynamic results are NOT reused. Scan the stable ledger
    order, skipping protected rows, so no unprotected row is starved by
    a permanently protected winner. The cursor is generation-local.
    This is work ordering, not a proof or a pruning decision.
    """
    if type(cursor) is not int or cursor<0 or type(max_branches) is not int or max_branches<1:
        raise ValueError('Invalid traffic branch window')
    eligible=tuple(b.reference_modes for b in plan.branches if b.feasible)
    if len(eligible)<=max_branches:return eligible,0
    selected=list(dict.fromkeys(row for row in protected if row in eligible))
    if len(selected)>=max_branches:
        raise ValueError('No rotating traffic branch slot')
    i=cursor%len(eligible)
    # First visit outstanding identities on this snapshot, then fill
    # spare slots in the normal cyclic order. Protected identities are
    # never displaced by this priority.
    passes=(None,) if preferred is None else (frozenset(preferred),None)
    for wanted in passes:
        for _ in eligible:
            row=eligible[i];i=(i+1)%len(eligible)
            if row not in selected and (wanted is None or row in wanted):
                selected.append(row)
            if len(selected)==max_branches:return tuple(selected),i
    return tuple(selected),i


async def refine_joint_domains(client,settings,run,matcher,execute,plan,profiles,*,
                               cache_only=False,allow_network=lambda:True,cancel=None,
                               open_nodes=(),before_fetch=None,previous_witness=(),independent_upper=None,
                               selected_modes=None,_refine=None):
    """Refine each evaluated recovery branch under one shared Run.

    Divide remaining request and iteration allowances between live branches
    without resetting the shared time/byte budget. A branch cannot consume
    the entire request allocation merely because it was visited first.
    After evidence growth, revisit stale branch results without network
    access. Only then select the fastest verified upper witness. Nominal
    routes cannot beat a verified witness in this selection. No finite
    optimistic traffic time is promoted to the continuous global floor.
    When a caller supplies a bounded branch window, all omitted feasible
    rows remain unresolved in this traffic comparison. No prior traffic
    result, including a protected winner, is carried into this call.
    """
    call=refine if _refine is None else _refine
    open_nodes=tuple(open_nodes);rows=[];versions=_SnapshotVersion()
    shared_costs=SharedTrafficCosts()
    shared_solves=SharedTrafficSolves()
    eligible={b.reference_modes:b for b in plan.branches if b.feasible and b.lifted is not None}
    if selected_modes is None:
        branches=tuple(eligible.values())
    else:
        selected_modes=tuple(selected_modes)
        if (len(set(selected_modes))!=len(selected_modes)
                or any(row not in eligible for row in selected_modes)
                or (eligible and not selected_modes)):
            raise ValueError('Invalid selected traffic branch window')
        branches=tuple(eligible[row] for row in selected_modes)
    selected_set={v.reference_modes for v in branches}
    omitted=tuple(b.reference_modes for b in plan.branches
                  if b.feasible and b.reference_modes not in selected_set)
    max_requests=run.max_requests;max_iterations=run.max_iterations
    floors=dict(plan.floors)
    async def evaluate(branch,*,cached,hint=()):
        check_cancelled(cancel)
        async def gate(candidate):return await before_fetch(branch,candidate)
        tr=await call(client,settings,run,matcher,execute,branch.lifted.problem,profiles,
                      cache_only=cached,allow_network=allow_network,cancel=cancel,
                      static_base=branch.lifted.result,open_nodes=open_nodes,
                      before_fetch=None if before_fetch is None else gate,previous_witness=hint,
                      shared_costs=shared_costs,shared_solves=shared_solves)
        check_cancelled(cancel)
        if independent_upper is not None:
            witness=independent_upper(branch)
            # Caller contract: route is valid in the lifted model and uses
            # no traffic-controlled operation; only the true upper changes.
            if witness is not None and witness.routes and (not tr.upper.routes or witness.travel_seconds<tr.upper.travel_seconds):
                tr=replace(tr,upper=witness)
        return BranchTraffic(branch,tr,tuple(run.witness_items),tuple(run.used_expiries),versions.read(run))
    try:
        for i,branch in enumerate(branches):
            remaining=len(branches)-i
            # Round up so an existing budget of one can make progress.
            run.max_requests=run.requests+(max(0,max_requests-run.requests)+remaining-1)//remaining
            run.max_iterations=run.iterations+(max(0,max_iterations-run.iterations)+remaining-1)//remaining
            # Only a physical/continuous floor can suppress network work
            # for a branch. Its finite optimistic solve is NOT such a floor.
            # A previously verified upper counts only on the current
            # immutable snapshot. The final pass still rechecks stale rows.
            generation=versions.read(run)
            incumbent=min((r.result.travel_seconds for r in rows
                           if r.verified and r.snapshot==generation),default=inf)
            dominated=(isfinite(incumbent) and floors[branch.reference_modes]>=incumbent)
            rows.append(await evaluate(branch,cached=cache_only or dominated,
                                       hint=previous_witness if i==0 else ()))
    finally:
        run.max_requests=max_requests;run.max_iterations=max_iterations
    final=versions.read(run)
    for i,row in enumerate(rows):
        if row.snapshot!=final:
            rows[i]=await evaluate(row.branch,cached=True)
            if versions.read(run)!=final:raise ValueError('Pinned traffic snapshot changed during final comparison')
    chosen=min((r for r in rows if r.result is not None and r.result.routes),
               key=lambda r:(not r.verified,r.result.travel_seconds),default=None)
    if chosen is not None:
        # Losing traffic alternatives may become faster after expiry,
        # including when the winning route is entirely pedestrian.
        run.witness_items=tuple(dict.fromkeys(chosen.witness_items+tuple(k for r in rows for k in r.witness_items)))[:max_requests]
        run.used_expiries=tuple(sorted({t for r in rows for t in r.used_expiries}))
        if chosen.result.travel_seconds+1e-7<plan.global_lower_seconds:
            raise ValueError('Joint geometry exceeds traffic witness')
    from .logutil import DetailLogger
    DetailLogger(__name__).debug('TAXI joint reuse topology_hits=%d solve_hits=%d solves=%d',
        shared_solves.topology_hits,shared_solves.hits,shared_solves.solves)
    unresolved=tuple(dict.fromkeys(plan.unresolved+omitted+tuple(r.branch.reference_modes for r in rows if not r.verified)))
    return JointTraffic(chosen,tuple(rows),plan.global_lower_seconds,unresolved)
