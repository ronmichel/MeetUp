"""Conditional joint recovery alternatives for Taxi.

A branch is a complete reference-mode configuration and its staged
recovery outcome. Recovery failure is a joint condition, but proven normal subdomains
can be factored exactly. Keep the remaining branch identities through
static and traffic optimization.
"""
from collections import OrderedDict
from dataclasses import dataclass, replace
from itertools import product
from math import inf, isfinite

from .cancellation import check_cancelled
from .multimodal import Attachment, Layer
from .bounds import joint_geometric_lower_seconds
from .driving import CAR_CAP_KMH
from .multimodal_recovery import RecoveryOutcome, recover


@dataclass(frozen=True, slots=True)
class JointRecoveryBranch:
    reference_modes: tuple
    reference: RecoveryOutcome
    lifted: RecoveryOutcome | None

    @property
    def feasible(self):
        return self.lifted is not None and self.lifted.feasible


def reference_configurations(modes):
    """Native first; then every joint replacement of Taxi by Car/Walking."""
    modes=tuple(modes)
    if not 1<=len(modes)<=4 or any(m not in ('walking','car','taxi') for m in modes):
        raise ValueError('Invalid reference modes')
    options=tuple(('taxi','walking','car') if m=='taxi' else (m,) for m in modes)
    return tuple(sorted(product(*options),key=lambda row:sum(a!=b for a,b in zip(row,modes))))


def lift_reference_problem(problem,modes,traffic_sources):
    """Embed a feasible reference problem without inventing GPS roots.

    A pure walking reference contributes its charged walking attachments.
    A pure car reference contributes exactly its strict GPS starts and
    mapped car targets. These are tagged with their original layer. A
    fixed zone keeps the reference's actual pedestrian egress witness.
    Other sources remain unchanged. No two branches are ever unioned.
    """
    modes=tuple(modes);traffic_sources=frozenset(traffic_sources)
    if len(problem.sources)!=len(modes):
        raise ValueError('Invalid reference dimension')
    sources=[]
    targets=None if problem.target_attachments is None else list(problem.target_attachments)
    for i,(source,mode) in enumerate(zip(problem.sources,modes)):
        if source.mode==mode:
            sources.append(source)
            continue
        if mode!='taxi' or source.mode not in ('walking','car'):
            raise ValueError('Reference is not a Taxi replacement')
        if source.mode=='walking':
            sources.append(replace(source,mode='taxi',traffic=i in traffic_sources))
        else:
            car_starts=tuple(replace(a,layer=Layer.DRIVE) for a in source.starts)
            car_targets=() if targets is None else tuple(replace(a,layer=Layer.DRIVE) for a in targets[i])
            if targets is not None:targets[i]=()
            sources.append(replace(source,mode='taxi',starts=(),car_starts=car_starts,
                                   car_targets=car_targets,traffic=i in traffic_sources))
    return replace(problem,sources=tuple(sources),
                   target_attachments=None if targets is None else tuple(targets))


class NormalDominanceBudgetExceeded(Exception):
    """Optional normal-domain factoring must not block recovery."""


def _contains_lifted_domain(native,other):
    """Exact source-wise containment, including target namespaces.

    Every lifted reference uses only one of the source's normal modes.
    Candidate transfer cuts are a monotone union of these attachments.
    Mapped zone approach geometry is source-local and must be identical.
    """
    if (native.origins!=other.origins or native.target_point!=other.target_point
            or native.geometric!=other.geometric or len(native.sources)!=len(other.sources)):
        return False
    for a,b in zip(native.sources,other.sources):
        if (replace(a,starts=(),car_starts=(),car_targets=())!=
                replace(b,starts=(),car_starts=(),car_targets=())):
            return False
        if not (set(b.starts)<=set(a.starts) and set(b.car_starts)<=set(a.car_starts)
                and set(b.car_targets)<=set(a.car_targets)):
            return False
    if native.target_attachments is None or other.target_attachments is None:
        return native.target_attachments is other.target_attachments
    if len(native.target_attachments)!=len(other.target_attachments):return False
    if not all(set(b)<=set(a) for a,b in zip(native.target_attachments,other.target_attachments)):
        return False
    return (len(native.target_approaches)==len(other.target_approaches) and
            all(b is None or a is b for a,b in zip(native.target_approaches,other.target_approaches)))


def _node_terminal_problem(profiles,problem,node,point):
    """A real shared OSM vertex, never a new zero-cost GPS connector."""
    targets=[]
    for source in problem.sources:
        if source.mode not in ('walking','car'):return None
        p=profiles[source.mode]
        if p.graph.nodes.get(node)!=point or node not in p.stops:return None
        aa=[]
        for j in p.graph.incidence.get(node,()):
            if p.target_edges is not None and j not in p.target_edges:continue
            if not p.by_edge.get(j):continue
            e=p.graph.edges[j]
            aa.append(Attachment(j,0. if e.u==node else 1.,0.))
        if not aa:return None
        targets.append(tuple(aa))
    return replace(problem,target_point=point,target_attachments=tuple(targets),target_approaches=())


def normal_domain_dominance(profiles,branches,modes,normal,*,cancel=None,
                            time_budget=.75,clock=None,stats=None,before_solve=None,after_solve=None,solve_complete=None):
    """Prove that every joint reference stays in its normal domain.

    For a fixed destination, feasibility of both pure replacements proves
    feasibility of their arbitrary independent combinations. For moving
    participants, require a common *original OSM vertex* reachable in both
    pure replacement problems. A coordinate match alone is insufficient.
    The native Taxi problem must contain both lifted domains exactly.
    Therefore it also contains each mixed normal reference's starts,
    targets and transfer cuts. This is finite-domain dominance, not a
    continuous/geographic certificate. Traffic can subsequently change
    costs but cannot create a new static recovery domain in this model.
    If anything is missing or the optional proof exceeds its budget, keep
    the existing enumerator. No recovery radius is enlarged by this proof.
    """
    from time import monotonic
    clock=monotonic if clock is None else clock
    modes=tuple(modes);normal=tuple(normal)
    if modes.count('taxi')<2:return False
    car_modes=tuple('car' if m=='taxi' else m for m in modes)
    walk_modes=tuple('walking' if m=='taxi' else m for m in modes)
    by_mode={b.reference_modes:b for b in branches}
    rows=tuple(by_mode.get(m) for m in (modes,car_modes,walk_modes))
    if any(b is None or not b.feasible or b.reference.stage!=1
           or b.reference.pending or b.reference.recovered or b.reference.radii!=normal
           or b.reference.problem is None or b.lifted is None for b in rows):
        return False
    native,car,walk=rows
    p=native.lifted.problem
    if not all(_contains_lifted_domain(p,b.lifted.problem) for b in (car,walk)):
        return False
    if any(native.lifted.result.travel_seconds>
           b.lifted.result.travel_seconds+1e-7 for b in (car,walk)):
        return False
    if p.target_point is not None:return True
    # Closest eligible original endpoint of the pure Car witness's
    # terminal road. Validate both pure problems at the SAME vertex.
    # A failed proposal invokes the ordinary fallback.
    from .routing import distance
    road=profiles['car'];walking=profiles['walking']
    stop=next((r.car_stop for s,r in zip(car.reference.problem.sources,car.reference.result.routes)
               if s.mode=='car' and r.car_stop is not None),None)
    if stop is None:return False
    edge=road.graph.edges[stop[0]]
    common=[n for n in (edge.u,edge.v) if n>=0 and n in road.stops and n in walking.stops
            and walking.graph.nodes.get(n)==road.graph.nodes[n]]
    if not common:return False
    node=min(common,key=lambda n:(distance(road.graph.nodes[n],car.reference.result.point),n))
    point=road.graph.nodes[node]
    deadline=clock()+max(0.,time_budget)
    def bounded():
        check_cancelled(cancel)
        if clock()>=deadline:raise NormalDominanceBudgetExceeded()
        return False
    try:
        for b in (car,walk):
            bounded()
            local=_node_terminal_problem(profiles,b.reference.problem,node,point)
            if local is None:return False
            if stats is not None:stats['solves']+=1
            if solve_complete is not None:r=solve_complete(local,cancel=bounded)
            else:
                if before_solve is not None:before_solve()
                r=local.solve(profiles,cancel=bounded)
                if after_solve is not None:after_solve(r)
            if not r.routes:return False
        bounded()
    except NormalDominanceBudgetExceeded:
        return False
    return True


def _original_meeting_node(profiles,outcome):
    """Check a pure reference's actual route terminals, not nearby geometry."""
    if outcome.problem.target_point is not None:return None
    point=outcome.result.point;nodes=set()
    for source,route in zip(outcome.problem.sources,outcome.result.routes):
        if source.mode=='car':
            if route.car_stop is None:return None
            j,f=route.car_stop
        elif source.mode=='walking':
            if route.steps:
                last=route.steps[-1]
                j,f=last.edge,last.end
            else:
                j,f=route.start.edge,route.start.fraction
        else:return None
        p=profiles[source.mode]
        e=p.graph.edges[j]
        node=e.u if f==0. else e.v if f==1. else None
        if node is None or node<0 or node not in p.stops or p.graph.nodes[node]!=point:
            return None
        nodes.add(node)
    return next(iter(nodes)) if len(nodes)==1 else None


def _reachable_original_terminal(profiles,outcome,*,cancel=None,before_solve=None,after_solve=None,stats=None,solve_complete=None):
    """Prove common normal feasibility at a real endpoint of a route."""
    if _original_meeting_node(profiles,outcome) is not None:return True
    problem=outcome.problem
    if not outcome.result.routes:return False
    source=problem.sources[0];route=outcome.result.routes[0]
    if source.mode=='car':
        if route.car_stop is None:return False
        j,_=route.car_stop
    elif source.mode=='walking':
        j=route.steps[-1].edge if route.steps else route.start.edge
    else:return False
    p=profiles[source.mode];e=p.graph.edges[j]
    from .routing import distance
    nodes=sorted({n for n in (e.u,e.v) if n>=0 and n in p.stops},
                 key=lambda n:(distance(p.graph.nodes[n],outcome.result.point),n))
    for node in nodes:
        check_cancelled(cancel)
        local=_node_terminal_problem(profiles,problem,node,p.graph.nodes[node])
        if local is None:continue
        if stats is not None:stats['solves']+=1
        if solve_complete is not None:result=solve_complete(local,cancel=cancel)
        else:
            if before_solve is not None:before_solve()
            result=local.solve(profiles,cancel=cancel)
            if after_solve is not None:after_solve(result)
        if result.routes:return True
    return False


def partial_normal_subsumed(profiles,branches,modes,normal,*,cancel=None,
                            time_budget=.25,clock=None,stats=None,before_solve=None,after_solve=None,solve_complete=None):
    """Factor a normal subcube even if another pure reference needs recovery.

    Suppose native Taxi and the all-Walking reference are feasible in
    their normal domains, but all-Car needs a wider root. Every row that
    uses only Taxi and Walking replacements can reproduce the all-Walking
    route at its terminal. The native normal problem contains the lifted
    source alternatives, so its optimum dominates these rows. The same
    argument holds for a normal all-Car reference.

    A fixed target is independent by construction. For a free meeting,
    require the same *actual original OSM node* for every route of the
    pure reference; this avoids any dependence on extra transfer cuts or
    coincident unrelated geometries. Never omit a row involving a mode
    whose pure reference is unproved. Preserve every geometric floor and
    retain the native and both pure reference identities.
    """
    modes=tuple(modes);normal=tuple(normal)
    if modes.count('taxi')<2:return ()
    by_mode={b.reference_modes:b for b in branches}
    def normal_row(b):
        return bool(b is not None and b.feasible and b.lifted is not None
                    and b.reference.stage==1 and not b.reference.pending
                    and not b.reference.recovered and b.reference.radii==normal
                    and b.reference.problem is not None)
    native=by_mode.get(modes)
    if not normal_row(native):return ()
    from time import monotonic
    clock=monotonic if clock is None else clock
    deadline=clock()+max(0.,time_budget)
    def bounded():
        check_cancelled(cancel)
        if clock()>=deadline:raise NormalDominanceBudgetExceeded()
        return False
    first={modes};valid=set()
    for replacement in ('car','walking'):
        check_cancelled(cancel)
        row=tuple(replacement if m=='taxi' else m for m in modes);first.add(row)
        b=by_mode.get(row)
        if not normal_row(b):continue
        if not _contains_lifted_domain(native.lifted.problem,b.lifted.problem):continue
        if native.lifted.result.travel_seconds>b.lifted.result.travel_seconds+1e-7:continue
        if b.reference.problem.target_point is None:
            try:
                bounded()
                reachable=_reachable_original_terminal(profiles,b.reference,cancel=bounded,
                                                       before_solve=before_solve,after_solve=after_solve,stats=stats,
                                                       solve_complete=solve_complete)
                bounded()
            except NormalDominanceBudgetExceeded:
                continue
            if not reachable:continue
        valid.add(replacement)
    return tuple(row for row in reference_configurations(modes) if row not in first
                 and any(all(m==orig or (orig=='taxi' and m==replacement)
                             for m,orig in zip(row,modes)) for replacement in valid))


class RecoveryGeometryCache:
    """Bounded immutable-profile geometry, not recovery decisions or ETAs."""
    def __init__(self):
        self.profiles=None
        self.strict={}
        self.zones={}

    def for_profiles(self,profiles):
        if self.profiles is not profiles:
            self.profiles=profiles
            self.strict.clear()
            self.zones.clear()
        return self.strict,self.zones


def iter_joint_recoveries(profiles,coverage,points,modes,walking_mps,normal_radii,
                          expanded_radii,*,car_expanded_radii,target_point=None,
                          traffic_sources=(),candidates=(),clean=True,defer_wide=False,
                          overlay=None,allowed_arcs=None,stop_ranges=None,open_nodes=(),
                          cancel=None,_order=None,_admit=None,_stats=None,_previous_branches=(),_geometry_cache=None,
                          _charge_solve=None,_charge_result=None,_fixed_source_cache=None,_solve_complete=None):
    """Enumerate conditional reference domains lazily on one frozen model.

    Car's GPS recovery radius is an explicit input, distinct from Taxi's
    physical walking-access radius. A successful native Taxi solve does
    not end this enumeration. Unresolved reference branches are retained
    (not classified as infeasible). This exhaustive reference interface is
    intentionally not the production coordinator loop: a subsequent
    branch-and-bound layer must manage all live alternatives, shared
    traffic evidence and incomplete map coverage before certification.
    """
    points=tuple(map(tuple,points));modes=tuple(modes);walking_mps=tuple(walking_mps)
    normal=tuple(normal_radii);expanded=tuple(expanded_radii);car_expanded=tuple(car_expanded_radii)
    size=len(points)+int(target_point is not None)
    if len(modes)!=len(points) or len(walking_mps)!=len(points) or len(normal)!=size or len(expanded)!=size or len(car_expanded)!=len(points):
        raise ValueError('Invalid joint recovery dimension')
    if any(not isfinite(n) or not isfinite(e) or n<0 or e<n for n,e in zip(normal,expanded)) or any(not isfinite(r) or r<normal[i] for i,r in enumerate(car_expanded)):
        raise ValueError('Invalid joint recovery radii')
    traffic_sources=frozenset(traffic_sources);candidates=tuple(candidates);open_nodes=tuple(open_nodes)
    allowed_arcs=None if allowed_arcs is None else frozenset(allowed_arcs)
    stop_ranges=None if stop_ranges is None else {j:tuple(rows) for j,rows in stop_ranges.items()}
    configurations=reference_configurations(modes)
    order=configurations if _order is None else tuple(_order)
    if len(order)!=len(configurations) or set(order)!=set(configurations):
        raise ValueError('Invalid reference order')
    # One cache per immutable graph/cost/eligibility generation. The key
    # contains every variable input of LocalProblem.solve; egress geometry
    # is attached to each problem, not reused from the cached witness.
    memo=OrderedDict()
    strict_cache,zone_cache=({}, {}) if _geometry_cache is None else _geometry_cache.for_profiles(profiles)
    # A resumed planner has already validated the frozen generation.
    # Seed only the expensive pedestrian approach geometry, not the
    # source-specific attachment sets derived using its GPS fractions.
    if target_point is not None:
        from .zone_approach import remember_approach
        for b in _previous_branches:
            check_cancelled(cancel)
            for outcome in (b.reference,b.lifted):
                if outcome is None or outcome.problem is None:continue
                for approach in outcome.problem.target_approaches:
                    if (approach is not None and approach.car is profiles['car']
                            and approach.walk is profiles['walking'].graph
                            and approach.point==tuple(target_point)
                            and approach.radius in (normal[-1],expanded[-1])):
                        remember_approach(zone_cache,approach)
    if _fixed_source_cache is not None and (target_point is None or traffic_sources or overlay is not None or allowed_arcs is not None or stop_ranges is not None):
        raise ValueError('Fixed source cache is static sensitivity only')
    if _solve_complete is not None and (target_point is not None or traffic_sources or overlay is not None or allowed_arcs is not None or stop_ranges is not None or _fixed_source_cache is not None):
        raise ValueError('Joint scenario replay is static moving sensitivity only')
    def solve(problem):
        check_cancelled(cancel)
        key=(problem.sources,problem.target_point,problem.target_attachments,problem.geometric)
        if key in memo:
            memo.move_to_end(key)
            if _stats is not None:_stats['cache_hits']+=1
            return memo[key]
        if _solve_complete is not None:
            result=_solve_complete(problem,cancel=cancel)
        elif _fixed_source_cache is not None:
            result=_fixed_source_cache.solve(profiles,problem,charge=_charge_solve,
                                             charge_result=_charge_result,cancel=cancel)
        else:
            if _charge_solve is not None:_charge_solve()
            result=problem.solve(profiles,overlay=overlay,allowed_arcs=allowed_arcs,
                                 stop_ranges=stop_ranges,open_nodes=open_nodes,cancel=cancel)
            if _charge_result is not None:_charge_result(result)
        if _stats is not None:_stats['solves']+=1
        # Boundary labels can be large on a regional graph. Avoid retaining
        # large results merely for a speculative future cache hit.
        if len(result.boundary)<=4096:
            memo[key]=result
            if len(memo)>8:memo.popitem(last=False)
        return result
    for reference_modes in order:
        check_cancelled(cancel)
        if _admit is not None and not _admit(reference_modes):continue
        radii=tuple(car_expanded[i] if original=='taxi' and mode=='car' else
                    normal[i] if original=='taxi' and mode=='walking' else expanded[i]
                    for i,(original,mode) in enumerate(zip(modes,reference_modes)))+expanded[len(points):]
        ref_traffic=tuple(i for i in traffic_sources if reference_modes[i]!='walking')
        reference=recover(profiles,coverage,points,reference_modes,walking_mps,normal,radii,
                          target_point=target_point,traffic_sources=ref_traffic,
                          candidates=candidates,clean=clean,defer_wide=defer_wide,overlay=overlay,
                          allowed_arcs=allowed_arcs,stop_ranges=stop_ranges,open_nodes=open_nodes,
                          cancel=cancel,_solve_problem=solve,_zone_cache=zone_cache,_strict_cache=strict_cache)
        if reference_modes==modes:
            yield JointRecoveryBranch(reference_modes,reference,reference if reference.feasible else None)
            continue
        if not reference.feasible:
            yield JointRecoveryBranch(reference_modes,reference,None)
            continue
        problem=lift_reference_problem(reference.problem,modes,traffic_sources)
        result=solve(problem)
        # A failed embedding is a correctness error, not a branch we may
        # silently discard. Allow only floating point roundoff.
        reference_time=reference.result.travel_seconds
        if not result.routes or result.travel_seconds>reference_time+max(1e-7,1e-12*reference_time):
            raise ValueError('Taxi failed to embed a feasible reference recovery')
        yield JointRecoveryBranch(reference_modes,reference,replace(reference,problem=problem,result=result))


@dataclass(frozen=True, slots=True)
class JointRecoverySearch:
    """Ledger for one frozen graph/cost model, NOT a global certificate.

    Pruned, deferred and unsuccessful configurations retain a lower
    bound. A subsequent traffic snapshot must reopen the ledger; a static
    feasible witness is not a verified traffic upper bound.
    """
    best: JointRecoveryBranch | None
    evaluated: tuple
    pruned: tuple
    deferred: tuple
    branch_bounds: tuple
    lower_seconds: float
    upper_seconds: float
    tolerance: float
    solves: int
    cache_hits: int

    @property
    def gap(self):
        return max(0.,self.upper_seconds-self.lower_seconds) if isfinite(self.upper_seconds) else inf

    @property
    def local_within_tolerance(self):
        return isfinite(self.upper_seconds) and self.gap<=self.tolerance

    @property
    def unresolved(self):
        return tuple(b.reference_modes for b in self.evaluated
                     if not b.feasible or b.reference.pending)+self.deferred


def reference_lower_bounds(points,modes,walking_mps,normal_radii,expanded_radii,
                           car_expanded_radii,*,target_point=None):
    """Geometric relaxation for all *lifted* reference configurations.

    A lifted Walking reference may drive after its charged initial walk;
    hence its speed cap is still Taxi's, not Walking's. Only reference
    vehicle GPS hypotheses allow an uncharged displacement. Native Taxi
    freezes its normal GPS radius. A strict Car may recover as far as
    its expanded radius. This is safe even if a branch has not been
    constructed, its nearest snap changes, or an extra transfer is added.

    Physical OSM edge lengths, charged connectors and the existing road
    speed cap are prerequisites. Do not apply to arbitrary synthetic
    distance units or an overlay faster than the physical cap.
    """
    points=tuple(map(tuple,points));modes=tuple(modes);speeds=tuple(walking_mps)
    normal=tuple(normal_radii);expanded=tuple(expanded_radii);car_expanded=tuple(car_expanded_radii)
    size=len(points)+int(target_point is not None)
    if len(modes)!=len(points) or len(speeds)!=len(points) or len(normal)!=size or len(expanded)!=size or len(car_expanded)!=len(points):
        raise ValueError('Invalid joint bound dimension')
    if any(not isfinite(v) or v<=0 for v in speeds) or any(
            not isfinite(n) or not isfinite(e) or n<0 or e<n for n,e in zip(normal,expanded)) or any(
            not isfinite(r) or r<normal[i] for i,r in enumerate(car_expanded)):
        raise ValueError('Invalid joint bound inputs')
    caps=tuple(v if m=='walking' else max(v,CAR_CAP_KMH/3.6) for m,v in zip(modes,speeds))
    if target_point is not None:
        points+=(tuple(target_point),);caps+=(0.,)
    result={}
    for row in reference_configurations(modes):
        free=tuple(0. if m=='walking' else normal[i] if m=='taxi' else
                   car_expanded[i] if modes[i]=='taxi' else expanded[i]
                   for i,m in enumerate(row))
        if target_point is not None:free+=(0.,)
        # Existing geometric bounds use spherical distances. The small
        # numerical margin is conservative rather than an equality test.
        result[row]=max(0.,joint_geometric_lower_seconds(points,caps,free)-.01/min(v for v in caps if v>0))
    return result


def search_joint_recoveries(profiles,coverage,points,modes,walking_mps,normal_radii,
                            expanded_radii,*,car_expanded_radii,target_point=None,
                            tolerance=0.,max_branches=None,physical_geometry=False,cancel=None,**kwargs):
    """Bounded best-first search over separate conditional reference domains.

    Native first establishes a feasible incumbent where possible. All
    remaining configurations are ordered by their admissible lower
    bounds; prune only against a real witness from THIS invocation.
    Work limits retain every unexamined branch and its lower bound.
    The returned scope is the finite frozen reference model, not future
    geographic expansion, rematching, or continuous transfers.

    Geometry is opt-in because standalone callers may supply abstract
    graphs or arbitrary cost overlays. Without that contract, zero is
    the safe pre-solve lower bound.
    """
    if not isfinite(tolerance) or tolerance<0 or (max_branches is not None and
            (type(max_branches) is not int or max_branches<0)):
        raise ValueError('Invalid joint recovery budget')
    points=tuple(map(tuple,points));modes=tuple(modes);walking_mps=tuple(walking_mps)
    normal=tuple(normal_radii);expanded=tuple(expanded_radii);car_expanded=tuple(car_expanded_radii)
    configurations=reference_configurations(modes)
    # Validate the input even when every branch is deferred.
    bounds=reference_lower_bounds(points,modes,walking_mps,normal,expanded,car_expanded,
                                 target_point=target_point)
    if not physical_geometry:bounds=dict.fromkeys(configurations,0.)
    order=(modes,)+tuple(sorted((r for r in configurations if r!=modes),key=lambda r:bounds[r]))
    evaluated=[];pruned=[];deferred=[];best=None;upper=inf
    stats={'solves':0,'cache_hits':0}
    def admit(row):
        if isfinite(upper) and bounds[row]>=upper-tolerance:
            pruned.append(row);return False
        if max_branches is not None and len(evaluated)>=max_branches:
            deferred.append(row);return False
        return True
    for branch in iter_joint_recoveries(profiles,coverage,points,modes,walking_mps,normal,expanded,
                car_expanded_radii=car_expanded,target_point=target_point,cancel=cancel,
                _order=order,_admit=admit,_stats=stats,**kwargs):
        evaluated.append(branch)
        if branch.feasible:
            value=branch.lifted.result.travel_seconds
            if bounds[branch.reference_modes]>value+1e-7:
                raise ValueError('Joint recovery lower bound exceeds feasible witness')
            if value<upper:best=branch;upper=value
    # A fully evaluated feasible branch has an exact local finite-domain
    # optimum. Unresolved policy/coverage retains its original relaxation
    # even if it happens to contain a feasible local witness.
    ledger=dict(bounds)
    for branch in evaluated:
        if branch.feasible and not branch.reference.pending:
            ledger[branch.reference_modes]=branch.lifted.result.travel_seconds
    lower=min(ledger.values(),default=0.)
    return JointRecoverySearch(best,tuple(evaluated),tuple(pruned),tuple(deferred),
                              tuple(ledger.items()),lower,upper,tolerance,stats['solves'],stats['cache_hits'])
