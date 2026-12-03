"""Conditional joint recovery alternatives for Taxi.

A branch is a complete reference-mode configuration and its staged
recovery outcome. Recovery is not a Cartesian product of per-source
snap choices: a reference failure is a joint condition. Keep branch
identity through any later static or traffic optimization.
"""
from collections import OrderedDict
from dataclasses import dataclass, replace
from itertools import product
from math import inf, isfinite

from .cancellation import check_cancelled
from .multimodal import Layer
from .bounds import geometric_lower_seconds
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
                          cancel=None,_order=None,_admit=None,_stats=None,_previous_branches=(),_geometry_cache=None):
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
    def solve(problem):
        check_cancelled(cancel)
        key=(problem.sources,problem.target_point,problem.target_attachments,problem.geometric)
        if key in memo:
            memo.move_to_end(key)
            if _stats is not None:_stats['cache_hits']+=1
            return memo[key]
        result=problem.solve(profiles,overlay=overlay,allowed_arcs=allowed_arcs,
                             stop_ranges=stop_ranges,open_nodes=open_nodes,cancel=cancel)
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
        result[row]=max(0.,geometric_lower_seconds(points,caps,{'gps_free_snap_m':free})-.01/min(v for v in caps if v>0))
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
