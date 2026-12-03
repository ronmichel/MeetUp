"""Staged, obstacle-safe GPS recovery for the layered solver.

Use existing nearest/public-network helpers. Never move a coordinate,
invent a water shortcut, or replace a normal strict Car projection in
order to make a route faster.
"""
from dataclasses import dataclass, replace
from math import isfinite
from .cancellation import check_cancelled
from .driving import strict_gps_choices,gps_component_frontier
from .routing import SnapError,nearest
from .search import SAFETY_M,strictly_covered
from .graph_bounds import OpenNodeIndex
from .multimodal_adapters import prepare_local_problem


@dataclass(frozen=True,slots=True)
class StrictGPSHypothesis:
    """A GPS correction, NOT a charged physical access walk.

    An empty projection tuple is meaningful: the normal vehicle hypothesis
    was examined and no admissible projection was found. It must not be
    confused with a missing (not yet evaluated) hypothesis.
    """
    source_index: int
    origin: tuple
    radius: float
    projections: tuple
    competing_components: frozenset

    def choices(self):
        return self.projections,self.competing_components


@dataclass(frozen=True,slots=True)
class RecoveryDomain:
    """One conditional joint attempt on a single graph generation.

    Radii describe physical attachments (including the target, if present).
    Frozen GPS corrections carry their own original radius. They cannot be
    widened by changing a physical radius. A walking alternative is a
    charged access path; its eligibility is conditional on recovery.
    This is metadata, not a proof that all other hypotheses were excluded.
    """
    radii: tuple
    stage: int
    alternative_walk: frozenset
    strict_hypotheses: tuple

    def strict_choices(self):
        return {h.source_index:h.choices() for h in self.strict_hypotheses}


@dataclass(frozen=True,slots=True)
class RecoveryOutcome:
    problem: object
    result: object
    radii: tuple
    stage: int
    recovered: tuple
    pending: bool
    frontier: tuple
    failed_index: int | None = None
    reason: str | None = None
    domain: RecoveryDomain | None = None

    @property
    def feasible(self):
        return self.result is not None and bool(self.result.routes)


def joint_gps_frontier(profile,branches,open_nodes,candidates,*,cancel=None):
    """Repair competitors and selected roots of unsuccessful references.

    A feasible reference's selected main road need not be explored merely
    because it extends outside the map. A failed reference, however, can
    still become feasible through that same network's unknown continuation.
    Use only the current public graph and existing tile frontier.
    """
    wanted=set();failed_edges=set()
    for b in branches:
        check_cancelled(cancel)
        domain=b.reference.domain
        if domain is None:continue
        for h in domain.strict_hypotheses:
            wanted.update(h.competing_components)
            if not b.feasible:failed_edges.update(j for j,_,_ in h.projections)
    if failed_edges:
        components,_,_=profile.gps_component_state
        wanted.update(components.get(profile.graph.edges[j].u) for j in failed_edges)
    wanted.discard(None)
    return gps_component_frontier(profile,wanted,open_nodes,candidates,cancel=cancel)


def recover(profiles,coverage,points,modes,walking_mps,normal_radii,expanded_radii,
            *,target_point=None,traffic_sources=(),candidates=(),clean=True,
            defer_wide=False,overlay=None,allowed_arcs=None,stop_ranges=None,
            open_nodes=(),cancel=None,_solve_problem=None,_zone_cache=None,_strict_cache=None):
    """Normal -> local alternatives -> expanded GPS/target domain.

    Recovery is conditional on the loaded map. Strict Car compares
    local public network lengths over its bounded comparison radius,
    then admits the selected projection in the normal or wider stage.
    Taxi's independent normal vehicle hypothesis remains bounded to its
    normal radius. Neither choice depends on route time. An open walking component
    stays pending until map expansion, rather than silently selecting a
    more distant road. Taxi walking network search itself has no range cap.
    """
    points=tuple(map(tuple,points));modes=tuple(modes);normal=tuple(normal_radii);expanded=tuple(expanded_radii)
    all_points=points+(() if target_point is None else (tuple(target_point),))
    if len(normal)!=len(all_points) or len(expanded)!=len(normal) or any(
            not isfinite(a) or not isfinite(b) or a<0 or b<a for a,b in zip(normal,expanded)):
        raise ValueError('Invalid recovery radii')
    # Reuse only source-local geometry. The complete conditional recovery
    # decision (including which alternatives to admit) is never cached here.
    strict_cache={} if _strict_cache is None else _strict_cache
    def hypothesis(i,radius,comparison_radius=None):
        check_cancelled(cancel)
        search_radius=radius if comparison_radius is None else max(radius,comparison_radius)
        key=(i,points[i],radius,search_radius)
        if key not in strict_cache:
            found,competing=strict_gps_choices(profiles['car'],points[i],radius,
                                               comparison_radius=search_radius)
            strict_cache[key]=StrictGPSHypothesis(i,points[i],radius,tuple(found),frozenset(competing))
            while len(strict_cache)>128:strict_cache.pop(next(iter(strict_cache)))
        return strict_cache[key]
    strict={};normal_strict={}
    for i,m in enumerate(modes):
        check_cancelled(cancel)
        if m in ('car','taxi'):
            # Taxi may expand its *physical* access-walking radius.
            # That must never create a new uncharged GPS hypothesis.
            h=hypothesis(i,normal[i],expanded[i] if m=='car' else normal[i])
            normal_strict[i]=h
            if h.projections or m=='taxi':strict[i]=h
    expanded=tuple(normal[i] if i<len(modes) and modes[i]=='car' and i in strict else r
                   for i,r in enumerate(expanded))
    def attempt(radii,alternatives,stage):
        # Record the actual strict Car projection even when only a wider
        # radius was able to establish it. Do not silently widen Taxi's
        # frozen normal GPS hypothesis.
        hypotheses=dict(strict)
        for i,m in enumerate(modes):
            if m!='car' or i in hypotheses:continue
            h=normal_strict[i]
            if radii[i]!=h.radius:
                h=hypothesis(i,radii[i])
            hypotheses[i]=h
        domain=RecoveryDomain(tuple(radii),stage,frozenset(alternatives),
                              tuple(hypotheses[i] for i in sorted(hypotheses)))
        try:
            p=prepare_local_problem(profiles,points,modes,walking_mps,radii[:len(points)],
                                    traffic_sources=traffic_sources,target_point=target_point,
                                    target_radius=radii[-1] if target_point is not None else None,
                                    alternative_walk=domain.alternative_walk,strict_starts=domain.strict_choices(),
                                    zone_cache=_zone_cache,cancel=cancel)
        except SnapError as exc:
            return RecoveryOutcome(None,None,radii,stage,(),False,(),exc.index,str(exc),domain)
        p=p.with_traffic_targets((overlay,),stop_ranges,cancel=cancel)
        r=(_solve_problem(p) if _solve_problem is not None else
           p.solve(profiles,overlay=overlay,allowed_arcs=allowed_arcs,stop_ranges=stop_ranges,
                   open_nodes=open_nodes,cancel=cancel))
        return RecoveryOutcome(p,r,radii,stage,tuple(sorted(alternatives)),False,(),domain=domain)
    first=attempt(normal,(),1)
    if first.feasible:return first
    if not clean:return first
    # Cover the full requested domain before treating any nearest snap as
    # definitively disconnected. Prioritize actual nearby missing cells.
    unresolved={i for i,(p,r) in enumerate(zip(all_points,normal))
                if not coverage.contains(p) or coverage.clearance(p)<=r+SAFETY_M}
    frontier={c.key for c in candidates if c.key is not None and any(
        c.clearance_m[i]<=normal[i]+SAFETY_M for i in unresolved)}
    if unresolved:
        return replace(first,stage=2,recovered=(),pending=True,frontier=tuple(sorted(frontier)),
                       reason=first.reason or 'Attachment domain incomplete')
    graph=profiles['walking'].graph
    boxes={};closed_nodes=set();open_sources=set()
    cells={c.key:c.key for c in candidates if c.key is not None}
    def inspect(root):
        if root in closed_nodes:return True,()
        seen={root};queue=[root]
        for n,u in enumerate(queue):
            if n&255==0:check_cancelled(cancel)
            p=graph.nodes[u]
            if not strictly_covered(p,coverage.keys,boxes):return False,OpenNodeIndex.rank_targets(p,cells)
            if len(seen)>10000:return False,()  # inconclusive, never sealed
            for j in graph.incidence.get(u,()):
                e=graph.edges[j];v=e.v if e.u==u else e.u
                if v not in seen:seen.add(v);queue.append(v)
        closed_nodes.update(seen)
        return True,()
    alternatives=set()
    for i,m in enumerate(modes):
        if m=='car':continue
        try:choice=nearest(profiles['walking'].graph,points[i],max_distance=normal[i])
        except ValueError:continue
        closed,nearby=inspect(graph.edges[choice[0]].u)
        if closed:alternatives.add(i)
        else:open_sources.add(i);frontier.update(nearby)
    if alternatives:
        retry=attempt(normal,alternatives,2)
        if retry.feasible:
            # Even a feasible alternate is provisional if another original
            # component or a car transfer can still change its reachability.
            return retry
        first=retry
    if first.failed_index is None and open_sources and not alternatives and frontier:
        return replace(first,stage=2,recovered=(),pending=True,frontier=tuple(sorted(frontier)),
                       failed_index=None,reason=None)
    # A wider source/zone attachment can establish feasibility without
    # selecting an alternative on an unresolved original component.
    if expanded!=normal and not defer_wide:
        retry=attempt(expanded,alternatives,5)
        if retry.feasible:
            pending=any(not coverage.contains(p) or coverage.clearance(p)<=r+SAFETY_M
                            for p,r in zip(all_points,expanded))
            return replace(retry,pending=pending,frontier=tuple(sorted(frontier)))
        first=retry
    return replace(first,pending=bool(open_sources),frontier=tuple(sorted(frontier)))
