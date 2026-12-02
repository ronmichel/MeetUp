"""Staged, obstacle-safe GPS recovery for the layered solver.

Use existing nearest/public-network helpers. Never move a coordinate,
invent a water shortcut, or replace a normal strict Car projection in
order to make a route faster.
"""
from dataclasses import dataclass
from math import isfinite
from .cancellation import check_cancelled
from .driving import strict_gps_choices
from .routing import SnapError,nearest
from .search import SAFETY_M,strictly_covered
from .graph_bounds import OpenNodeIndex
from .multimodal_adapters import prepare_local_problem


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

    @property
    def feasible(self):
        return self.result is not None and bool(self.result.routes)


def recover(profiles,coverage,points,modes,walking_mps,normal_radii,expanded_radii,
            *,target_point=None,traffic_sources=(),candidates=(),clean=True,
            defer_wide=False,overlay=None,allowed_arcs=None,stop_ranges=None,
            open_nodes=(),cancel=None):
    """Normal -> local alternatives -> expanded GPS/target domain.

    Recovery is conditional on the loaded map. A previously valid strict
    Car snap is immutable across wider attempts. An open walking component
    stays pending until map expansion, rather than silently selecting a
    more distant road. Taxi walking network search itself has no range cap.
    """
    points=tuple(map(tuple,points));modes=tuple(modes);normal=tuple(normal_radii);expanded=tuple(expanded_radii)
    all_points=points+(() if target_point is None else (tuple(target_point),))
    if len(normal)!=len(all_points) or len(expanded)!=len(normal) or any(
            not isfinite(a) or not isfinite(b) or a<0 or b<a for a,b in zip(normal,expanded)):
        raise ValueError('Invalid recovery radii')
    strict={}
    for i,m in enumerate(modes):
        check_cancelled(cancel)
        if m in ('car','taxi'):
            found,competing=strict_gps_choices(profiles['car'],points[i],normal[i])
            # Taxi may expand its *physical* access-walking radius.
            # That must never create a new uncharged GPS hypothesis.
            if found or m=='taxi':strict[i]=(found,competing)
    expanded=tuple(normal[i] if i<len(modes) and modes[i]=='car' and i in strict else r
                   for i,r in enumerate(expanded))
    def attempt(radii,alternatives,stage):
        try:
            p=prepare_local_problem(profiles,points,modes,walking_mps,radii[:len(points)],
                                    traffic_sources=traffic_sources,target_point=target_point,
                                    target_radius=radii[-1] if target_point is not None else None,
                                    alternative_walk=alternatives,strict_starts=strict,cancel=cancel)
        except SnapError as exc:
            return RecoveryOutcome(None,None,radii,stage,(),False,(),exc.index,str(exc))
        p=p.with_traffic_targets((overlay,),stop_ranges,cancel=cancel)
        r=p.solve(profiles,overlay=overlay,allowed_arcs=allowed_arcs,stop_ranges=stop_ranges,
                  open_nodes=open_nodes,cancel=cancel)
        return RecoveryOutcome(p,r,radii,stage,tuple(sorted(alternatives)),False,())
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
        return RecoveryOutcome(first.problem,first.result,normal,2,(),True,tuple(sorted(frontier)),
                               first.failed_index,first.reason or 'Attachment domain incomplete')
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
            return RecoveryOutcome(retry.problem,retry.result,normal,2,retry.recovered,
                                   False,())
        first=retry
    if first.failed_index is None and open_sources and not alternatives and frontier:
        return RecoveryOutcome(first.problem,first.result,normal,2,(),True,tuple(sorted(frontier)))
    # A wider source/zone attachment can establish feasibility without
    # selecting an alternative on an unresolved original component.
    if expanded!=normal and not defer_wide:
        retry=attempt(expanded,alternatives,5)
        if retry.feasible:
            pending=any(not coverage.contains(p) or coverage.clearance(p)<=r+SAFETY_M
                            for p,r in zip(all_points,expanded))
            return RecoveryOutcome(retry.problem,retry.result,expanded,5,retry.recovered,pending,tuple(sorted(frontier)))
        first=retry
    return RecoveryOutcome(first.problem,first.result,first.radii,first.stage,first.recovered,
                           bool(open_sources),tuple(sorted(frontier)),first.failed_index,first.reason)
