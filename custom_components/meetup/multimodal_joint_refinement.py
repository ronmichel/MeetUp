"""AP13.3b: budget optional loaded-domain improvements across branches.

Never replace the static recovery reference or its original finite proof.
Candidates are verified witnesses from one frozen graph/cost generation.
An unverified nominal route is not an eligible incumbent. The caller
owns that invariant; no additional traffic requests happen here.
"""
from dataclasses import dataclass, replace
from math import isfinite

from .cancellation import check_cancelled
from .multimodal_refinement import refine_loaded_problem


@dataclass(frozen=True, slots=True)
class Candidate:
    branch: object
    problem: object
    result: object
    overlay: object = None
    allowed: object = None
    stops: object = None
    payload: object = None


@dataclass(frozen=True, slots=True)
class JointRefinement:
    chosen: Candidate | None
    initial: Candidate | None
    attempted: int = 0
    solves: int = 0
    samples: int = 0
    scanned: int = 0
    pruned: int = 0
    reason: str = 'no_verified_witness'
    visited_modes: tuple = ()

    @property
    def improved(self):
        return self.chosen is not None and self.initial is not None and self.chosen.result.travel_seconds<self.initial.result.travel_seconds


def refine_candidates(profiles,candidates,bounds,floors,*,tolerance,open_nodes=(),
                      max_solves=2,max_samples=8,max_segments=512,max_edges=50000,
                      enabled=True,cancel=None,_refine=None,previous=None):
    """Spend one shared budget, rather than one full budget per branch.

    Each candidate retains its original branch, matched overlay and legal
    stops. Only a strictly better real result can replace the incumbent.
    Every unexamined branch or transfer remains represented by the same
    independent loaded-domain floor. No new proof of map completeness.
    previous is allowed only on the identical immutable static generation;
    it carries a real witness and completed bounded branch visits, not
    any claim that a continuously sampled branch is exhausted.
    """
    if not isfinite(tolerance) or tolerance<0 or any(type(n) is not int or n<0 for n in (max_solves,max_samples,max_segments,max_edges)):
        raise ValueError('Invalid joint refinement budget')
    check_cancelled(cancel)
    rows=tuple(c for c in candidates if c.result.routes)
    if not rows:return JointRefinement(None,None)
    initial=min(rows,key=lambda c:c.result.travel_seconds)
    if previous is not None and (any(c.overlay is not None or c.allowed is not None or c.stops is not None for c in rows)
            or (previous.chosen is not None and (previous.chosen.overlay is not None
                or previous.chosen.allowed is not None or previous.chosen.stops is not None))):
        raise ValueError('Refinement visit continuation is static-only')
    visited=list(previous.visited_modes) if previous is not None else []
    best=initial
    if previous is not None and previous.chosen is not None and previous.chosen.result.travel_seconds<best.result.travel_seconds:
        best=previous.chosen
    def skip(reason):return JointRefinement(best,initial,reason=reason,visited_modes=tuple(visited))
    if not enabled:return skip('deferred_map_or_cache')
    if bounds is None or not isfinite(bounds.loaded_seconds) or bounds.loaded_seconds<0 or bounds.loaded_seconds>initial.result.travel_seconds+1e-6:
        return skip('bound_unavailable')
    if best.result.travel_seconds-bounds.loaded_seconds<=tolerance:
        return skip('loaded_within_tolerance')
    if not max_solves or not max_samples or not max_segments:return skip('work_limit')
    if sum(len(profiles[k].graph.edges) for k in ('walking','car'))>max_edges:
        return skip('edge_budget')
    floors=dict(floors);call=refine_loaded_problem if _refine is None else _refine
    # Static/traffic finite times are ranking hints ONLY. The branch
    # floor (plus the independent loaded floor) controls safe pruning.
    def lower(c):return max(bounds.loaded_seconds,floors.get(c.branch.reference_modes,0.))
    ordered=sorted((c for c in rows if c.branch.reference_modes not in visited),
                   key=lambda c:(lower(c),c.result.travel_seconds))
    open_nodes=tuple(open_nodes);solves=samples=scanned=pruned=attempted=0
    for i,c in enumerate(ordered):
        check_cancelled(cancel)
        if best.result.travel_seconds-bounds.loaded_seconds<=tolerance:break
        if solves>=max_solves or samples>=max_samples or scanned>=max_segments:break
        floor=lower(c)
        visited.append(c.branch.reference_modes)
        if floor>=best.result.travel_seconds-tolerance:
            pruned+=1;continue
        remaining=len(ordered)-i
        # Reserve work for other branches; avoid repeating a complete
        # baseline solve. A single branch may use the remaining budget.
        allocation=lambda left:(left+remaining-1)//remaining
        sample_budget=allocation(max_samples-samples)
        segment_budget=allocation(max_segments-scanned)
        solve_budget=allocation(max_solves-solves)
        r=call(profiles,c.problem,overlay=c.overlay,allowed_arcs=c.allowed,
               stop_ranges=c.stops,open_nodes=open_nodes,tolerance=tolerance,
               initial_result=c.result,known_lower=floor,
               incumbent_seconds=best.result.travel_seconds,
               road_cap_mps=bounds.road_cap_mps,max_graph_settled=0,
               max_samples=sample_budget,batch_size=max(1,(sample_budget+solve_budget-1)//solve_budget),
               max_segments=segment_budget,max_intervals=2*segment_budget,
               max_extra_solves=solve_budget,cancel=cancel)
        if not (0<=r.solves<=solve_budget and 0<=r.samples<=sample_budget and 0<=r.scanned<=segment_budget):
            raise ValueError('Continuous refinement exceeded shared work allocation')
        attempted+=1;solves+=r.solves;samples+=r.samples;scanned+=r.scanned;pruned+=r.pruned
        if r.result.routes and r.result.travel_seconds<best.result.travel_seconds-max(1e-7,1e-12*best.result.travel_seconds):
            best=replace(c,problem=r.problem,result=r.result)
    return JointRefinement(best,initial,attempted,solves,samples,scanned,pruned,
        'loaded_within_tolerance' if best.result.travel_seconds-bounds.loaded_seconds<=tolerance else 'continuous_unresolved',tuple(visited))
