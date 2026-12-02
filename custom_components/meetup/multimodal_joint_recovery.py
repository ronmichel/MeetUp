"""Conditional joint recovery alternatives for Taxi.

A branch is a complete reference-mode configuration and its staged
recovery outcome. Recovery is not a Cartesian product of per-source
snap choices: a reference failure is a joint condition. Keep branch
identity through any later static or traffic optimization.
"""
from dataclasses import dataclass, replace
from itertools import product
from math import isfinite

from .cancellation import check_cancelled
from .multimodal import Layer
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


def iter_joint_recoveries(profiles,coverage,points,modes,walking_mps,normal_radii,
                          expanded_radii,*,car_expanded_radii,target_point=None,
                          traffic_sources=(),candidates=(),clean=True,defer_wide=False,
                          overlay=None,allowed_arcs=None,stop_ranges=None,open_nodes=(),
                          cancel=None):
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
    for reference_modes in reference_configurations(modes):
        check_cancelled(cancel)
        radii=tuple(car_expanded[i] if original=='taxi' and mode=='car' else
                    normal[i] if original=='taxi' and mode=='walking' else expanded[i]
                    for i,(original,mode) in enumerate(zip(modes,reference_modes)))+expanded[len(points):]
        ref_traffic=tuple(i for i in traffic_sources if reference_modes[i]!='walking')
        reference=recover(profiles,coverage,points,reference_modes,walking_mps,normal,radii,
                          target_point=target_point,traffic_sources=ref_traffic,
                          candidates=candidates,clean=clean,defer_wide=defer_wide,overlay=overlay,
                          allowed_arcs=allowed_arcs,stop_ranges=stop_ranges,open_nodes=open_nodes,
                          cancel=cancel)
        if reference_modes==modes:
            yield JointRecoveryBranch(reference_modes,reference,reference if reference.feasible else None)
            continue
        if not reference.feasible:
            yield JointRecoveryBranch(reference_modes,reference,None)
            continue
        problem=lift_reference_problem(reference.problem,modes,traffic_sources)
        result=problem.solve(profiles,overlay=overlay,allowed_arcs=allowed_arcs,
                             stop_ranges=stop_ranges,open_nodes=open_nodes,cancel=cancel)
        # A failed embedding is a correctness error, not a branch we may
        # silently discard. Allow only floating point roundoff.
        reference_time=reference.result.travel_seconds
        if not result.routes or result.travel_seconds>reference_time+max(1e-7,1e-12*reference_time):
            raise ValueError('Taxi failed to embed a feasible reference recovery')
        yield JointRecoveryBranch(reference_modes,reference,replace(reference,problem=problem,result=result))
