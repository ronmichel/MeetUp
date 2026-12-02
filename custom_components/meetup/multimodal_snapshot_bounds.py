"""AP13.3c: a padded geographic lower bound for an immutable PBF source.

A full-way tile query includes every selected way with a node inside its
bbox. Let H bound half the spherical length of every source segment.
If an unseen way intersects the loaded tile union, every point on it
inside that union is within H of the exposed boundary: at least one of
the two endpoints is within H and both endpoints are outside.

Do not use the unpadded frontier as proof. Do not equate this finite
source snapshot with all OSM worldwide or a stable strict-GPS policy.
"""
from dataclasses import dataclass
from math import inf,isfinite

from .cancellation import check_cancelled
from .multimodal_domain_bounds import _via
from .search import SAFETY_M,side_samples
from .routing import distance


@dataclass(frozen=True,slots=True)
class SnapshotBound:
    lower_seconds: float
    escape_seconds: float
    half_segment_m: float | None
    samples: int
    reason: str
    root_edges_covered: bool = False


def snapshot_lower_bound(coverage,points,caps,radii,free,continuous,geometry_limit,*,
                         target=None,clean=False,max_samples=16384,cancel=None):
    """Lower bound for all routes in the finite source, including remapped roots.

    Caller premise: all loaded records were extracted from the same
    immutable complete-way PBF index, which supplied geometry_limit.
    Existing raw nodes/tags/ways and costs remain unchanged. The loaded
    relaxation allows ALL roots within the full radii, not just selected
    strict hypotheses. Unknown routes may cross an exposed side or use
    a segment entirely inside the union within H of a side.

    A real route starts within its snap radius. Prove these entire
    source and terminal balls lie inside the eroded union first; never
    apply a paid via-position inequality to the fictitious free GPS
    connector. If a later route uses an unseen segment, it either
    crosses an exposed side, or visits the H-neighborhood of a side.
    Enclose each side by sample balls with radius H+spacing/2, and use
    conservative physical speed/free-displacement bounds. Holes and
    disconnected components remain exposed. If the work budget expires
    the escape floor is zero, not the minimum of a partial scan.

    This proves a LOWER bound, not stability of the loaded GPS main
    component, nor feasibility of a chosen witness after full remapping.
    """
    if type(max_samples) is not int or max_samples<0:raise ValueError('Invalid snapshot work budget')
    points=tuple(map(tuple,points));caps=tuple(caps);radii=tuple(radii);free=tuple(free)
    target=None if target is None else tuple(target)
    n=len(points)
    if not 1<=n<=4 or (target is None and n<2) or len(caps)!=n or len(free)!=n or len(radii)!=n+int(target is not None) or any(not isfinite(v) or v<=0 for v in caps) or any(not isfinite(r) or r<0 for r in radii+free) or any(f>r for f,r in zip(free,radii)):
        raise ValueError('Invalid snapshot bound inputs')
    floor=continuous.global_seconds
    def fallback(reason,h=None,samples=0,covered=False):
        return SnapshotBound(floor,0.,h,samples,reason,covered)
    check_cancelled(cancel)
    if not clean or geometry_limit is None:return fallback('source_unsealed')
    half,kind=geometry_limit
    if not isfinite(half) or half<0:return fallback('invalid_geometry_limit')
    all_points=points+(() if target is None else (target,))
    if any(not coverage.contains(p) for p in all_points):
        return fallback('padded_snap_unsealed',half)
    escape=inf;samples=0
    # One bounded scan proves BOTH root clearance and the escape floor.
    # Side samples enclose holes as well as the external boundary.
    for side in coverage.frontier:
        positions,spacing=side_samples(side.a,side.b)
        if samples+len(positions)>max_samples:
            return fallback('frontier_work_limit',half,samples)
        padding=half+spacing/2+.01
        for i,p in enumerate(positions):
            if i&127==0:check_cancelled(cancel)
            samples+=1
            if any(distance(origin,p)<=r+padding+SAFETY_M for origin,r in zip(all_points,radii)):
                return fallback('padded_snap_unsealed',half,samples)
            # If the floor already dominates, only root coverage remains
            # to be checked. Never claim it after a partial scan.
            if escape>floor:
                escape=min(escape,_via(points,caps,free,target,p,padding))
    check_cancelled(cancel)
    if escape<=floor:
        return SnapshotBound(floor,0.,half,samples,'physical_floor_sufficient',True)
    # This loaded floor was computed with all source roots relaxed, since
    # a distant component merger can change strict Car's nearest root.
    known=continuous.full_radius_loaded_seconds
    if not isfinite(known) or known<0:return fallback('loaded_bound_unavailable',half,samples,True)
    lower=max(floor,min(known,escape))
    return SnapshotBound(lower,escape,half,samples,kind,True)
