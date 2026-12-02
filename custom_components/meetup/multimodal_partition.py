"""Continuous spherical segment domains; no fixed-distance sampling.

All fractions refer to the original directed edge geometry. Boundary
roots are represented by the inward floating-point bracket, so newly
generated witnesses do not exceed the actual geographic radius.
"""
from math import isfinite
from .routing import distance, interpolate, project_arc, unit_vector


def partition_fractions(*groups):
    """Retain all representably distinct fractions, including endpoints.

    Do not merge short closure or stopping intervals by a metric epsilon.
    Reversal-specific representability is handled by the split topology.
    """
    cuts={0.,1.}
    for group in groups:
        for f in group:
            if not isfinite(f) or not 0.<=f<=1.:
                raise ValueError('Invalid segment partition fraction')
            cuts.add(f)
    return tuple(sorted(cuts))


def radius_intervals(graph,j,point,radius,*,vector=None):
    """Closed in-radius portions of a great-circle segment.

    The scalar product with the target vector is sinusoidal along the
    shorter great-circle arc. Its extrema are the projections of the
    target and its antipode. Between consecutive extrema, spherical
    distance is monotone. Thus only bracketed boundary roots are needed,
    including an isolated tangency. No spatial grid is used.

    Finite precision: a crossing is bisected to the inward representable
    endpoint (at most 52 iterations). Callers must still validate legal
    stops and a real mapped egress witness. This is a geometric domain,
    not a proof of arbitrary physical GPS connector eligibility.
    """
    if not isfinite(radius) or radius<0.:
        raise ValueError('Invalid target radius')
    p=tuple(point);v=unit_vector(p) if vector is None else vector
    e=graph.edges[j];a,b=graph.nodes[e.u],graph.nodes[e.v]
    _,near,_=project_arc(graph,j,v)
    _,far,_=project_arc(graph,j,tuple(-x for x in v))
    cuts=partition_fractions((near,far))
    def inside(f):
        return distance(p,interpolate(a,b,f))<=radius
    flags=tuple(inside(f) for f in cuts)
    rows=[]
    for l,r,il,ir in zip(cuts,cuts[1:],flags,flags[1:]):
        if not il and not ir:continue
        if il and ir:
            rows.append((l,r));continue
        good,bad=(l,r) if il else (r,l)
        for _ in range(52):
            mid=(good+bad)*.5
            if mid==good or mid==bad:break
            if inside(mid):good=mid
            else:bad=mid
        rows.append((l,good) if il else (good,r))
    # A tangent is a zero-length interval. Retain it and merge only
    # actual touching intervals, never a small but genuine excluded gap.
    merged=[]
    for l,r in rows:
        if merged and l<=merged[-1][1]:
            merged[-1]=(merged[-1][0],max(r,merged[-1][1]))
        else:merged.append((l,r))
    return tuple(merged)
