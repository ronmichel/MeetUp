"""Experimental adapters: local route display and conditional model bounds.

These functions are deliberately not connected to the production coordinator.
Their premises must be established by the map/traffic provider adapters.
"""
from dataclasses import dataclass
from math import inf,isfinite
from .cancellation import check_cancelled
from .driving import CostOverlay
from .multimodal import Layer,Segment,Transfer,solve_local
from .routing import distance,interpolate
from .route_geometry import line


def _projection(profile,attachment):
    e=profile.graph.edges[attachment.edge]
    return interpolate(profile.graph.nodes[e.u],profile.graph.nodes[e.v],attachment.fraction)


def route_features(profiles,source,route,origin,destination,*,cancel=None):
    """Render the actual layer witness; GPS connectors remain separate."""
    initial=profiles['car' if source.mode=='car' else 'walking']
    start=_projection(initial,route.start)
    out=[]
    def add(points,mode,**kw):
        feature=line(points,mode,**kw)
        if feature is not None:out.append(feature)
    add((origin,start),'snap',charged=source.mode!='car',purpose='gps_correction' if source.mode=='car' else 'walking_access')
    points=[start]
    active=Layer.DRIVE if source.mode=='car' else Layer.WALK_ACCESS
    def flush():
        add(points,'car' if active==Layer.DRIVE else 'foot',
            purpose='driving' if active==Layer.DRIVE else 'walking_access' if active==Layer.WALK_ACCESS else 'walking_egress')
    for n,step in enumerate(route.steps):
        if n&255==0:check_cancelled(cancel)
        if isinstance(step,Transfer):
            if step.before!=active:raise ValueError('Invalid layer witness')
            flush()
            active=step.after
            points=[points[-1]]
            continue
        if not isinstance(step,Segment) or step.layer!=active:raise ValueError('Invalid segment witness')
        p=profiles['car' if active==Layer.DRIVE else 'walking']
        e=p.graph.edges[step.edge]
        a,b=p.graph.nodes[e.u],p.graph.nodes[e.v]
        first,last=interpolate(a,b,step.start),interpolate(a,b,step.end)
        if distance(points[-1],first)>1e-4:raise ValueError('Disconnected segment witness')
        if last!=points[-1]:points.append(last)
    flush()
    if route.target is not None:
        target=_projection(profiles['car' if source.mode=='car' else 'walking'],route.target)
        if distance(points[-1],target)>1e-4:raise ValueError('Disconnected target witness')
        add((target,destination),'snap',purpose='walking_egress')
    elif distance(points[-1],destination)>1e-4:raise ValueError('Disconnected meeting witness')
    return out


def first_attachment_lower(result, origins, speed_caps, *, free_start_m=None, fixed_target=None,
                           sealed=False):
    """Lower bound on *routes using new roads*, conditional on sealed snaps.

    Caller must independently establish clean, monotonically additive OSM
    topology, complete frontier nodes (including possible new transfers),
    admissible speed caps and sealed start/target attachment choices.
    A first new arc or transfer must attach at a supplied open node.
    No certification is returned for unsealed or inconsistent domains.
    """
    if not sealed:return None
    origins=tuple(origins);caps=tuple(speed_caps)
    free=tuple(0. for _ in origins) if free_start_m is None else tuple(free_start_m)
    if len(origins)!=len(caps) or len(free)!=len(caps) or any(not isfinite(v) or v<=0 for v in caps) or any(not isfinite(v) or v<0 for v in free):
        raise ValueError('Invalid geographic bound metadata')
    if fixed_target is None and len(origins)<2:raise ValueError('Missing mobile sources')
    values=[inf]*len(origins)
    for _,p,labels in result.boundary:
        if len(labels)!=len(origins):raise ValueError('Boundary dimension mismatch')
        air=[max(0.,distance(p,q)-d) for q,d in zip(origins,free)]
        for i,t in enumerate(labels):
            if not isfinite(t):continue
            if fixed_target is not None:
                bound=t+distance(p,fixed_target)/caps[i]
            else:
                bound=max(t,*( (caps[i]*t+air[j])/(caps[i]+caps[j])
                               for j in range(len(origins)) if j!=i))
            values[i]=min(values[i],bound)
    return tuple(values)


@dataclass(frozen=True,slots=True)
class FrozenPair:
    lower: object
    upper: object

    @property
    def local_gap(self):
        if not (self.lower.routes and self.upper.routes):return None
        return max(0.,self.upper.travel_seconds-self.lower.travel_seconds)


def frozen_pair(profiles,sources,*,lower_overlay=None,upper_overlay=None,upper_allowed_arcs,
                upper_stop_ranges=None,cancel=None,**kwargs):
    """Conditional local lower/upper pair on the same explicit attachments.

    The provider must supply proven lower/upper piece rates and an exhaustive
    lower transfer domain, and verify all upper allowed arcs/stop intervals.
    This checks pointwise ordering on retained arcs, never interprets nominal
    traffic observations as certified. Does not certify unobserved map tiles.
    """
    car=profiles['car']
    lower=CostOverlay(car) if lower_overlay is None else lower_overlay
    upper=CostOverlay(car) if upper_overlay is None else upper_overlay
    if lower.profile is not car or upper.profile is not car:raise ValueError('Overlay profile mismatch')
    allowed=frozenset(upper_allowed_arcs)
    if not allowed<=car.arc_by_key.keys():raise ValueError('Unknown allowed arc')
    # Unknown arcs are removed only in the upper model. Compare all changed
    # piecewise rates at the common partition, not just whole-edge averages.
    changed=set(lower.times)|set(upper.times)
    for n,key in enumerate(changed & allowed):
        if n&255==0:check_cancelled(cancel)
        base=car.base_times[key]
        lo=lower.pieces.get(key,((0.,1.,lower.times.get(key,base)),))
        hi=upper.pieces.get(key,((0.,1.,upper.times.get(key,base)),))
        if any(a_rate>b_rate for a_l,a_r,a_rate in lo for b_l,b_r,b_rate in hi
               if min(a_r,b_r)>max(a_l,b_l)):
            raise ValueError('Lower costs exceed upper costs')
    # No upper restrictions may leak into the optimistic search.
    low=solve_local(profiles,sources,overlay=lower,cancel=cancel,**kwargs)
    high=solve_local(profiles,sources,overlay=upper,allowed_arcs=allowed,
                     stop_ranges=upper_stop_ranges,cancel=cancel,**kwargs)
    if high.routes and (not low.routes or low.travel_seconds>high.travel_seconds+1e-7):
        raise ValueError('Inconsistent local bound pair')
    return FrozenPair(low,high)
