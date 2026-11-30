"""Display-only GeoJSON from the selected solver witness; no routing requests."""
from math import isclose
from .cancellation import check_cancelled


def line(points, mode, *, charged=True, purpose='network'):
    coords=[]
    for lat,lon in points:
        coord=[lon,lat]  # RFC 7946: longitude first.
        if not coords or coord!=coords[-1]:
            coords.append(coord)
    if len(coords)<2:
        return None
    return {'type':'Feature','geometry':{'type':'LineString','coordinates':coords},
            'properties':{'mode':mode,'charged':charged,'purpose':purpose}}


def route_features(origin, destination, network, mode, *, strict=False, fixed=False):
    """Keep estimated straight connectors separate from actual graph edges."""
    if network is None:
        return None
    if not network:
        return []
    parts=[line((origin,network[0]),'snap',charged=not strict,
                purpose='gps_correction' if strict else 'walking_access'),
           line(network,mode)]
    if fixed:
        parts.append(line((network[-1],destination),'snap',purpose='walking_egress'))
    return [part for part in parts if part is not None]


def local_features(origin,destination):
    part=line((origin,destination),'snap',purpose='local_estimate')
    return [part] if part is not None else []


def collection(features):
    return {'type':'FeatureCollection','features':list(features)}


def trace_labels(view, labels, node, roots, *, reverse=False, speed=1., cancel=None, seed_offsets=None):
    """Follow tight directed edges in already settled labels.

    For forward search, trace backwards to the source; for reverse search,
    follow original outgoing arcs to an exact target seed. Only visit route
    vertices, not the whole graph. Strictly descending positive labels
    prevent cycles. Missing witnesses fail closed without inventing a line.
    """
    path=[view.nodes[node]]
    target_offset=seed_offsets.get(node) if seed_offsets is not None else None
    while True:
        if len(path)&255==0:
            check_cancelled(cancel)
        cost=labels.get(node)
        if cost is None:
            return None
        if (node in roots and (seed_offsets is None or roots[node]==target_offset)
                and isclose(cost,roots[node],rel_tol=1e-10,abs_tol=1e-6)):
            return path if reverse else list(reversed(path))
        candidates=[]
        for j in view.incident(node):
            e=view.edge(j)
            if e.u==node and (e.forward if reverse else e.backward):
                other=e.v
            elif e.v==node and (e.backward if reverse else e.forward):
                other=e.u
            else:
                continue
            if seed_offsets is not None and seed_offsets.get(other)!=target_offset:
                continue
            value=labels.get(other)
            if value is not None and value<cost and isclose(value+e.length/speed,cost,rel_tol=1e-10,abs_tol=1e-6):
                candidates.append((abs(value+e.length/speed-cost),other))
        if not candidates:
            return None
        _,node=min(candidates)
        path.append(view.nodes[node])
