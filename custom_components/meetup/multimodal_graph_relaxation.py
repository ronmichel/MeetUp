"""Loaded-graph lower bound independent of continuous transfer positions.

Relax to the undirected union metric graph, ignoring directions, turns,
boarding, stopping and mode restrictions. A real shared-segment transfer
is a continuous path in that union even if never explicitly split there.
This covers unenumerated templates, but not new OSM topology/recovery roots.
"""
from dataclasses import dataclass
from heapq import heapify, heappop, heappush
from math import inf, isfinite, nextafter

from .cancellation import check_cancelled
from .driving import CAR_CAP_KMH
from .routing import distance
from .search import SAFETY_M


@dataclass(frozen=True, slots=True)
class RelaxedGraphBound:
    lower_seconds: float
    settled: int
    complete: bool
    reason: str


def _index(profile,build):
    """Use existing adjacency/index storage, never copy a regional graph."""
    graph=profile.graph
    incidence=vars(graph).get('incidence')
    if incidence is not None:
        return lambda u:((graph.edges[j].v if graph.edges[j].u==u else graph.edges[j].u,
                         graph.edges[j].length) for j in incidence.get(u,()))
    outgoing=vars(profile).get('adjacency');incoming=vars(profile).get('incoming')
    if outgoing is not None and incoming is not None:
        def neighbors(u):
            for a in outgoing.get(u,()):yield a.v,a.length
            for a in incoming.get(u,()):yield a.u,a.length
        return neighbors
    if not build:return None
    incidence=graph.incidence
    return lambda u:((graph.edges[j].v if graph.edges[j].u==u else graph.edges[j].u,
                      graph.edges[j].length) for j in incidence.get(u,()))


def _endpoints(profile,attachments):
    nodes=set()
    for a in attachments:
        e=profile.graph.edges[a.edge];nodes.update((e.u,e.v))
    return nodes


def _distances(indices,roots,targets,budget,cancel):
    """Each target is a predicate; unresolved targets retain frontier LB."""
    heap=[(0.,u) for u in roots]
    # All initial distances are zero, but node ordering still matters.
    heapify(heap);labels=dict.fromkeys(roots,0.)
    found=[None]*len(targets);remaining=set(range(len(targets)))
    settled=0
    while heap and remaining and settled<budget:
        if settled&127==0:check_cancelled(cancel)
        d,u=heappop(heap)
        if labels[u]!=d:continue
        settled+=1
        for i in tuple(remaining):
            if targets[i](u):found[i]=d;remaining.remove(i)
        if not remaining:break
        for neighbors in indices:
            for v,length in neighbors(u):
                if not isfinite(length) or length<0:raise ValueError('Invalid relaxed edge length')
                # Conservative accumulation without a negative incremental
                # weight when a very short edge is below the current ulp.
                value=max(d,nextafter(d+length,-inf))
                if value<labels.get(v,inf):labels[v]=value;heappush(heap,(value,v))
    # If there is no heap, unreachable in this relaxation (not globally).
    frontier=heap[0][0] if heap else inf
    for i in remaining:found[i]=frontier
    check_cancelled(cancel)
    return tuple(found),settled,not remaining or not heap


def relaxed_graph_lower(profiles,problem,*,max_settled=20000,build_indices=False,cancel=None):
    """Conservative time bound for every route in the loaded joint domain.

    Use the original endpoints of every finite source attachment as zero
    cost roots. For two moving sources concatenate their routes at the
    meeting point and reverse the second: relaxed graph distance between
    the two root sets cannot exceed (cap_i+cap_j)*T. This holds for any
    legal continuous transfer or shared-segment meeting coordinate.

    Fixed targets: allow zero-cost termination at either endpoint of any
    explicit attachment or potential zone parking segment. For a radius
    domain the triangle inequality gives an outward superset: any edge
    meeting the ball has endpoint distance <= radius + edge length.
    All egress cost is dropped. Also include the explicitly mapped road
    edges. This does not rely on AP10's inward-rounded radius roots.

    Requires the physical OSM metric and bounded speeds, as indicated by
    problem.geometric. All arc costs must obey the road speed cap (the
    existing CostOverlay contract). For synthetic nonmetric profiles use
    the trivial zero bound. A budget stop never turns a missing label
    into infinity. Index building is opt-in and outside the settled-state
    budget. No new graph, overlay or recovery hypothesis is created.
    """
    if type(max_settled) is not int or max_settled<0:raise ValueError('Invalid graph bound budget')
    check_cancelled(cancel)
    if not problem.geometric:return RelaxedGraphBound(0.,0,False,'nonmetric_model')
    if max_settled==0:return RelaxedGraphBound(0.,0,False,'work_limit')
    sources=problem.sources;walk,car=profiles['walking'],profiles['car']
    if not 1<=len(sources)<=4 or (problem.target_point is None and len(sources)<2):raise ValueError('Invalid joint source count')
    roots=[];caps=[]
    for s in sources:
        if s.mode not in ('walking','car','taxi') or not isfinite(s.walking_mps) or s.walking_mps<=0:raise ValueError('Invalid source')
        p=car if s.mode=='car' else walk
        roots.append(_endpoints(p,s.starts)|_endpoints(car,s.car_starts))
        caps.append((s.walking_mps if s.mode=='walking' else max(s.walking_mps,CAR_CAP_KMH/3.6))*(1.+1e-9))
    if any(not r for r in roots):return RelaxedGraphBound(0.,0,False,'missing_roots')
    indices=tuple(_index(p,build_indices) for p in (walk,car))
    if any(i is None for i in indices):return RelaxedGraphBound(0.,0,False,'index_unavailable')
    def seconds(m,v):return max(0.,nextafter(m/v,-inf)) if isfinite(m) else inf
    lower=0.;used=0;complete=True
    if problem.target_point is None:
        for i in range(len(sources)-1):
            values,n,done=_distances(indices,roots[i],tuple(r.__contains__ for r in roots[i+1:]),max_settled-used,cancel)
            used+=n;complete&=done
            lower=max(lower,*(seconds(d,caps[i]+caps[j]) for j,d in enumerate(values,i+1)))
    else:
        if len(problem.target_attachments)!=len(sources):raise ValueError('Invalid target count')
        approaches=problem.target_approaches or (None,)*len(sources)
        if len(approaches)!=len(sources):raise ValueError('Invalid approach count')
        for i,(s,attachments,approach) in enumerate(zip(sources,problem.target_attachments,approaches)):
            p=car if s.mode=='car' else walk
            terminals=_endpoints(p,attachments)|_endpoints(car,s.car_targets)
            if approach is not None:
                if not isfinite(approach.radius) or approach.radius<0:raise ValueError('Invalid zone radius')
                for n,j in enumerate(approach.road_edges):
                    if n&255==0:check_cancelled(cancel)
                    e=car.graph.edges[j];terminals.update((e.u,e.v))
                # Even an existing vehicle root without a traversable
                # outgoing arc may already be on a valid parking segment.
                for a in (s.starts if s.mode=='car' else s.car_starts):
                    e=car.graph.edges[a.edge]
                    u,v=car.graph.nodes[e.u],car.graph.nodes[e.v]
                    if min(distance(u,problem.target_point),distance(v,problem.target_point))<=approach.radius+distance(u,v)+SAFETY_M:
                        terminals.update((e.u,e.v))
            if not terminals and approach is None:
                complete=False;continue
            def target(u):
                if u in terminals:return True
                if approach is None or u not in car.graph.nodes:return False
                p=car.graph.nodes[u];d=distance(p,problem.target_point)
                if d<=approach.radius+SAFETY_M:return True
                return any(d<=approach.radius+distance(p,car.graph.nodes[v])+SAFETY_M for v,_ in indices[1](u))
            values,n,done=_distances(indices,roots[i],(target,),max_settled-used,cancel)
            used+=n;complete&=done;lower=max(lower,seconds(values[0],caps[i]))
    return RelaxedGraphBound(lower,used,complete,'complete' if complete else 'work_limit')
