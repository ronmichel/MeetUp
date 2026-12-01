"""Exact batched fixed-target sensitivity for strict Car GPS starts.

Reverse states are the same turn-restriction states used by the forward
solver. The search stops only when every requested start is resolved or the
explicit relaxation budget is exhausted. No traffic requests are performed.
"""
from heapq import heappop, heappush
from math import inf,isfinite
from time import monotonic
from .cancellation import check_cancelled
from .driving import strict_gps_choices,position_allowed,target_attachment_choices
from .routing import distance


def reverse_costs(profile, starts, targets, speed, cap, *, overlay=None, cancel=None,
                  work_limit=240_000, immediate=None, deadline=inf, clock=monotonic):
    """Return exact costs for legal strict GPS projections, or a work blocker."""
    starts=tuple(starts);targets=tuple(targets)
    if not starts:return {},0,'estimated'
    times=overlay.times if overlay is not None else {}
    pieces=overlay.pieces if overlay is not None else {}
    def weight(a):return times.get((a.edge,a.forward),a.base_time_s)
    def partial(a,start,end):
        lo,hi=sorted((start,end))
        return sum((min(hi,r)-max(lo,l))*v for l,r,v in
                   pieces.get((a.edge,a.forward),((0.,1.,weight(a)),))
                   if min(hi,r)>max(lo,l))
    states={}
    def at(node):
        if node not in profile.rules:return (profile.state(node),)
        if node not in states:
            states[node]=tuple(sorted({profile.state(node),
                *(profile.state(node,a.way,a.u) for a in profile.incoming.get(node,()))}))
        return states[node]
    # Reverse A* to the entire set of GPS starts. At a root the potential
    # is bounded by the cost of the partial original start arc. A ball
    # enclosing the snapped starts avoids evaluating dozens of distances.
    from .routing import interpolate
    snapped=[interpolate(profile.graph.nodes[profile.graph.edges[j].u],
                         profile.graph.nodes[profile.graph.edges[j].v],f) for j,f,_ in starts]
    origin=snapped[0];radius=max(distance(origin,p) for p in snapped)
    heuristic={}
    def h(node):
        if node not in heuristic:
            heuristic[node]=max(0.,distance(origin,profile.graph.nodes[node])-radius)/cap*(1.-1e-10)
        return heuristic[node]
    pending={};done=set();queue=[];best=[(immediate or {}).get(s,inf) for s in starts];roots={};by_edge={}
    def offer(state,value):
        if not isfinite(value) or state in done or value>=pending.get(state,inf):return
        pending[state]=value;heappush(queue,(value+h(state[0]),value,state))
    for j,t,d in targets:
        if clock()>=deadline:return {},0,'time_limit'
        by_edge.setdefault(j,[]).append((t,d))
        e=profile.graph.edges[j];cost=d/speed
        if t<=1e-9:
            for state in at(e.u):offer(state,cost)
        elif t>=1.-1e-9:
            for state in at(e.v):offer(state,cost)
        else:
            for a in profile.by_edge[j]:
                c=partial(a,0. if a.forward else 1.,t)+cost
                for state in at(a.u):
                    if profile.allowed(state,a):offer(state,c)
    for i,(j,f,_) in enumerate(starts):
        e=profile.graph.edges[j]
        for t,d in by_edge.get(j,()):
            for a in profile.by_edge[j]:
                if (a.forward and t>=f) or (not a.forward and t<=f):
                    best[i]=min(best[i],partial(a,f,t)+d/speed)
        if f<=1e-9 or f>=1.-1e-9:
            node=e.u if f<=1e-9 else e.v
            roots.setdefault(profile.state(node),[]).append((i,0.))
        else:
            for a in profile.by_edge[j]:
                c=partial(a,f,1. if a.forward else 0.)
                if isfinite(c):roots.setdefault(profile.state(a.v,a.way,a.u),[]).append((i,c))
    work=0;iterations=0
    while queue:
        iterations+=1
        if iterations&63==0:
            check_cancelled(cancel)
            if clock()>=deadline:return {},work,'time_limit'
        priority,d,state=heappop(queue)
        if state in done or d!=pending[state]:continue
        if priority>=max(best):break
        done.add(state)
        for i,offset in roots.get(state,()):best[i]=min(best[i],offset+d)
        node=state[0]
        for a in profile.incoming.get(node,()):
            if profile.state(node,a.way,a.u)!=state:continue
            w=weight(a)
            if not isfinite(w):continue
            for predecessor in at(a.u):
                work+=1
                if work>work_limit:return {},work,'work_limit'
                if profile.allowed(predecessor,a):offer(predecessor,d+w)
    if clock()>=deadline:return {},work,'time_limit'
    if any(not isfinite(v) for v in best):return {},work,'incomplete_scenarios'
    return dict(zip(starts,best)),work,'estimated'


def fixed_car_batch(profiles,coverage,points,accuracy,selected,modes,speeds,radii,
                    connector_speeds,cases,*,traffic_overlay=None,traffic_sources=(),
                    zone_walking_graph=None,zone_approach_cache=None,cancel=None,
                    work_limit=None,time_budget=.5,index=None,clock=monotonic):
    """Share one reverse search across equal target/foot/traffic models."""
    deadline=clock()+time_budget
    if work_limit is None:work_limit=40_000 if traffic_sources else 100_000
    car=profiles['car'];anchor=speeds.index(0);target=points[anchor]
    groups={};starts_by_source={};open_components={}
    for i,m in enumerate(modes):
        if m!='car':continue
        found={}
        for p in dict.fromkeys([tuple(points[i]),*(tuple(q[i]) for q in cases)]):
            check_cancelled(cancel)
            if clock()>=deadline:return None,0,'time_limit'
            if p==tuple(target):
                found[p]=None;continue
            choices,competing=strict_gps_choices(car,p,radii[i])
            if not choices:return None,0,'incomplete_scenarios'
            if competing:
                if not hasattr(coverage,'keys'):return None,0,'incomplete_scenarios'
                components,_=car.gps_components
                unknown=set(competing)-open_components.keys()
                if unknown:
                    if index is None:
                        # Without the current graph's open-node index we
                        # cannot cheaply establish competing component closure.
                        return None,0,'incomplete_scenarios'
                    for n,(node,_) in enumerate(index.nodes):
                        if n&63==0:
                            check_cancelled(cancel)
                            if clock()>=deadline:return None,0,'time_limit'
                        label=components.get(node)
                        if label in unknown:
                            open_components[label]=True;unknown.remove(label)
                            if not unknown:break
                    open_components.update((label,False) for label in unknown)
                if any(open_components[label] for label in competing):return None,0,'incomplete_scenarios'
            found[p]=tuple(choices[0])
        starts_by_source[i]=found
        key=(connector_speeds[i],speeds[i],i in traffic_sources)
        groups.setdefault(key,[]).append(i)
    costs={};work=0
    for (foot,cap,active),sources in groups.items():
        if clock()>=deadline:return None,work,'time_limit'
        overlay=traffic_overlay if active else None
        position_filter=None
        if overlay is not None and any(t==inf for t in overlay.times.values()):
            position_filter=position_allowed(car,overlay.times,overlay.pieces)
        targets=target_attachment_choices(car,target,radii[anchor],
            position_filter=position_filter,zone_walking_graph=zone_walking_graph,
            zone_approach_cache=zone_approach_cache,cancel=cancel)
        if clock()>=deadline:return None,work,'time_limit'
        starts=tuple(dict.fromkeys(s for i in sources for s in starts_by_source[i].values() if s is not None))
        immediate={}
        if zone_walking_graph is not None:
            from .zone_approach import get_approach
            approach=get_approach(car,zone_walking_graph,target,radii[anchor],zone_approach_cache,cancel=cancel)
            immediate={s:approach.immediate_cost(s[0],s[1])/foot for s in starts}
        if clock()>=deadline:return None,work,'time_limit'
        result,spent,status=reverse_costs(car,starts,targets,foot,cap,
            overlay=overlay,cancel=cancel,work_limit=max(0,work_limit-work),immediate=immediate,deadline=deadline,clock=clock)
        work+=spent
        if status!='estimated':return None,work,status
        for i in sources:
            costs[i]={p:0. if s is None else result[s] for p,s in starts_by_source[i].items()}
    def arrival(q):return max((costs[i][tuple(q[i])] for i in costs),default=0.)
    return (arrival(points),tuple(arrival(q) for q in cases)),work,'estimated'
