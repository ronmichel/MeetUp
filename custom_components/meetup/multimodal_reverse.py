"""Exact reverse costs for a batch of fixed-goal layered starts.

No timetable approximation, no new snap hypotheses and no restriction
relaxation. All starts share one frozen transfer topology, mode, speed,
terminal domain and traffic model. This cost-only solver is intended for
GPS sensitivity; the forward solver still constructs the route geometry.
"""
from collections import defaultdict
from heapq import heappop,heappush
from math import inf,isfinite
from .cancellation import check_cancelled
from .multimodal import Layer,_Search
from .multimodal_split import SplitTopology,candidate_transfers
from dataclasses import replace


def reverse_costs(profiles,sources,targets,*,overlay=None,allowed_arcs=None,
                  stop_ranges=None,cancel=None,work_limit=40000):
    sources=tuple(sources);targets=tuple(targets)
    if not sources:return (),0
    key=lambda s:(s.mode,s.walking_mps,s.traffic,s.boarding_seconds,s.car_targets)
    if any(key(s)!=key(sources[0]) for s in sources):raise ValueError('Different reverse cost domains')
    search=_Search(profiles,sources[0],overlay,allowed_arcs,stop_ranges,targets,False)
    costs=search.costs
    mode=sources[0].mode
    layers=(Layer.WALK_ACCESS,Layer.DRIVE,Layer.WALK_EGRESS) if mode=='taxi' else (search.initial,)
    states_cache={}
    def states(layer,node):
        k=layer,node
        if k not in states_cache:
            p=costs.profile(layer)
            if node not in p.graph.nodes:return ()
            found={p.state(node)}
            if layer==Layer.DRIVE:
                found.update(_Search.arrive_state(p,a) for a in p.incoming.get(node,()))
                entry=getattr(p,'entry_states',None)
                if entry is not None and node in getattr(p,'virtual',()):
                    for a in (*p.adjacency.get(node,()),*p.incoming.get(node,())):
                        e=p.graph.edges[a.edge]
                        found.update(entry(a.edge,0. if e.u==node else 1.))
            states_cache[k]=tuple(sorted(found))
        return states_cache[k]
    pending={};done=set();heap=[];roots=defaultdict(list);best=[]
    def offer(state,t):
        if isfinite(t) and state not in done and t<pending.get(state,inf):
            pending[state]=t;heappush(heap,(t,state))
    # Reuse the exact forward root and direct-target rules, including a
    # zero-drive mapped egress at an already occupied closed projection.
    for i,source in enumerate(sources):
        check_cancelled(cancel)
        s=_Search(profiles,source,overlay,allowed_arcs,stop_ranges,targets,False)
        s.seed([],i,cancel)
        for st,t in s.pending.items():roots[st].append((i,t))
        direct=s.original_starts if s.initial==Layer.DRIVE else s.starts+s.car_starts
        for start in direct:
            for a in targets+s.car_targets:
                s.consider_target(a,start=start)
        best.append(s.final[0] if s.final is not None else inf)
    # Seed every legal terminal turn state with the actual partial edge
    # plus exact mapped egress cost, using the forward terminal rules.
    for n,target in enumerate(targets+search.car_targets):
        if n&255==0:check_cancelled(cancel)
        driving=mode=='car' or target.layer==Layer.DRIVE
        use=(Layer.DRIVE,) if driving else tuple(l for l in layers if l!=Layer.DRIVE)
        for layer in use:
            p=costs.profile(layer);e=p.graph.edges[target.edge]
            for node in {e.u,e.v}:
                for st in states(layer,node):
                    label=(layer,*st)
                    search.settled[label]=0.;search.final=None
                    search.consider_target(target,state=label)
                    if search.final is not None:offer(label,search.final[0])
    work=0;pops=0
    while heap:
        pops+=1
        if pops&127==0:check_cancelled(cancel)
        d,state=heappop(heap)
        if state in done or d!=pending[state]:continue
        if d>=max(best):break
        done.add(state)
        for i,offset in roots.get(state,()):best[i]=min(best[i],offset+d)
        layer,node,*_=state;p=costs.profile(layer)
        for arc in p.incoming.get(node,()):
            if _Search.arrive_state(p,arc)!=state[1:]:continue
            w=costs.weight(layer,arc)
            if not isfinite(w):continue
            for pred in states(layer,arc.u):
                work+=1
                if work>work_limit:return None,work
                if p.allowed(pred,arc):offer((layer,*pred),d+w)
        if mode!='taxi':continue
        if layer==Layer.DRIVE:
            previous=Layer.WALK_ACCESS
        elif layer==Layer.WALK_EGRESS:
            previous=Layer.DRIVE
        else:continue
        for pred in states(previous,node):
            label=(previous,*pred)
            for transition,next_state in costs.transfers(previous,node,label):
                work+=1
                if work>work_limit:return None,work
                if transition.after==layer and next_state==state[1:]:
                    offer(label,d+transition.seconds)
    check_cancelled(cancel)
    return tuple(best),work


def solve_fixed_batch(profiles,problems,*,overlay=None,allowed_arcs=None,stop_ranges=None,
                      cancel=None,work_limit=40000):
    """Build a single exact transfer view only for identical local domains."""
    problems=tuple(problems)
    if not problems:return (),0
    if any(p.target_point is None or len(p.sources)!=1 for p in problems):
        raise ValueError('Expected single-source fixed problems')
    first=problems[0];source=first.sources[0]
    domain=lambda p:(p.target_point,p.target_attachments,p.sources[0].mode,
                     p.sources[0].walking_mps,p.sources[0].traffic,
                     p.sources[0].boarding_seconds,p.sources[0].car_targets)
    if any(domain(p)!=domain(first) for p in problems):raise ValueError('Different terminal domains')
    cuts=lambda p:candidate_transfers(profiles,p.sources,target_attachments=p.target_attachments,
                                  overlays=(overlay,),stop_ranges=(stop_ranges,),cancel=cancel)
    common=cuts(first)
    if any(cuts(p)!=common for p in problems):raise ValueError('Different transfer domains')
    topo=SplitTopology(profiles,common,cancel=cancel)
    name='car' if source.mode=='car' else 'walking'
    mapped=tuple(replace(p.sources[0],
                         starts=tuple(topo.attachment(name,a) for a in p.sources[0].starts),
                         car_starts=tuple(topo.attachment('car',a) for a in p.sources[0].car_starts),
                         car_targets=tuple(topo.attachment('car',a) for a in p.sources[0].car_targets))
                 for p in problems)
    targets=tuple(topo.attachment(name,a) for a in first.target_attachments[0])
    return reverse_costs(topo.profiles,mapped,targets,overlay=topo.overlay(overlay),
                         allowed_arcs=topo.allowed(allowed_arcs),stop_ranges=topo.stops(stop_ranges),
                         cancel=cancel,work_limit=work_limit)
