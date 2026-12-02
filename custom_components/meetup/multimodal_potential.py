"""Bounded reverse potential for fixed layered destinations.

The relaxed graph identifies only equal (OSM node, coordinate) pairs.
It forgets turn states and permits unlimited switches at shared nodes.
Every real suffix is therefore represented, possibly with cheaper costs.
The truncated Dijkstra floor is a consistent lower bound outside the
settled reverse domain; no new graph or reverse turn-state index is built.
"""
from heapq import heappop,heappush
from math import inf
from .cancellation import check_cancelled


def fixed_potential(profiles,source,targets,*,max_nodes=20000,cancel=None):
    names=('walking','car') if source.mode=='taxi' else ('car',) if source.mode=='car' else ('walking',)
    walking=source.walking_mps
    terminal=tuple(('car' if source.mode=='car' else 'walking',a) for a in targets)
    if source.mode=='taxi':terminal+=tuple(('car',a) for a in source.car_targets)
    # A profile owns the memo; retain at most two other profile identities.
    owner=profiles[names[0]]
    identity=tuple(profiles[n] for n in names)
    key=(tuple(id(p) for p in identity),walking,source.mode,terminal,max_nodes)
    memo=owner.__dict__.setdefault('_layered_fixed_potentials',{})
    old=memo.get(key)
    if old is not None and all(a is b for a,b in zip(old[0],identity)):
        return old[1]
    pending={};heap=[];settled={}
    def offer(key,t):
        if t<pending.get(key,inf):
            pending[key]=t;heappush(heap,(t,key))
    def weight(name,arc):
        return arc.length/walking if name=='walking' else arc.base_time_s
    # Both endpoint partial approaches are relaxed over turn restrictions.
    # An exact endpoint is legal even without an arc arriving there.
    for i,(name,a) in enumerate(terminal):
        if i&255==0:check_cancelled(cancel)
        p=profiles[name];e=p.graph.edges[a.edge];f=a.fraction
        if f==0.:offer((e.u,p.graph.nodes[e.u]),a.seconds)
        if f==1.:offer((e.v,p.graph.nodes[e.v]),a.seconds)
        for arc in p.by_edge[a.edge]:
            part=f if arc.forward else 1.-f
            offer((arc.u,p.graph.nodes[arc.u]),a.seconds+part*weight(name,arc)*(1.-1e-10))
    floor=0.;pops=0
    while heap:
        pops+=1
        if pops&255==0:check_cancelled(cancel)
        d,k=heappop(heap)
        if k in settled or d!=pending[k]:continue
        floor=d
        if len(settled)>=max_nodes:break
        settled[k]=d
        u,pos=k
        for name in names:
            p=profiles[name]
            if p.graph.nodes.get(u)!=pos:continue
            for arc in p.incoming.get(u,()):
                v=(arc.u,p.graph.nodes[arc.u])
                if v not in settled:offer(v,d+weight(name,arc)*(1.-1e-10))
    def value(node,pos):
        return settled.get((node,pos),floor)
    memo[key]=(identity,value)
    while len(memo)>2:memo.pop(next(iter(memo)))
    return value


def monotone_overlay(overlay):
    """Static potential is usable only if every observed piece is no faster."""
    if overlay is None:return True
    base=overlay.profile.base_times
    return all(t>=base[k]*(1.-1e-12) and
               all(rate>=base[k]*(1.-1e-12) for _,_,rate in overlay.pieces.get(k,()))
               for k,t in overlay.times.items())
