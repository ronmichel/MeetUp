"""Split-independent static fixed-goal potential for regional GPS solves.

Relax the original graph to undirected weighted arcs and unlimited mode
changes. Both endpoints of every possible terminal edge have zero cost.
All interior points of those terminal edges also have zero potential.
On other split edges interpolate the relaxed endpoint distances via
the cheapest parallel full-edge rate. This represents every actual
split suffix, without assuming that any particular GPS transfer exists.
"""
from collections import OrderedDict
from heapq import heappop,heappush
from math import inf
from .cancellation import check_cancelled

MAX_NODES=20000
MAX_FIELDS=2
# Round costs down consistently in both original and split traversals.
MARGIN=1.-1e-9


def _weight(name,arc,speed):
    return (arc.length/speed if name=='walking' else arc.base_time_s)*MARGIN


def _edge_key(graph,j):
    e=graph.edges[j]
    return tuple(sorted(((e.u,graph.nodes[e.u]),(e.v,graph.nodes[e.v]))))


def _build_field(profiles,speed,terminals,max_nodes,cancel):
    pending={};heap=[];settled={}
    terminal_segments=set()
    def offer(key,t):
        if t<pending.get(key,inf):
            pending[key]=t;heappush(heap,(t,key))
    for i,(name,j) in enumerate(terminals):
        if i&127==0:check_cancelled(cancel)
        pair=_edge_key(profiles[name].graph,j)
        terminal_segments.add(pair)
        for key in pair:offer(key,0.)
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
        for name,p in profiles.items():
            if name not in ('walking','car') or p.graph.nodes.get(u)!=pos:continue
            for arc in p.incoming.get(u,()):
                v=(arc.u,p.graph.nodes[arc.u])
                if v not in settled:offer(v,d+_weight(name,arc,speed))
            for arc in p.adjacency.get(u,()):
                v=(arc.v,p.graph.nodes[arc.v])
                if v not in settled:offer(v,d+_weight(name,arc,speed))
    check_cancelled(cancel)
    return settled,floor,frozenset(terminal_segments)


def gps_fixed_potential(profiles,topology,source,targets,*,max_nodes=MAX_NODES,cancel=None):
    """Reuse an immutable distance field; bind virtual nodes only locally.

    Cache keys do not depend on start attachments or target fractions:
    the deliberate zero-cost whole-terminal-edge relaxation covers all
    such fractions. The source speed and exact terminal edge identities
    are essential. No field is shared across different original profiles.
    """
    if source.mode!='taxi' or source.traffic or topology.original is not profiles:
        raise ValueError('Expected static Taxi split topology')
    check_cancelled(cancel)
    terminals=tuple(sorted({*(('walking',a.edge) for a in targets),
                            *(('car',a.edge) for a in source.car_targets)}))
    if not terminals:return None,False
    walk,car=profiles['walking'],profiles['car']
    memo=walk.__dict__.setdefault('_gps_fixed_fields',OrderedDict())
    key=(id(car),source.walking_mps,terminals,max_nodes)
    old=memo.get(key)
    hit=old is not None and old[0] is car
    if hit:
        memo.move_to_end(key)
        settled,floor,terminal_segments=old[1]
    else:
        field=_build_field(profiles,source.walking_mps,terminals,max_nodes,cancel)
        settled,floor,terminal_segments=field
        memo[key]=(car,field)
        while len(memo)>MAX_FIELDS:memo.popitem(last=False)
    virtual={}
    for i,(node,(u,v,f)) in enumerate(topology.virtual_locations.items()):
        if i&127==0:check_cancelled(cancel)
        a,b=(u,walk.graph.nodes[u]),(v,walk.graph.nodes[v])
        if (a,b) in terminal_segments:
            value=0.
        else:
            rate=min((_weight(name,arc,source.walking_mps)
                      for name,p in (('walking',walk),('car',car))
                      for j in p.meeting_segments[u,v]
                      for arc in p.by_edge[j]),default=0.)
            value=min(floor,settled.get(a,floor)+f*rate,
                            settled.get(b,floor)+(1.-f)*rate)
        virtual[node]=value
    def potential(node,pos):
        if node in virtual and topology.virtual[node]==pos:return virtual[node]
        return settled.get((node,pos),floor)
    return potential,hit
