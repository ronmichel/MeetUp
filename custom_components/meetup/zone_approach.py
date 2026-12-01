"""Fixed zone egress on the mapped directed pedestrian graph.

A road attachment is a stopping point, not the zone itself. Walking and
driving connect only at shared positive OSM nodes or shared physical
segments. The zone's configured centre remains the exact destination.
"""
from heapq import heappop, heappush
from math import inf, isfinite
from .cancellation import check_cancelled
from .routing import distance, interpolate, radius_snaps
from .route_geometry import line


class ZoneApproach:
    def __init__(self, car, walk, point, radius, *, cancel=None):
        self.car,self.walk=car,walk
        self.point,self.radius=tuple(point),radius
        # The air distance is only a finite attachment-domain constraint;
        # obstacle checks apply to the real final walking snap, not to an
        # imaginary straight connector from the parking point to the zone.
        self.road_choices=tuple(c for c in radius_snaps(car.graph,self.point,radius,
            directed_endpoints=True,endpoint_edges=car.by_edge,physical_connector=False)
            if car.target_edges is None or c[0] in car.target_edges)
        self.road_edges=frozenset(j for j,_,_ in self.road_choices)
        self.shared={}
        self.nodes=set()
        for j in self.road_edges:
            e=car.graph.edges[j]
            shared=[]
            for u in (e.u,e.v):
                if u>=0 and walk.nodes.get(u)==car.graph.nodes[u] and walk.incidence.get(u):
                    self.nodes.add(u)
            if e.u in self.nodes and e.v in self.nodes:
                for k in walk.incidence.get(e.u,()):
                    w=walk.edges[k]
                    if {w.u,w.v}=={e.u,e.v}:shared.append((k,w.u==e.u))
            self.shared[j]=tuple(shared)
        snaps=radius_snaps(walk,self.point,radius)
        self.seeds=()
        self.labels={};self.next={};self.roots={};self.by_seed_edge={}
        self.recovered=False
        if not snaps or not self.road_choices:return
        # Prefer the nearest safe pedestrian projection. Only if it is
        # disconnected from every local legal road attachment do we admit
        # other safe walking projections as an explicit recovery.
        nearest=tuple(s for s in snaps if s[2]<=snaps[0][2]+.01)
        self._solve(nearest,cancel)
        if not any(self.cost(j,f)<inf for j,f,_ in self.road_choices) and len(nearest)<len(snaps):
            self.recovered=True
            self._solve(snaps,cancel)

    def _solve(self,seeds,cancel):
        self.seeds=tuple(seeds);self.by_seed_edge={}
        for k,f,d in seeds:self.by_seed_edge.setdefault(k,[]).append((f,d))
        graph=self.walk
        pending={};nxt={};roots={};heap=[];done={}
        def offer(node,cost,next_node,root=None):
            if cost>=pending.get(node,inf):return
            pending[node]=cost;nxt[node]=next_node
            if root is not None:roots[node]=root
            else:roots.pop(node,None)
            heappush(heap,(cost,node))
        for k,f,d in seeds:
            e=graph.edges[k]
            if e.forward or f<=1e-9:offer(e.u,d+f*e.length,None,(k,f,d))
            if e.backward or f>=1.-1e-9:offer(e.v,d+(1-f)*e.length,None,(k,f,d))
        needed=set(self.nodes)
        count=0
        while heap and needed:
            count+=1
            if count&255==0:check_cancelled(cancel)
            d,u=heappop(heap)
            if u in done or d!=pending[u]:continue
            done[u]=d;needed.discard(u)
            for v,length in graph.reverse_adjacency.get(u,()):
                if v not in done:offer(v,d+length,u)
        self.labels=done
        self.next={u:nxt[u] for u in done}
        self.roots={u:r for u,r in roots.items() if u in done}

    def _best(self,j,f):
        e=self.car.graph.edges[j]
        candidates=[]
        if f<=1e-9 and e.u in self.labels:candidates.append((self.labels[e.u],0,e.u,None))
        if f>=1.-1e-9 and e.v in self.labels:candidates.append((self.labels[e.v],0,e.v,None))
        for k,same in self.shared.get(j,()):
            w=self.walk.edges[k];x=f if same else 1-f
            if w.forward and w.v in self.labels:
                candidates.append(((1-x)*w.length+self.labels[w.v],0,w.v,None))
            if w.backward and w.u in self.labels:
                candidates.append((x*w.length+self.labels[w.u],0,w.u,None))
            for t,d in self.by_seed_edge.get(k,()):
                if (t>=x and w.forward) or (t<=x and w.backward) or abs(t-x)<1e-9:
                    candidates.append((abs(x-t)*w.length+d,1,k,t))
        return min(candidates) if candidates else (inf,0,0,None)

    def cost(self,j,f):
        return self._best(j,f)[0]

    def immediate_cost(self,j,f):
        """Already at this road position: no vehicle traversal is required.

        The finite target domain and legal pedestrian connectivity still
        apply. A car-only closure does not invalidate an existing position.
        """
        if j not in self.road_edges:return inf
        e=self.car.graph.edges[j]
        p=interpolate(self.car.graph.nodes[e.u],self.car.graph.nodes[e.v],f)
        if distance(p,self.point)>self.radius:return inf
        return self.cost(j,f)

    def choices(self,position_filter=None,extra_fractions=None,*,cancel=None):
        found={(j,f) for j,f,_ in self.road_choices}
        # Traffic may introduce a closure boundary on a shared road. Include
        # it in the same pedestrian model, not as a straight-line shortcut.
        if extra_fractions is not None:
            for j in self.road_edges:
                e=self.car.graph.edges[j]
                for f in extra_fractions(j):
                    if 0.<f<1. and distance(self.point,interpolate(self.car.graph.nodes[e.u],self.car.graph.nodes[e.v],f))<=self.radius:
                        found.add((j,f))
        # The exact nearest foot projection is an additional transfer
        # candidate when it lies on a legally stoppable shared road.
        for j,shared in self.shared.items():
            for k,same in shared:
                for f,_ in self.by_seed_edge.get(k,()):
                    x=f if same else 1-f
                    e=self.car.graph.edges[j]
                    if distance(self.point,interpolate(self.car.graph.nodes[e.u],self.car.graph.nodes[e.v],x))<=self.radius:
                        found.add((j,x))
        out=[]
        for n,(j,f) in enumerate(sorted(found)):
            if n&255==0:check_cancelled(cancel)
            if position_filter is not None and not position_filter(j,f):continue
            cost=self.cost(j,f)
            if isfinite(cost):out.append((j,f,cost))
        return sorted(out,key=lambda a:(a[2],a[0],a[1]))

    def complete(self,coverage,walk_horizon=inf):
        # A newly introduced foot path can improve an attachment only by
        # leaving the covered region or changing the nearest walking snap.
        # This conservative test also refuses proof for disconnected local
        # candidates and for fallback to another pedestrian component.
        if self.recovered or not self.seeds or coverage is None:return False
        clearance=coverage.clearance(self.point)
        if clearance<=self.radius+2.:return False
        if walk_horizon<clearance-2.:return True
        return all(self.cost(j,f)<clearance-2. for j,f,_ in self.road_choices
                   if self.shared.get(j) or f<=1e-9 or f>=1.-1e-9) and all(
            self.labels.get(u,inf)<clearance-2. for u in self.nodes)

    def geometry(self,j,f):
        cost,kind,key,t=self._best(j,f)
        if not isfinite(cost):return None
        e=self.car.graph.edges[j]
        road=interpolate(self.car.graph.nodes[e.u],self.car.graph.nodes[e.v],f)
        points=[road]
        if kind==1:
            w=self.walk.edges[key];last=interpolate(self.walk.nodes[w.u],self.walk.nodes[w.v],t)
        else:
            u=key
            while True:
                p=self.walk.nodes[u]
                if p!=points[-1]:points.append(p)
                v=self.next[u]
                if v is None:
                    k,t,_=self.roots[u];w=self.walk.edges[k]
                    last=interpolate(self.walk.nodes[w.u],self.walk.nodes[w.v],t)
                    break
                u=v
        if last!=points[-1]:points.append(last)
        return [v for v in (line(points,'foot',purpose='walking_egress'),
                            line((last,self.point),'snap',purpose='zone_walking_snap')) if v is not None]


def get_approach(car,walking,point,radius,cache=None,*,cancel=None):
    key=(tuple(point),radius,id(car),id(walking))
    if cache is not None and key in cache:return cache[key]
    approach=ZoneApproach(car,walking,point,radius,cancel=cancel)
    if cache is not None:
        cache[key]=approach
        while len(cache)>4:cache.pop(next(iter(cache)))
    return approach
