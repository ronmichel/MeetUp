"""Fixed zone egress on the mapped directed pedestrian graph.

A road attachment is a stopping point, not the zone itself. Walking and
driving connect only at shared positive OSM nodes or shared physical
segments. The zone's configured centre remains the exact destination.
"""
from heapq import heappop, heappush
from math import inf, isfinite
from .cancellation import check_cancelled
from .routing import distance, interpolate, radius_snaps, unit_vector
from .multimodal_partition import radius_intervals
from .route_geometry import line
from .search import strictly_covered


class ZoneApproach:
    def __init__(self, car, walk, point, radius, *, cancel=None):
        self.car,self.walk=car,walk
        self.point,self.radius=tuple(point),radius
        # The air distance is only a finite attachment-domain constraint;
        # obstacle checks apply to the real final walking snap, not to an
        # imaginary straight connector from the parking point to the zone.
        base=tuple(c for c in radius_snaps(car.graph,self.point,radius,
            directed_endpoints=True,endpoint_edges=car.by_edge,physical_connector=False)
            if car.target_edges is None or c[0] in car.target_edges)
        self.road_edges=frozenset(j for j,_,_ in base)
        # Exact spherical radius cuts are additional candidate positions,
        # not free connectors. Include them BEFORE selecting the walking
        # recovery policy, so a valid boundary egress can retain the
        # nearest original walking projection.
        self.radius_domains={}
        found={(j,f):d for j,f,d in base}
        vector=unit_vector(self.point)
        for n,j in enumerate(sorted(self.road_edges)):
            if n&255==0:check_cancelled(cancel)
            rows=radius_intervals(car.graph,j,self.point,radius,vector=vector)
            self.radius_domains[j]=rows
            e=car.graph.edges[j]
            a,b=car.graph.nodes[e.u],car.graph.nodes[e.v]
            for l,r in rows:
                for f in (l,r):
                    if (j,f) not in found:
                        d=distance(self.point,interpolate(a,b,f))
                        if d<=radius:found[j,f]=d
        self.road_choices=tuple(sorted(((j,f,d) for (j,f),d in found.items()),
                                       key=lambda x:(x[2],x[0],x[1])))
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
        self._nearest_exhausted=False
        self._nearest_nodes=()
        self._coverage_memo={}
        if not snaps or not self.road_choices:return
        # Prefer the nearest safe pedestrian projection. Only if it is
        # disconnected from every local legal road attachment do we admit
        # other safe walking projections as an explicit recovery.
        nearest=tuple(s for s in snaps if s[2]<=snaps[0][2]+.01)
        self._solve(nearest,cancel)
        if not any(self.cost(j,f)<inf for j,f,_ in self.road_choices) and len(nearest)<len(snaps):
            self.recovered=True
            self._nearest_exhausted=self._exhausted
            self._nearest_nodes=tuple(set(self.labels)|{u for k,_,_ in nearest for u in (walk.edges[k].u,walk.edges[k].v)})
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
        self._exhausted=not heap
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

    def complete(self,coverage,walk_horizon=inf,*,cancel=None):
        """Prove egress labels through the current OSM union.

        A route leaving the union and coming back to the fixed centre
        must spend at least 2*clearance-radius metres walking (with a
        safety margin). Below that horizon unseen foot paths cannot win.
        For longer horizons prove individual endpoint labels or seal their
        weak components. An unreachable sealed island is not a map gap.
        The fallback snap policy is stable only if the original nearest
        snap's directed predecessor domain cannot gain new connections.
        """
        if not self.seeds or coverage is None:return False
        key=coverage.keys
        memo=self._coverage_memo.get(key)
        if memo is None:
            clearance=coverage.clearance(self.point)
            memo=(clearance,{}, {})
            self._coverage_memo={key:memo}
        clearance,boxes,sealed=memo
        if clearance<=self.radius+2.:return False
        def inside(u):
            return strictly_covered(self.walk.nodes[u],key,boxes)
        def all_inside(nodes):
            for i,u in enumerate(nodes):
                if i&255==0:check_cancelled(cancel)
                if not inside(u):return False
            return True
        if self.recovered:
            if 'nearest' not in sealed:
                sealed['nearest']=self._nearest_exhausted and all_inside(self._nearest_nodes)
            if not sealed['nearest']:return False
        if walk_horizon<max(0.,2*clearance-self.radius-4.):return True
        # A reverse search exhausted wholly inside the union proves both
        # finite and missing labels (including directed disconnections).
        if 'reverse' not in sealed:
            sealed['reverse']=self._exhausted and all_inside(set(self.labels)|{
                u for k,_,_ in self.seeds for u in (self.walk.edges[k].u,self.walk.edges[k].v)})
        if sealed['reverse']:return True
        def component_closed(root):
            if root in sealed:return sealed[root]
            seen={root};queue=[root];closed=True
            for i,u in enumerate(queue):
                if i&255==0:check_cancelled(cancel)
                if u in sealed:
                    if not sealed[u]:closed=False;break
                    continue
                if not inside(u):closed=False;break
                # Bound optional proof work. Inconclusive is never sealed.
                if len(seen)>20000:return False
                for j in self.walk.incidence.get(u,()):
                    e=self.walk.edges[j];v=e.v if e.u==u else e.u
                    if v not in seen:seen.add(v);queue.append(v)
            for u in seen:sealed[u]=closed
            return closed
        # Every shared road interior uses one of its endpoint labels or a
        # direct known foot projection. Check endpoints, including those
        # outside the attachment radius on long segments.
        for n,u in enumerate(self.nodes):
            if n&255==0:check_cancelled(cancel)
            lower=max(0.,clearance+max(0.,clearance-distance(self.walk.nodes[u],self.point))-4.)
            if min(self.labels.get(u,inf),walk_horizon)<lower:continue
            if not component_closed(u):return False
        # A local graph may lack the far endpoint of an overhanging road.
        # Such a missing attachment must not certify the full domain.
        for j in self.road_edges:
            e=self.car.graph.edges[j]
            if any(not strictly_covered(self.car.graph.nodes[u],key,boxes) for u in (e.u,e.v)):
                return False
        return True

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


class ZoneWalkingGraphs:
    """A proved local normal-domain graph and an on-demand wider graph.

    A recovery radius that has not been proved on the local union must
    use the whole active union. Construction is synchronous in the routing
    worker, never on the event loop; the snapshot is fixed by the caller.
    """
    def __init__(self,local,proved_radii,build_full):
        self.local=local
        self.proved_radii=frozenset(proved_radii)
        self._build_full=build_full
        self._full=None

    def for_radius(self,radius,*,cancel=None):
        if radius in self.proved_radii:return self.local
        if self._full is None:
            self._full=self._build_full(cancel)
            self._build_full=None
        return self._full


def remember_approach(cache,approach):
    """Retain a graph-local approach under its complete geometric key."""
    key=(approach.point,approach.radius,id(approach.car),id(approach.walk))
    cache[key]=approach
    while len(cache)>4:cache.pop(next(iter(cache)))


def get_approach(car,walking,point,radius,cache=None,*,cancel=None):
    if isinstance(walking,ZoneWalkingGraphs):walking=walking.for_radius(radius,cancel=cancel)
    key=(tuple(point),radius,id(car),id(walking))
    if cache is not None and key in cache:return cache[key]
    approach=ZoneApproach(car,walking,point,radius,cancel=cancel)
    if cache is not None:remember_approach(cache,approach)
    return approach
