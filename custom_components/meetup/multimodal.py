"""Experimental layered local minimax solver.

Exact for the supplied graph, explicit GPS attachments, and node transfers.
No map-boundary or traffic-provider certificate is claimed here. The existing
production solvers remain the reference until those proof adapters are ready.
"""
from collections import defaultdict
from dataclasses import dataclass
from enum import IntEnum
from heapq import heappop, heappush
from math import inf, isfinite

from .cancellation import check_cancelled
from .driving import CostOverlay, minimax_fractions, open_at
from .routing import interpolate,distance
from .driving import CAR_CAP_KMH


class Layer(IntEnum):
    WALK_ACCESS = 0
    DRIVE = 1
    WALK_EGRESS = 2


@dataclass(frozen=True, slots=True)
class Attachment:
    """An externally validated projection; seconds includes GPS connector."""
    edge: int
    fraction: float
    seconds: float = 0.
    layer: Layer | None = None


@dataclass(frozen=True, slots=True)
class Source:
    mode: str
    walking_mps: float
    starts: tuple
    traffic: bool = False
    boarding_seconds: float = 0.
    car_starts: tuple = ()
    car_targets: tuple = ()


@dataclass(frozen=True, slots=True)
class Segment:
    layer: Layer
    edge: int
    forward: bool
    start: float
    end: float


@dataclass(frozen=True, slots=True)
class Transfer:
    before: Layer
    after: Layer
    node: int | None
    car_edge: int
    fraction: float
    seconds: float


@dataclass(frozen=True, slots=True)
class Route:
    seconds: float
    start: Attachment
    steps: tuple
    target: Attachment | None = None
    car_stop: tuple | None = None


@dataclass(frozen=True, slots=True)
class LocalResult:
    point: tuple | None
    routes: tuple
    settled: int
    cutoff: tuple
    # (node, coordinate, tuple of per-source lower prefix labels).
    boundary: tuple = ()

    @property
    def travel_seconds(self):
        return max((r.seconds for r in self.routes), default=inf)

    @property
    def individual_seconds(self):
        return tuple(r.seconds for r in self.routes)


def _segment(a, layer, start, end):
    return Segment(layer, a.edge, a.forward, start, end)


class _Costs:
    """One immutable cost view per source; separate profile edge namespaces."""
    def __init__(self, profiles, source, overlay, allowed_arcs, stop_ranges):
        self.profiles = profiles
        self.source = source
        self.overlay = overlay if source.traffic else None
        self.allowed_arcs = allowed_arcs if source.traffic else None
        self.stop_ranges = stop_ranges if source.traffic else None
        self.support = {}

    def profile(self, layer):
        return self.profiles['car' if layer == Layer.DRIVE else 'walking']

    def weight(self, layer, a):
        if layer != Layer.DRIVE:
            return a.length / self.source.walking_mps
        key = (a.edge, a.forward)
        if self.allowed_arcs is not None and key not in self.allowed_arcs:
            return inf
        return self.overlay.times.get(key, a.base_time_s) if self.overlay is not None else a.base_time_s

    def pieces(self, layer, a):
        key = (a.edge, a.forward)
        if layer == Layer.DRIVE and self.overlay is not None and (self.allowed_arcs is None or key in self.allowed_arcs):
            pieces = self.overlay.pieces.get(key)
            if pieces is not None:
                return pieces
        return ((0., 1., self.weight(layer, a)),)

    def partial(self, layer, a, start, end):
        if start == end:
            return 0.
        if (end > start) != a.forward:
            return inf
        lo, hi = sorted((start, end))
        if lo == 0. and hi == 1.:
            return self.weight(layer, a)
        return sum((min(hi, r)-max(lo, l))*rate
                   for l,r,rate in self.pieces(layer,a) if min(hi,r)>max(lo,l))

    def position_edges(self,edge,fraction):
        p=self.profiles['car']
        split=getattr(p,'position_edges',None)
        return ((edge,fraction),) if split is None else split(edge,fraction)

    def position_open(self, edge, fraction):
        p=self.profiles['car']
        return any(open_at(self.pieces(Layer.DRIVE,a),f)
                   for j,f in self.position_edges(edge,fraction) for a in p.by_edge[j])

    def stop(self, edge, fraction):
        p = self.profiles['car']
        for j,f in self.position_edges(edge,fraction):
            if p.target_edges is not None and j not in p.target_edges:continue
            if self.stop_ranges is not None and not any(l<=f<=r for l,r in self.stop_ranges.get(j,())):continue
            if any(open_at(self.pieces(Layer.DRIVE,a),f) for a in p.by_edge[j]):return True
        return False

    def stop_supports(self,node):
        if node not in self.support:
            p=self.profiles['car']
            supports=[]
            seen=set()
            virtual=node in getattr(p,'virtual',())
            if node in p.stops:
                for arcs in (p.adjacency.get(node,()),p.incoming.get(node,())):
                    for a in arcs:
                        if a.edge in seen:continue
                        seen.add(a.edge)
                        e=p.graph.edges[a.edge]
                        f=0. if e.u==node else 1.
                        if self.stop(a.edge,f):
                            supports.append((a.edge,f))
                            if not virtual:break
                    if supports and not virtual:break
            self.support[node]=tuple(supports)
        return self.support[node]

    def stop_support(self,node,state=None):
        p=self.profiles['car']
        compatible=getattr(p,'state_edge_compatible',None)
        return next((support for support in self.stop_supports(node)
                     if state is None or compatible is None or compatible(state,support[0])),None)

    def transfers(self,layer,node,state):
        if self.source.mode!='taxi' or layer==Layer.WALK_EGRESS or node<0:return
        walk,car=self.profiles['walking'],self.profiles['car']
        if node not in walk.graph.nodes or node not in car.graph.nodes or walk.graph.nodes[node]!=car.graph.nodes[node]:return
        if layer==Layer.DRIVE:
            support=self.stop_support(node,state[1:])
            if support is not None:
                yield Transfer(layer,Layer.WALK_EGRESS,node,*support,0.),walk.state(node)
            return
        entry=getattr(car,'entry_states',None)
        seen=set()
        for j,f in self.stop_supports(node):
            states=(car.state(node),) if entry is None else entry(j,f)
            for st in states:
                if st not in seen:
                    seen.add(st)
                    yield Transfer(layer,Layer.DRIVE,node,j,f,self.source.boarding_seconds),st


class _Search:
    def __init__(self, profiles, source, overlay, allowed_arcs, stop_ranges, targets, continuous_alight):
        if source.mode not in ('walking','car','taxi') or not isfinite(source.walking_mps) or source.walking_mps<=0:
            raise ValueError('Invalid source')
        if not isfinite(source.boarding_seconds) or source.boarding_seconds<0:
            raise ValueError('Invalid boarding cost')
        if source.traffic and source.mode=='walking':
            raise ValueError('Walking does not consume traffic')
        self.costs=_Costs(profiles,source,overlay,allowed_arcs,stop_ranges)
        self.initial=Layer.DRIVE if source.mode=='car' else Layer.WALK_ACCESS
        self.terminal=(Layer.DRIVE,) if source.mode=='car' else (Layer.WALK_ACCESS,Layer.WALK_EGRESS) if source.mode=='taxi' else (Layer.WALK_ACCESS,)
        self.start_profile=self.costs.profile(self.initial)
        self.end_profile=self.costs.profile(self.terminal[0])
        self.starts=tuple(source.starts)
        self.car_starts=tuple(source.car_starts) if source.mode=='taxi' else ()
        self.targets=None if targets is None else tuple(targets)
        self.car_targets=tuple(source.car_targets) if targets is not None and source.mode=='taxi' else ()
        for group,profile in ((self.starts,self.start_profile),(self.targets or (),self.end_profile),
                              (self.car_starts+self.car_targets,profiles.get('car'))):
            for a in group:
                if not 0<=a.edge<len(profile.graph.edges) or not 0<=a.fraction<=1 or not isfinite(a.seconds) or a.seconds<0:
                    raise ValueError('Invalid attachment')
        # A verified search cannot seed a wholly unknown or closed car
        # projection. Explicit walking attachments are model-independent.
        if self.initial==Layer.DRIVE:
            self.starts=tuple(a for a in self.starts if self.costs.position_open(a.edge,a.fraction))
        self.pending={}
        self.settled={}
        self.parents={}
        self.roots={}
        self.at_node=defaultdict(list)
        self.drive_at_node=defaultdict(list) if continuous_alight and source.mode=='taxi' and targets is None else None
        self.arrivals={}
        self.direct=defaultdict(list)
        self.drive_direct=defaultdict(list)
        self.target_nodes=defaultdict(list)
        self.final=None
        self.priority=lambda state,t:t
        self.access_times={}
        if self.targets is not None:
            for a in self.targets+self.car_targets:
                layer=Layer.DRIVE if a.layer==Layer.DRIVE or source.mode=='car' else Layer.WALK_ACCESS
                e=self.costs.profile(layer).graph.edges[a.edge]
                self.target_nodes[layer,e.u].append(a)
                if e.v!=e.u:self.target_nodes[layer,e.v].append(a)

    @staticmethod
    def arrive_state(profile,a):
        # Split views can preserve the original incoming way/previous node
        # at a real junction and disallow mid-segment changes of car arc.
        custom=getattr(profile,'arrive_state',None)
        return profile.state(a.v,a.way,a.u) if custom is None else custom(a)

    def offer(self,heap,i,state,t,parent,step,root):
        if isfinite(t) and t<self.pending.get(state,inf):
            self.pending[state]=t
            self.parents[state]=(parent,step)
            self.roots[state]=root
            heappush(heap,(self.priority(state,t),t,i,state))

    def seed(self,heap,i,cancel):
        starts=tuple((self.initial,a) for a in self.starts)+tuple((Layer.DRIVE,a) for a in self.car_starts)
        for n,(layer,start) in enumerate(starts):
            p=self.costs.profile(layer)
            if n&255==0:check_cancelled(cancel)
            e=p.graph.edges[start.edge]
            f=start.fraction
            if layer in self.terminal:self.direct[start.edge].append(start)
            if layer==Layer.DRIVE and self.costs.source.mode=='taxi':
                self.drive_direct[start.edge].append(start)
            if f in (0.,1.):
                node=e.u if f==0. else e.v
                entry=getattr(p,'entry_states',None)
                states=entry(start.edge,f) if layer==Layer.DRIVE and entry is not None else (p.state(node),)
                for st in states:self.offer(heap,i,(layer,*st),start.seconds,None,None,start)
                if layer==Layer.DRIVE and self.costs.source.mode=='taxi':
                    # Existing vehicle position may be closed to new traffic.
                    # A zero-drive walking continuation needs only a real
                    # shared pedestrian node, not an open driving interval.
                    walk=self.costs.profiles['walking']
                    if (node>=0 and walk.graph.nodes.get(node)==p.graph.nodes[node] and node in walk.stops
                            and (p.target_edges is None or start.edge in p.target_edges)):
                        step=Transfer(Layer.DRIVE,Layer.WALK_EGRESS,node,start.edge,f,0.)
                        self.offer(heap,i,(Layer.WALK_EGRESS,*walk.state(node)),start.seconds,None,step,start)
            else:
                for a in p.by_edge[start.edge]:
                    end=1. if a.forward else 0.
                    t=start.seconds+self.costs.partial(layer,a,f,end)
                    self.offer(heap,i,(layer,*self.arrive_state(p,a)),t,None,_segment(a,layer,f,end),start)

    def route(self,state,tail,root,seconds,target=None,*,cancel=None):
        steps=[] if tail is None else list(reversed(tail)) if isinstance(tail,tuple) else [tail]
        car_stop=None
        if self.terminal[0]==Layer.DRIVE or (target is not None and target.layer==Layer.DRIVE):
            if target is not None:car_stop=(target.edge,target.fraction)
            elif tail is not None:car_stop=(tail.edge,tail.end)
            elif state is not None:car_stop=self.costs.stop_support(state[1],state[1:])
        elif self.drive_at_node is not None and target is None:
            if isinstance(tail,tuple) and isinstance(tail[-1],Transfer):
                car_stop=(tail[-1].car_edge,tail[-1].fraction)
            elif state is not None and state[0]==Layer.DRIVE:
                car_stop=self.costs.stop_support(state[1],state[1:])
        if state is not None:root=self.roots[state]
        while state is not None:
            if len(steps)&255==0:check_cancelled(cancel)
            state,step=self.parents[state]
            if step is not None:steps.append(step)
        return Route(seconds,root,tuple(reversed(steps)),target,car_stop)

    def consider_target(self,target,state=None,start=None):
        """One exact target projection (or endpoint); retain a real witness."""
        driving=self.terminal[0]==Layer.DRIVE or target.layer==Layer.DRIVE
        profile=self.costs.profile(Layer.DRIVE if driving else Layer.WALK_ACCESS)
        e=profile.graph.edges[target.edge]
        f=target.fraction
        if driving and not self.costs.stop(target.edge,f):
            return
        if state is not None:
            layer,node,*_=state
            if (layer==Layer.DRIVE)!=driving:return
            t=self.settled[state]
            if (node==e.u and f==0.) or (node==e.v and f==1.):
                compatible=getattr(profile,'state_edge_compatible',None)
                if layer!=Layer.DRIVE or compatible is None or compatible(state[1:],target.edge):
                    self._finish(t+target.seconds,state,None,None,target)
                return
            arcs=(a for a in profile.by_edge[target.edge]
                  if a.u==node and profile.allowed(state[1:],a))
        else:
            layer=Layer.DRIVE if start.layer==Layer.DRIVE else self.initial
            if (layer==Layer.DRIVE)!=driving or start.edge!=target.edge:return
            t=start.seconds
            if start.fraction==f:
                self._finish(t+target.seconds,None,None,start,target)
                return
            arcs=iter(profile.by_edge[target.edge])
        for a in arcs:
            origin=start.fraction if start is not None else 0. if a.forward else 1.
            cost=self.costs.partial(layer,a,origin,f)
            self._finish(t+cost+target.seconds,state,_segment(a,layer,origin,f),start,target)

    def _finish(self,t,state,tail,root,target):
        if isfinite(t) and (self.final is None or t<self.final[0]):
            self.final=(t,state,tail,root,target)

    def terminal_node(self, state):
        layer,node,*_=state
        if layer==Layer.DRIVE and (layer in self.terminal or self.drive_at_node is not None):
            return self.costs.stop_support(node,state[1:]) is not None
        if layer not in self.terminal:return False
        return node in self.end_profile.stops

    def reached_segments(self,cancel):
        keys=set()
        p=self.end_profile
        for n,(layer,node,*_) in enumerate(self.settled):
            if n&255==0:check_cancelled(cancel)
            if layer not in self.terminal:continue
            for a in p.adjacency.get(node,()):
                keys.add(tuple(sorted((a.u,a.v))))
        for j in self.direct:
            e=p.graph.edges[j]
            keys.add(tuple(sorted((e.u,e.v))))
        if self.drive_at_node is not None:
            car=self.costs.profiles['car']
            for j in self.drive_direct:
                e=car.graph.edges[j];key=tuple(sorted((e.u,e.v)))
                if key in car.meeting_segments:keys.add(key)
            for n,node in enumerate(self.drive_at_node):
                if n&255==0:check_cancelled(cancel)
                for a in car.adjacency.get(node,()):
                    key=tuple(sorted((a.u,a.v)))
                    if key in car.meeting_segments:keys.add(key)
        return keys

    def meeting_geometry(self,key):
        u,v=key
        profiles=(self.end_profile,) if self.drive_at_node is None else (self.end_profile,self.costs.profiles['car'])
        return {(p.graph.nodes[u],p.graph.nodes[v]) for p in profiles if key in p.meeting_segments}

    def lines(self,key,best,geometry):
        p=self.end_profile
        lines=[]
        u,v=key
        walk_matches=(u in p.graph.nodes and v in p.graph.nodes and
                      (p.graph.nodes[u],p.graph.nodes[v])==geometry)
        for j in p.meeting_segments.get(key,()) if walk_matches else ():
            e=p.graph.edges[j]
            canonical=e.u==key[0]
            for a in p.by_edge[j]:
                for state in self.at_node.get(a.u,()):
                    if not p.allowed(state[1:],a):continue
                    t=self.settled[state]
                    if t<=best:self._lines(lines,state[0],a,canonical,0. if a.forward else 1.,t,state,None)
                for root in self.direct.get(j,()):
                    if root.seconds<=best:self._lines(lines,self.initial,a,canonical,root.fraction,root.seconds,None,root)
        # A taxi may alight exactly at the chosen interior meeting point
        # on a legal shared segment. No post-alighting walk is then needed.
        if self.drive_at_node is not None:
            car=self.costs.profiles['car']
            u,v=key
            if (u in car.graph.nodes and v in car.graph.nodes and
                    (car.graph.nodes[u],car.graph.nodes[v])==geometry):
                for j in car.meeting_segments.get(key,()):
                    e=car.graph.edges[j]
                    canonical=e.u==u
                    for a in car.by_edge[j]:
                        for root in self.drive_direct.get(j,()):
                            if root.seconds<=best:self._lines(lines,Layer.DRIVE,a,canonical,root.fraction,root.seconds,None,root)
                        for state in self.drive_at_node.get(a.u,()):
                            if not car.allowed(state[1:],a):continue
                            t=self.settled[state]
                            if t<=best:self._lines(lines,Layer.DRIVE,a,canonical,0. if a.forward else 1.,t,state,None)
        return lines

    def _lines(self,lines,layer,a,canonical,start,t,state,root):
        for lo,hi,rate in self.costs.pieces(layer,a):
            if a.forward:lo=max(lo,start)
            else:hi=min(hi,start)
            if hi<lo or not isfinite(rate):continue
            origin=lo if a.forward else hi
            cost=t+self.costs.partial(layer,a,start,origin)
            if not isfinite(cost):continue
            x=origin if canonical else 1-origin
            slope=rate if a.forward==canonical else -rate
            # Explicit allowed stopping intervals are part of the continuous
            # domain. Filtering only AFTER finding envelope crossings could
            # miss an optimum at an interior eligibility boundary.
            ranges=self.costs.stop_ranges if layer==Layer.DRIVE else None
            for left,right in (((0.,1.),) if ranges is None else ranges.get(a.edge,())):
                l,r=max(lo,left),min(hi,right)
                if l>r:continue
                l,r=(l,r) if canonical else (1-r,1-l)
                lines.append((cost-slope*x,slope,l,r,state,root,layer,a,start,canonical))


def solve_local(profiles, sources, *, target_point=None, target_attachments=None,
                overlay=None, allowed_arcs=None, stop_ranges=None, open_nodes=(),
                continuous_alight=False, geometric=False, reverse_potential=True, early_interior=True, cancel=None):
    """Synchronized label-setting search on explicit transfer layers.

    Moving: exact continuous minimax on shared terminal segments in the
    finite node-transfer model. Fixed: exact shortest path to any explicit
    target attachment per source. Optional metric A*; no walking limit.
    All source and target attachments must have been validated by the caller.
    A result is local only, NOT a global map or TomTom certificate.
    """
    check_cancelled(cancel)
    sources=tuple(sources)
    fixed=target_attachments is not None
    if not 1<=len(sources)<=4 or (not fixed and len(sources)<2):
        raise ValueError('Invalid source count')
    if fixed and (target_point is None or len(target_attachments)!=len(sources)):
        raise ValueError('Invalid fixed target')
    if overlay is not None and (not isinstance(overlay,CostOverlay) or overlay.profile is not profiles.get('car')):
        raise ValueError('Cost overlay belongs to a different profile')
    allowed_arcs=None if allowed_arcs is None else frozenset(allowed_arcs)
    if stop_ranges is not None:
        stop_ranges={j:tuple(tuple(v) for v in rows) for j,rows in stop_ranges.items()}
        for j,rows in stop_ranges.items():
            if type(j) is not int or not 0<=j<len(profiles['car'].graph.edges) or any(
                    len(v)!=2 or not 0<=v[0]<=v[1]<=1 for v in rows):
                raise ValueError('Invalid stopping intervals')
    open_nodes=tuple((n,tuple(p)) for n,p in open_nodes)
    searches=[_Search(profiles,s,overlay,allowed_arcs,stop_ranges,target_attachments[i] if fixed else None,continuous_alight)
              for i,s in enumerate(sources)]
    # Synthetic callers may supply arbitrary edge lengths. Only callers
    # with physical OSM distances and admissible connector costs opt in.
    caps=tuple(max(s.walking_mps,CAR_CAP_KMH/3.6) if s.mode!='walking' else s.walking_mps for s in sources)
    balls=[]
    if geometric and not fixed:
        for s in searches:
            initial=tuple((s.start_profile,a) for a in s.starts)+tuple((profiles['car'],a) for a in s.car_starts)
            coords=[interpolate(p.graph.nodes[p.graph.edges[a.edge].u],p.graph.nodes[p.graph.edges[a.edge].v],a.fraction)
                    for p,a in initial]
            if not coords:balls.append(None);continue
            center=coords[0]
            balls.append((center,max(distance(center,p) for p in coords),min(a.seconds for _,a in initial)))
    from functools import lru_cache
    @lru_cache(maxsize=65536)
    def remaining(p):
        if fixed:return distance(p,target_point)*(1.-1e-9)
        return tuple(max(0.,distance(p,b[0])-b[1])*(1.-1e-9) if b is not None else 0. for b in balls)
    potentials=[None]*len(sources)
    if fixed and geometric and reverse_potential:
        from .multimodal_potential import fixed_potential,monotone_overlay
        for i,source in enumerate(sources):
            if sum(len(p.graph.edges) for p in profiles.values())>=1000 and monotone_overlay(overlay if source.traffic else None):
                potentials[i]=fixed_potential(profiles,source,target_attachments[i],cancel=cancel)
    def f(i,layer,node,p,t):
        if not geometric:return t
        v=caps[i]
        if fixed:
            speed=sources[i].walking_mps if layer==Layer.WALK_EGRESS or sources[i].mode=='walking' else v
            h=remaining(p)/speed
            if potentials[i] is not None:h=max(h,potentials[i](node,p))
            return t+h
        ds=remaining(p)
        return max(t,*( (v*t+caps[j]*ball[2]+ds[j])/(v+caps[j])
                         for j,ball in enumerate(balls) if j!=i and ball is not None),0.)
    def prefix_floor(i,node,p,priority):
        # A* cutoff is a priority, not an arrival label. Invert the
        # weakest possible priority constraint over all source layers.
        if not geometric or not isfinite(priority):return priority
        v=caps[i]
        if fixed:
            speed=min(v,sources[i].walking_mps) if sources[i].mode=='taxi' else v
            h=remaining(p)/speed
            if potentials[i] is not None:h=max(h,potentials[i](node,p))
            return max(0.,priority-h)
        ds=remaining(p)
        return max(0.,min(priority,*( ((v+caps[j])*priority-caps[j]*ball[2]-ds[j])/v
                        for j,ball in enumerate(balls) if j!=i and ball is not None),priority))
    if geometric:
        for i,s in enumerate(searches):
            s.priority=lambda state,t,i=i,s=s:f(i,state[0],state[1],s.costs.profile(state[0]).graph.nodes[state[1]],t)
    heap=[]
    for i,s in enumerate(searches):
        s.seed(heap,i,cancel)
        if fixed:
            by_edge=defaultdict(list)
            for target in s.targets+s.car_targets:
                layer=Layer.DRIVE if target.layer==Layer.DRIVE or s.initial==Layer.DRIVE else Layer.WALK_ACCESS
                by_edge[layer,target.edge].append(target)
            for n,start in enumerate(s.starts+s.car_starts):
                if n&255==0:check_cancelled(cancel)
                layer=Layer.DRIVE if start.layer==Layer.DRIVE else s.initial
                for target in by_edge[layer,start.edge]:s.consider_target(target,start=start)
    best=inf
    score=None
    chosen=None
    point=None
    counts=defaultdict(int)
    cutoff=[inf]*len(sources)
    def consider_segment(key):
        nonlocal best,score,point,chosen
        geometries=set.intersection(*(s.meeting_geometry(key) for s in searches))
        for geometry in sorted(geometries):
            groups=[s.lines(key,best,geometry) for s in searches]
            if not all(groups):continue
            for iteration,x in enumerate(sorted(minimax_fractions(groups))):
                if iteration&255==0:check_cancelled(cancel)
                if not 0.<x<1.:continue
                arrivals=[]
                for s,lines in zip(searches,groups):
                    options=[]
                    for k,l in enumerate(lines):
                        b,m,lo,hi,st,root,layer,a,start,canonical=l
                        f=x if canonical else 1.-x
                        if lo<=x<=hi and (layer!=Layer.DRIVE or s.costs.stop(a.edge,f)):
                            tail=_segment(a,layer,start,f)
                            if layer==Layer.DRIVE and s.costs.source.mode=='taxi':
                                tail=(tail,Transfer(Layer.DRIVE,Layer.WALK_EGRESS,None,a.edge,f,0.))
                            options.append((max(0.,b+m*x),k,st,tail,root))
                    if not options:break
                    t,_,st,tail,root=min(options,key=lambda o:o[:2])
                    arrivals.append((st,tail,root,t,None))
                if len(arrivals)!=len(sources):continue
                times=[a[3] for a in arrivals]
                pos=interpolate(*geometry,x)
                candidate=(max(times),sum(times),pos)
                if score is None or candidate<score:
                    score=candidate;best=candidate[0];point=pos;chosen=tuple(arrivals)
    # Find a feasible interior incumbent before the first common vertex.
    # Bounded optional work only: the final exhaustive envelope pass still
    # considers every relevant segment, including keys not tracked here.
    early_seen=[set() for _ in sources]
    early_counts=defaultdict(int)
    early_probes=0
    early_enabled=early_interior and not fixed
    def early_key(i,key):
        nonlocal early_probes,early_enabled
        if not early_enabled or best<inf:return
        if key not in early_seen[i]:
            early_seen[i].add(key);early_counts[key]+=1
            if len(early_counts)>4096:
                early_enabled=False;early_counts.clear()
                for seen in early_seen:seen.clear()
                return
        if early_counts[key]==len(sources):
            early_probes+=1
            consider_segment(key)
            if early_probes>=64:early_enabled=False
    if early_enabled:
        for i,s in enumerate(searches):
            for key in s.reached_segments(cancel):early_key(i,key)
    pops=0
    while heap:
        pops+=1
        if pops&255==0:check_cancelled(cancel)
        priority,t,i,state=heappop(heap)
        s=searches[i]
        if state in s.settled or t!=s.pending.get(state):continue
        if not fixed and priority>best:
            cutoff=[best]*len(sources)
            break
        if fixed and s.final is not None and priority>s.final[0]:
            cutoff[i]=min(cutoff[i],s.final[0])
            continue
        layer,node,*_=state
        if layer==Layer.WALK_EGRESS and t>=s.access_times.get(node,inf):continue
        s.settled[state]=t
        if layer==Layer.WALK_ACCESS:s.access_times[node]=t
        p=s.costs.profile(layer)
        if layer==Layer.DRIVE and s.drive_at_node is not None:s.drive_at_node[node].append(state)
        if layer in s.terminal:
            s.at_node[node].append(state)
        if fixed and (layer in s.terminal or (layer==Layer.DRIVE and s.car_targets)):
            for target in s.target_nodes.get((Layer.DRIVE if layer==Layer.DRIVE else Layer.WALK_ACCESS,node),()):
                s.consider_target(target,state=state)
        if not fixed and s.terminal_node(state):
            pos=p.graph.nodes[node];meeting=(node,pos)
            if meeting not in s.arrivals:
                s.arrivals[meeting]=state
                counts[meeting]+=1
                if counts[meeting]==len(sources):
                    states=tuple(q.arrivals[meeting] for q in searches)
                    times=tuple(q.settled[st] for q,st in zip(searches,states))
                    candidate=(max(times),sum(times),pos)
                    if score is None or candidate<score:
                        score=candidate;best=candidate[0];point=pos
                        chosen=tuple((st,None,None,v,None) for st,v in zip(states,times))
        if early_enabled and best==inf and (layer in s.terminal or (layer==Layer.DRIVE and s.drive_at_node is not None)):
            for arc in p.adjacency.get(node,()):
                key=tuple(sorted((arc.u,arc.v)))
                if key in p.meeting_segments:early_key(i,key)
        for transition,next_state in s.costs.transfers(layer,node,state):
            next_label=(transition.after,*next_state);nt=t+transition.seconds
            horizon=s.final[0] if fixed and s.final is not None else best
            if s.priority(next_label,nt)<=horizon:
                s.offer(heap,i,next_label,nt,state,transition,s.roots[state])
        horizon=s.final[0] if fixed and s.final is not None else best
        for a in p.adjacency.get(node,()):
            if not p.allowed(state[1:],a):continue
            nd=t+s.costs.weight(layer,a)
            if nd<=horizon:
                end=1. if a.forward else 0.
                label=(layer,*s.arrive_state(p,a))
                if s.priority(label,nd)<=horizon:
                    s.offer(heap,i,label,nd,state,_segment(a,layer,1.-end,end),s.roots[state])
    check_cancelled(cancel)
    # Even when the heap drains naturally, horizon pruning may have omitted
    # states. Never report infinity as a certified unvisited-state cutoff
    # when a finite horizon was used. Keep the pre-interior vertex horizon.
    cutoff=tuple(min(cutoff[i],s.final[0] if fixed and s.final is not None else best)
                 for i,s in enumerate(searches))
    if fixed:
        if all(s.final is not None for s in searches):
            point=tuple(target_point)
            chosen=tuple((st,tail,root,t,target) for s in searches for t,st,tail,root,target in (s.final,))
    else:
        # A feasible interior meeting has a reached tail or a direct seed
        # on that segment for every source. Start with the smallest domain.
        seed=min(searches,key=lambda s:len(s.at_node)+len(s.direct)+len(s.drive_at_node or ()))
        for n,key in enumerate(sorted(seed.reached_segments(cancel))):
            if n&127==0:check_cancelled(cancel)
            consider_segment(key)
    check_cancelled(cancel)
    routes=() if chosen is None else tuple(s.route(st,tail,root,t,target,cancel=cancel) for s,(st,tail,root,t,target) in zip(searches,chosen))
    # Prefix labels use ALL layers, not only legal meeting layers. A driver
    # may first reach an open boundary in DRIVE and only later alight.
    labels=[{} for _ in searches]
    if open_nodes:
        requested=set(open_nodes)
        for i,s in enumerate(searches):
            for n,(state,t) in enumerate(s.settled.items()):
                if n&255==0:check_cancelled(cancel)
                layer,node,*_=state
                key=(node,s.costs.profile(layer).graph.nodes[node])
                if key in requested:labels[i][key]=min(t,labels[i].get(key,inf))
    boundary=tuple((node,p,tuple(min(labels[i].get((node,p),inf),prefix_floor(i,node,p,cutoff[i]))
                                 for i in range(len(sources)))) for node,p in open_nodes)
    return LocalResult(point,routes,sum(len(s.settled) for s in searches),cutoff,boundary)
