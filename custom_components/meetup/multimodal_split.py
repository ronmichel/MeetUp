"""Finite legal interior transfers on unchanged profile graphs.

A split view is a disposable solver input, never a prepared disk graph.
Unchanged Edge/Arc objects retain identity; only affected edge rows are
replaced and new rows appended. All output edge references are translated
back to their original profile before leaving this module.
"""
from bisect import bisect_right
from collections import defaultdict
from dataclasses import replace
from math import inf,isfinite

from .cancellation import check_cancelled
from .driving import Arc,Profile,CostOverlay
from .routing import Edge,Graph,interpolate
from .multimodal import Layer,Segment,Transfer,solve_local


def canonical_key(edge):
    return tuple(sorted((edge.u,edge.v)))


def canonical_fraction(edge,fraction):
    return fraction if edge.u<edge.v else 1.-fraction


def candidate_transfers(profiles,sources,*,target_attachments=None,overlays=(),stop_ranges=(),cancel=None):
    """Finite candidates at shared GPS projections and traffic/stop cuts.

    No projection between distinct nearby ways is invented. Candidate sets
    from all compared models must be united before constructing the view.
    This does NOT establish optimality over arbitrary continuous transfers.
    """
    if not any(s.mode=='taxi' for s in sources):return {}
    w,c=profiles['walking'],profiles['car']
    result=defaultdict(set)
    # Lookup only candidate edges; do not materialize a full shared domain.
    def add(profile,j,f):
        if not 0.<f<1.:return
        e=profile.graph.edges[j];key=canonical_key(e);u,v=key
        if u<0 or v<0 or key not in w.meeting_segments or key not in c.meeting_segments:return
        if w.graph.nodes[u]!=c.graph.nodes[u] or w.graph.nodes[v]!=c.graph.nodes[v]:return
        result[key].add(canonical_fraction(e,f))
    for i,source in enumerate(sources):
        p=c if source.mode=='car' else w
        for start in source.starts:add(p,start.edge,start.fraction)
        if target_attachments is not None:
            for target in target_attachments[i]:add(p,target.edge,target.fraction)
    for overlay in overlays:
        if overlay is None:continue
        if overlay.profile is not c:raise ValueError('Overlay profile mismatch')
        for n,((j,_),pieces) in enumerate(overlay.pieces.items()):
            if n&255==0:check_cancelled(cancel)
            for l,r,_ in pieces:add(c,j,l);add(c,j,r)
    for ranges in stop_ranges:
        if ranges is None:continue
        for n,(j,rows) in enumerate(ranges.items()):
            if n&255==0:check_cancelled(cancel)
            for l,r in rows:add(c,j,l);add(c,j,r)
    return {key:tuple(sorted(values)) for key,values in result.items()}


class SplitProfile(Profile):
    """Original turn rules at real nodes; no car arc changes mid-segment."""
    def __init__(self,original,graph,arcs,stops,targets,rows,virtual,car,children):
        super().__init__(graph,arcs,stops,original.rules,original.unsupported,
                         targets,original.gps_edges)
        self.original=original
        self.rows=rows
        self.virtual=virtual
        self.car=car
        self.neighbors={}
        for parts in children.values():
            for (a,_,_),(b,_,_) in zip(parts,parts[1:]):
                self.neighbors[a,1.]=(b,0.)
                self.neighbors[b,0.]=(a,1.)

    def position_edges(self,edge,fraction):
        other=self.neighbors.get((edge,fraction))
        return ((edge,fraction),) if other is None else ((edge,fraction),other)

    def state_edge_compatible(self,state,edge):
        node,token,_=state
        if not self.car or node not in self.virtual:return True
        old=self.rows.get(edge,(edge,0.,1.))[0]
        return token>0 and (token-1)//2==old

    def entry_states(self,edge,fraction):
        e=self.graph.edges[edge]
        node=e.u if fraction==0. else e.v
        if not self.car or node not in self.virtual:return (self.state(node),)
        old=self.rows[edge][0]
        return tuple((node,2*old+int(a.forward)+1,0) for a in self.original.by_edge[old])

    def original_arc(self,a):
        j,_,_=self.rows.get(a.edge,(a.edge,0.,1.))
        return self.original.arc_by_key[j,a.forward]

    def arrive_state(self,a):
        if not self.car or (a.v not in self.virtual and a.v not in self.rules):
            return (a.v,0,0)
        original=self.original_arc(a)
        if a.v in self.virtual:
            # Positive token encodes exactly one directed original arc.
            return (a.v,2*original.edge+int(original.forward)+1,0)
        return self.original.state(a.v,original.way,original.u)

    def allowed(self,state,a):
        if not self.car:return True
        node,token,_=state
        if node not in self.virtual and (not token or node not in self.rules):
            return True
        original=self.original_arc(a)
        if node in self.virtual:
            return token==0 or token==2*original.edge+int(original.forward)+1
        return self.original.allowed(state,original)


class SplitTopology:
    def __init__(self,profiles,candidates,*,cancel=None):
        self.original=profiles
        self.profiles=dict(profiles)
        self.children={'walking':{},'car':{}}
        self.rows={'walking':{},'car':{}}
        self.virtual={}
        if not candidates:return
        walk,car=profiles['walking'],profiles['car']
        # A local, positive synthetic ID keeps it eligible as a shared
        # meeting/transfer vertex. Never persist these as OSM IDs.
        next_id=max(0,max(walk.graph.nodes,default=0),max(car.graph.nodes,default=0))+1
        splits={'walking':{},'car':{}}
        # Only requested segments need inspecting.
        for n,(key,fractions) in enumerate(sorted(candidates.items())):
            if n&127==0:check_cancelled(cancel)
            if len(key)!=2:raise ValueError('Invalid transfer segment')
            u,v=key
            if (not 0<=u<v or key not in walk.meeting_segments or key not in car.meeting_segments
                    or walk.graph.nodes[u]!=car.graph.nodes[u] or walk.graph.nodes[v]!=car.graph.nodes[v]):
                raise ValueError('Transfer must be on the same eligible OSM segment')
            fs=sorted(set(fractions))
            if any(not isfinite(f) or not 0.<f<1. for f in fs):raise ValueError('Invalid transfer fraction')
            shared=[]
            for f in fs:
                p=interpolate(walk.graph.nodes[u],walk.graph.nodes[v],f)
                shared.append((f,next_id))
                self.virtual[next_id]=p
                next_id+=1
            if not shared:continue
            for name,p in (('walking',walk),('car',car)):
                for j in p.meeting_segments[key]:
                    e=p.graph.edges[j]
                    splits[name][j]=shared if e.u==u else sorted((1.-f,node) for f,node in shared)
        for name,rows in splits.items():
            if rows:self.profiles[name]=self._split(name,rows,cancel)

    def _split(self,name,splits,cancel):
        p=self.original[name]
        graph=p.graph
        edges=list(graph.edges)
        nodes={**graph.nodes,**self.virtual}
        changed={}
        children=self.children[name]
        rows=self.rows[name]
        virtual=frozenset(self.virtual)
        targets=None if p.target_edges is None else set(p.target_edges)
        stops=set(p.stops)|virtual
        # Keep original ID for first child; append only later children.
        for n,(j,parts) in enumerate(splits.items()):
            if n&127==0:check_cancelled(cancel)
            e=graph.edges[j]
            chain=[(0.,e.u),*parts,(1.,e.v)]
            child=[]
            for k,((lo,u),(hi,v)) in enumerate(zip(chain,chain[1:])):
                if hi<=lo:raise ValueError('Degenerate transfer split')
                new=j if k==0 else len(edges)
                edge=Edge(u,v,e.length*(hi-lo),e.forward,e.backward)
                if k==0:edges[new]=edge
                else:edges.append(edge)
                rows[new]=(j,lo,hi);child.append((new,lo,hi))
                if targets is not None and j in p.target_edges:targets.add(new)
            children[j]=tuple(child)
            changed[j]=tuple(child)
        arcs=[]
        for n,a in enumerate(p.arcs):
            if n&255==0:check_cancelled(cancel)
            parts=changed.get(a.edge)
            if parts is None:arcs.append(a);continue
            for j,lo,hi in parts:
                e=edges[j]
                u,v=(e.u,e.v) if a.forward else (e.v,e.u)
                arcs.append(Arc(j,a.forward,u,v,e.length,a.base_time_s*(hi-lo),a.way,a.road))
        return SplitProfile(p,Graph(nodes,edges),tuple(arcs),frozenset(stops),
                            None if targets is None else frozenset(targets),rows,virtual,name=='car',children)

    def attachment(self,name,a):
        parts=self.children[name].get(a.edge)
        if parts is None:return a
        starts=[lo for _,lo,_ in parts]
        j,lo,hi=parts[max(0,bisect_right(starts,a.fraction)-1)]
        return replace(a,edge=j,fraction=max(0.,min(1.,(a.fraction-lo)/(hi-lo))))

    def _original_fraction(self,name,j,f):
        old,lo,hi=self.rows[name].get(j,(j,0.,1.))
        return old,lo+(hi-lo)*f

    def original_attachment(self,name,a):
        j,f=self._original_fraction(name,a.edge,a.fraction)
        return replace(a,edge=j,fraction=f)

    def overlay(self,overlay):
        if overlay is None or self.profiles['car'] is self.original['car']:return overlay
        if overlay.profile is not self.original['car']:raise ValueError('Overlay profile mismatch')
        times={};pieces={}
        for (old,direction),cost in overlay.times.items():
            old_parts=overlay.pieces.get((old,direction),((0.,1.,cost),))
            for j,lo,hi in self.children['car'].get(old,((old,0.,1.),)):
                span=hi-lo
                sub=[]
                for l,r,rate in old_parts:
                    a,b=max(l,lo),min(r,hi)
                    if a<b:sub.append(((a-lo)/span,(b-lo)/span,rate*span))
                key=(j,direction)
                times[key]=sum((r-l)*rate for l,r,rate in sub)
                if (old,direction) in overlay.pieces:pieces[key]=tuple(sub)
        return CostOverlay(self.profiles['car'],times,pieces)

    def allowed(self,arcs):
        if arcs is None:return None
        return frozenset((j,direction) for old,direction in arcs
                         for j,_,_ in self.children['car'].get(old,((old,0.,1.),)))

    def stops(self,ranges):
        if ranges is None:return None
        result={}
        for old,rr in ranges.items():
            for j,lo,hi in self.children['car'].get(old,((old,0.,1.),)):
                result[j]=tuple(((max(l,lo)-lo)/(hi-lo),(min(r,hi)-lo)/(hi-lo))
                                for l,r in rr if max(l,lo)<=min(r,hi))
        return result

    def solve(self,sources,*,target_attachments=None,overlay=None,allowed_arcs=None,
              stop_ranges=None,cancel=None,**kwargs):
        sources=tuple(sources)
        if target_attachments is not None and len(target_attachments)!=len(sources):
            raise ValueError('Invalid target attachment dimension')
        names=tuple('car' if s.mode=='car' else 'walking' for s in sources)
        mapped=tuple(replace(s,starts=tuple(self.attachment(name,a) for a in s.starts))
                     for s,name in zip(sources,names))
        targets=None if target_attachments is None else tuple(
            tuple(self.attachment(name,a) for a in aa) for name,aa in zip(names,target_attachments))
        result=solve_local(self.profiles,mapped,target_attachments=targets,
                           overlay=self.overlay(overlay),allowed_arcs=self.allowed(allowed_arcs),
                           stop_ranges=self.stops(stop_ranges),continuous_alight=True,cancel=cancel,**kwargs)
        routes=[]
        for route,name in zip(result.routes,names):
            steps=[]
            for n,step in enumerate(route.steps):
                if n&255==0:check_cancelled(cancel)
                if isinstance(step,Transfer):
                    j,f=self._original_fraction('car',step.car_edge,step.fraction)
                    steps.append(replace(step,car_edge=j,fraction=f))
                else:
                    mode='car' if step.layer==Layer.DRIVE else 'walking'
                    j,lo=self._original_fraction(mode,step.edge,step.start)
                    _,hi=self._original_fraction(mode,step.edge,step.end)
                    steps.append(replace(step,edge=j,start=lo,end=hi))
            stop=None if route.car_stop is None else self._original_fraction('car',*route.car_stop)
            routes.append(replace(route,start=self.original_attachment(name,route.start),
                                  target=None if route.target is None else self.original_attachment(name,route.target),
                                  steps=tuple(steps),car_stop=stop))
        return replace(result,routes=tuple(routes))
