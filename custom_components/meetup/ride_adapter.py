"""Ride cost adapter: a static road implementation and a timetable seam.

Times are seconds. A future timetable implementation must account for
waiting, transfer feasibility and actual boarding time. The existing
layered minimax search uses time-independent costs only; its piecewise
linear envelopes are not valid for a timetable without a new proof.
"""
from math import inf
from typing import Protocol,TypeVar
from .driving import open_at

Leg=TypeVar('Leg',contravariant=True)


class RideAdapter(Protocol[Leg]):
    """Cost contract for a ride leg, not a timetable routing engine."""
    time_independent: bool

    def lower_duration(self,leg: Leg) -> float:
        """Admissible lower bound over all departures; may ignore waiting."""
        ...

    def duration(self,leg: Leg,departure_seconds: float) -> float:
        """Feasible duration at the specified time, or infinity if infeasible."""
        ...


class RoadRideAdapter:
    """One frozen road profile and its verified or nominal overlay."""
    time_independent=True

    def __init__(self,profile,overlay=None,allowed_arcs=None,stop_ranges=None):
        self.profile=profile
        self.overlay=overlay
        self.allowed_arcs=allowed_arcs
        self.stop_ranges=stop_ranges
        self.support={}

    def duration(self,a,departure_seconds=0.):
        key=(a.edge,a.forward)
        if self.allowed_arcs is not None and key not in self.allowed_arcs:return inf
        return self.overlay.times.get(key,a.base_time_s) if self.overlay is not None else a.base_time_s

    def lower_duration(self,a):
        # Even a forbidden/closed arc may remain in an optimistic model.
        return min(a.base_time_s,self.duration(a))

    def pieces(self,a):
        key=(a.edge,a.forward)
        if self.overlay is not None and (self.allowed_arcs is None or key in self.allowed_arcs):
            rows=self.overlay.pieces.get(key)
            if rows is not None:return rows
        return ((0.,1.,self.duration(a)),)

    def partial(self,a,start,end):
        if start==end:return 0.
        if (end>start)!=a.forward:return inf
        lo,hi=sorted((start,end))
        if lo==0. and hi==1.:return self.duration(a)
        return sum((min(hi,r)-max(lo,l))*rate for l,r,rate in self.pieces(a)
                   if min(hi,r)>max(lo,l))

    def position_edges(self,edge,fraction):
        p=self.profile
        split=getattr(p,'position_edges',None)
        return ((edge,fraction),) if split is None else split(edge,fraction)

    def position_open(self, edge, fraction):
        p=self.profile
        return any(open_at(self.pieces(a),f)
                   for j,f in self.position_edges(edge,fraction) for a in p.by_edge[j])

    def stop(self, edge, fraction):
        p = self.profile
        for j,f in self.position_edges(edge,fraction):
            if p.target_edges is not None and j not in p.target_edges:continue
            if self.stop_ranges is not None and not any(l<=f<=r for l,r in self.stop_ranges.get(j,())):continue
            if any(open_at(self.pieces(a),f) for a in p.by_edge[j]):return True
        return False

    def stop_supports(self,node):
        if node not in self.support:
            p=self.profile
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
        p=self.profile
        compatible=getattr(p,'state_edge_compatible',None)
        return next((support for support in self.stop_supports(node)
                     if state is None or compatible is None or compatible(state,support[0])),None)

