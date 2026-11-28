"""Global lower bounds for additions to a downloaded OSM graph.

In a consistent snapshot every highway way incident to a node strictly
inside a downloaded query box is already known (full way + all nodes).
New edges can therefore attach to the old graph only at open base nodes.
This is an attachment bound, NOT a geographical crossing or per-tile bound.
GPS connectors and the choice of snap must independently be certified.
"""
from dataclasses import dataclass
from math import inf, isfinite, floor, sqrt

from .routing import distance, R, unit_vector, interpolate
from .search import SAFETY_M, strictly_covered, INTERIOR_MARGIN_DEG, point_tile
from .tile_grid import tile_bbox


@dataclass(frozen=True)
class OpenNodeIndex:
    nodes: tuple

    @classmethod
    def build(cls, graph, coverage):
        boxes = {}
        open_nodes = []
        for node, p in graph.nodes.items():
            if not strictly_covered(p,coverage.keys,boxes):
                open_nodes.append((node,p))
        # Include barrier-terminal copies too. They cannot create a false
        # exclusion; considering extra nodes only weakens a lower bound.
        return cls(tuple(open_nodes))

    @classmethod
    def extend(cls,graph,coverage,previous,old_graphs):
        """Previously strictly-covered coordinates stay covered on union growth."""
        old_maps=[g.nodes for g in old_graphs]
        boxes={}
        result=[(node,p) for node,p in previous.nodes
                if graph.nodes.get(node)==p and not strictly_covered(p,coverage.keys,boxes)]
        for node,p in graph.nodes.items():
            if any(nodes.get(node)==p for nodes in old_maps): continue
            if not strictly_covered(p,coverage.keys,boxes): result.append((node,p))
        return cls(tuple(result))

    @staticmethod
    def rank_targets(p, scores):
        """Only rank actual neighboring cells containing an open node.

        This is not a per-cell lower bound: a new full way may extend beyond
        its query box. Missing scores never imply a closed frontier.
        """
        if scores is None: return ()
        m=INTERIOR_MARGIN_DEG
        try:
            key=point_tile(p)
            s,w,n,e=tile_bbox(key)
            if s+m<p[0]<n-m and w+m<p[1]<e-m:
                return (scores[key],) if key in scores else ()
            keys={key,*(point_tile((p[0]+dy,p[1]+dx)) for dy in (-m,m) for dx in (-m,m))}
        except ValueError: return ()
        return tuple(scores[k] for k in keys if k in scores)

    def mobile(self, points, speeds, settled, cutoff, *, scores=None):
        """Min over sources and possible FIRST attachments to new edges.

        The prefix uses only known arcs, even if it leaves/reenters coverage.
        Unsettled distances use a proven search cutoff, never tentative labels.
        A path entirely on known edges is handled by the loaded solver.
        """
        minima = [inf] * len(points)
        for node, p in self.nodes:
            times = [d.get(node, cutoff) for d in settled]
            local=self.rank_targets(p,scores)
            useful = [i for i, t in enumerate(times) if isfinite(t) and (t < minima[i] or any(t < v[i] for v in local))]
            if not useful:
                continue
            air = [distance(p, q) for q in points]
            for i in useful:
                vi, t = speeds[i], times[i]
                bound = max(t, *((vi*t + air[j])/(vi+vj)
                                 for j, vj in enumerate(speeds) if j != i))
                minima[i] = min(minima[i], bound)
                for v in local: v[i]=min(v[i],bound)
        return tuple(minima)

    def fixed(self, points, speeds, offsets, settled, cutoff, *, scores=None):
        """Per-source bounds using the LAST attachment before the anchor.

        Reverse distances are metres. The source prefix (including its
        connector) is lower-bounded by air distance to the attachment.
        The target connector is included exactly once.
        """
        anchor = speeds.index(0)
        minima = [inf] * len(points)
        for node, p in self.nodes:
            rest = settled.get(node, cutoff) + offsets[anchor]
            if not isfinite(rest):
                continue
            local=self.rank_targets(p,scores)
            for i, v in enumerate(speeds):
                if v and (rest/v < minima[i] or any(rest/v < vals[i] for vals in local)):
                    bound=(distance(points[i],p)+rest)/v
                    minima[i]=min(minima[i],bound)
                    for vals in local: vals[i]=min(vals[i],bound)
        return tuple(minima)


def evaluate(index, coverage, candidates, points, speeds, offsets, settled, cutoff):
    """Small result only; the large Dijkstra maps stay inside the solver."""
    if (len(offsets) != len(points) or len(speeds) != len(points)
            or (0 not in speeds and len(settled) != len(points))
            or any(len(c.clearance_m) != len(points) for c in candidates)):
        return {'skip_reason': 'invalid_solver_metadata', 'nodes': len(index.nodes)}
    clearance = tuple(min((c.clearance_m[i] for c in candidates), default=inf)
                      if coverage.contains(p) else 0. for i, p in enumerate(points))
    if not all(d > o + SAFETY_M for d, o in zip(clearance, offsets)):
        return {'skip_reason': 'snap_not_covered', 'nodes': len(index.nodes)}
    scores={c.key:[inf]*len(points) for c in candidates if c.key is not None}
    bounds = (index.fixed(points, speeds, offsets, settled, cutoff,scores=scores) if 0 in speeds
              else index.mobile(points, speeds, settled, cutoff,scores=scores))
    return {'nodes': len(index.nodes), 'source_bounds': bounds,
            'lower_seconds': min(bounds), 'snap_clearance_m': clearance, 'frontier_scores':scores}


def _union_box(a,b):
    if a is None: return b
    return (tuple(map(min,zip(a[0],b[0]))),tuple(map(max,zip(a[1],b[1]))))


def _arc_box(a,b):
    """Conservative 3-D unit-sphere box for the entire minor great-circle arc."""
    chord2=sum((x-y)**2 for x,y in zip(a,b))
    sag=chord2/(4*(1+sqrt(max(0.,1-chord2/4))))+1e-12
    return (tuple(min(x,y)-sag for x,y in zip(a,b)),
            tuple(max(x,y)+sag for x,y in zip(a,b)))


def _box_distance(vector,box):
    """Chord distance underestimates spherical surface distance."""
    lo,hi=box
    return max(0.,R*(sqrt(sum(max(a-v,v-b,0.)**2 for v,a,b in zip(vector,lo,hi)))-1e-12))


def walking_domain(profile, arrivals, starts, speed, horizon, connector_speed):
    """Cover EVERY known pedestrian point reachable before horizon.

    Include complete/partial directed arcs and interior start snaps. This
    is an over-approximation, not a set of allowed stopping candidates.
    Spherical boxes enclose arcs (not just their end coordinates). Group
    neighboring pieces to bound proof cost, never to exclude locations.
    """
    graph=profile.graph
    cells={}
    def add(a,b):
        box=_arc_box(a,b)
        key=tuple(floor(v*R/500.) for v in a)
        cells[key]=_union_box(cells.get(key),box)
    def at(edge,f):
        if f<=0.: return graph.vectors[edge.u]
        if f>=1.: return graph.vectors[edge.v]
        return unit_vector(interpolate(graph.nodes[edge.u],graph.nodes[edge.v],f))
    for node,(time,_) in arrivals.items():
        if time>horizon: continue
        a=graph.vectors[node]
        add(a,a)
        budget=max(0.,(horizon-time)*speed)
        for arc in profile.adjacency.get(node,()):
            edge=graph.edges[arc.edge]
            f=min(1.,budget/arc.length)
            add(a,at(edge,f if arc.forward else 1-f))
    for j,f,offset in starts:
        budget=(horizon-offset/connector_speed)*speed
        if budget<0.: continue
        edge=graph.edges[j];a=at(edge,f)
        add(a,a)
        for arc in profile.by_edge[j]:
            delta=budget/arc.length
            add(a,at(edge,min(1.,f+delta) if arc.forward else max(0.,f-delta)))
    outer=None
    for box in cells.values(): outer=_union_box(outer,box)
    # A large domain remains safe using its enclosing box. The fine boxes
    # are deliberately optional; the number of pair comparisons is capped.
    return outer,tuple(cells.values()) if len(cells)<=64 else ()


def strengthen_mixed_mobile(index,profiles,modes,speeds,arrivals,starts,cutoff,source_bounds,horizon):
    """Improve first-unknown-attachment bounds using sealed WALK domains.

    If source j's existing *minimax* first-attachment bound is >= H,
    any joint solution of cost < H must use known roads for j. Its meeting
    position lies in the over-approximated reachable walking domain. For an
    unknown-using source i, every such solution therefore costs at least
    t_i(a) + chord_distance(a, domain_j)/v_i, at its first open node a.
    Minimize over all open nodes and maximize over the sealed walkers.
    Cap the new bound at H: the domain argument assumes cost < H.
    """
    if not isfinite(horizon) or horizon<=0. or horizon>cutoff:
        return tuple(source_bounds),0
    sealed=[j for j,m in enumerate(modes) if m=='walking' and source_bounds[j]>=horizon]
    if not sealed or not any(m=='car' and source_bounds[i]<horizon for i,m in enumerate(modes)):
        return tuple(source_bounds),0
    domains=[walking_domain(profiles['walking'],arrivals[j],starts[j],speeds[j],horizon,speeds[j]) for j in sealed]
    if any(box is None for box,_ in domains):
        return tuple(source_bounds),0
    improved=list(source_bounds)
    for i,m in enumerate(modes):
        if m!='car' or improved[i]>=horizon: continue
        lower=horizon
        for node,p in index.nodes:
            time=arrivals[i].get(node,(cutoff,))[0]
            if time>=lower: continue
            v=unit_vector(p)
            estimate=time
            for outer,cells in domains:
                dist=_box_distance(v,outer)
                if cells and time+dist/speeds[i]<lower:
                    dist=min(_box_distance(v,b) for b in cells)
                estimate=max(estimate,time+dist/speeds[i])
                if estimate>=lower: break
            lower=min(lower,estimate)
            if lower<=improved[i]: break
        improved[i]=max(improved[i],lower)
    return tuple(improved),len(sealed)


def fixed_attachment_pair_bound(first,last,speed,horizon,cell_m=500.):
    """Bound every excursion between first and last open base nodes.

    Entries are (position, known prefix/suffix seconds). Every real path
    pays both labels plus at least the chord distance between the points
    divided by the global speed cap. Grouping by a conservative box and
    minimum cost only relaxes the bound, including multiple excursions.
    Both sets must contain all attachments capable of a route below H.
    """
    def group(entries):
        cells={}
        for p,t in entries:
            if t>=horizon: continue
            v=unit_vector(p)
            key=tuple(floor(a*R/cell_m) for a in v)
            old=cells.get(key)
            box=(v,v)
            cells[key]=(t,box) if old is None else (min(t,old[0]),_union_box(old[1],box))
        return sorted(cells.values(),key=lambda x:x[0])
    left,right=group(first),group(last)
    best=horizon
    for t,(lo,hi) in left:
        if not right or t+right[0][0]>=best: break
        for s,(other_lo,other_hi) in right:
            base=t+s
            if base>=best: break
            chord=sqrt(sum(max(a-d,c-b,0.)**2 for a,b,c,d in zip(lo,hi,other_lo,other_hi)))
            estimate=base+max(0.,R*(chord-1e-12))/speed
            best=min(best,estimate)
    return best
