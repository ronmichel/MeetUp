"""Global lower bounds for additions to a downloaded OSM graph.

In a consistent snapshot every highway way incident to a node strictly
inside a downloaded query box is already known (full way + all nodes).
New edges can therefore attach to the old graph only at open base nodes.
This is an attachment bound, NOT a geographical crossing or per-tile bound.
GPS connectors and the choice of snap must independently be certified.
"""
from dataclasses import dataclass
from math import inf, isfinite

from .routing import distance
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
