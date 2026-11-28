"""Local recovery from a disconnected nearest snap, not general multi-snapping.

A bbox query returns every highway way incident to a node strictly inside
that bbox, together with its complete node list. A weak component whose
vertices are all strictly inside downloaded cells therefore cannot acquire a
new connection merely by loading another cell in the same OSM snapshot.
The coordinator only uses this test on a merge without known conflicts or
missing references. Old OSM data can of course change on refresh.
"""
from dataclasses import dataclass
from math import fsum

from .routing import nearest, radius_snaps, snap
from .search import SAFETY_M, strictly_covered


@dataclass(frozen=True)
class Recovery:
    isolated: tuple = ()  # effective source indices (zero based)
    choices: tuple | None = None
    original: tuple = ()
    exhausted: bool = False
    stable: bool = False  # choices invariant under consistent append-only coverage


class Components:
    """Label only components encountered by snaps; use undirected incidence.

    Weak connectivity is a conservative prerequisite, not a directional
    reachability test. Keeping it separate avoids declaring one-way paths
    locally isolated simply because a forward search did not find a route.
    """
    def __init__(self, graph, coverage):
        self.graph = graph
        self.coverage = coverage
        self.labels = {}
        self.closed = {}
        self.bidirectional = {}
        self.boxes = {}

    def inside(self, p):
        return strictly_covered(p,self.coverage.keys,self.boxes)

    def label(self, choice):
        graph = self.graph
        root = graph.edges[choice[0]].u
        if root in self.labels:
            return self.labels[root]
        label = root
        self.labels[root] = label
        closed = True
        bidirectional = True
        pending = [root]
        while pending:
            u = pending.pop()
            if closed and not self.inside(graph.nodes[u]):
                closed = False
            for j in graph.incidence.get(u, ()):
                e = graph.edges[j]
                bidirectional = bidirectional and e.forward and e.backward
                v = e.v if e.u == u else e.u
                if v not in self.labels:
                    self.labels[v] = label
                    pending.append(v)
        self.closed[label] = closed
        self.bidirectional[label] = bidirectional
        return label


def reachability_labels(view, options):
    """Best-ranked snap able to reach each vertex, in directed graph order.

    Visit each vertex/arc at most once per source: an already reached node's
    entire outgoing closure was visited by an earlier, preferable snap.
    This avoids the Cartesian product of candidate edges.
    """
    labels = {}
    adj = view.adjacency
    for rank, start in enumerate(options):
        if start in labels:
            continue
        labels[start] = rank
        pending = [start]
        while pending:
            u = pending.pop()
            for v,_ in adj.get(u, ()):
                if v not in labels:
                    labels[v] = rank
                    pending.append(v)
    return labels


def choice_score(graph, points, choices, original, isolated):
    offsets = [c[2] for c in choices]
    # Stable geographic signature, independent of configuration order.
    signature = tuple(sorted((tuple(p), graph.arc(c[0])[4], c[1])
                             for p,c in zip(points,choices)))
    return (sum(c != o for i,(c,o) in enumerate(zip(choices,original)) if i not in isolated),
            sum(c != o for c,o in zip(choices,original)),
             fsum(offsets), max(offsets), signature)


def choose_reachable(graph, points, speeds, options, original, max_snap, isolated):
    """Prefer retaining nearest snaps, then minimize connector distances.

    Select one snap per source, never allow a connector to become a graph
    shortcut. Directed reachability is checked on a shared split overlay.
    Only the selected starts are subsequently passed to the minimax solver.
    """
    flattened = [(p, choice) for p, choices in zip(points, options) for choice in choices]
    view, starts, _ = snap(graph, [p for p,_ in flattened], max_snap, False,
                           choices=[choice for _,choice in flattened])
    per_source = []
    offset = 0
    for choices in options:
        per_source.append(starts[offset:offset+len(choices)])
        offset += len(choices)
    anchor = speeds.index(0) if 0 in speeds else None
    active = [i for i in range(len(points)) if anchor is None or
              (i != anchor and tuple(points[i]) != tuple(points[anchor]))]
    labels = {i: reachability_labels(view, per_source[i]) for i in active}
    best = None
    selected = None
    seen = set()

    def consider(ranks):
        nonlocal best, selected
        ranks = tuple(ranks)
        if ranks in seen:
            return
        seen.add(ranks)
        choices = tuple(options[i][r] for i,r in enumerate(ranks))
        score = choice_score(graph, points, choices, original, isolated)
        if best is None or score < best:
            best, selected = score, choices

    if anchor is None:
        # A feasible common interior implies a common reachable endpoint:
        # a one-way arc has one permitted entry, a two-way arc joins both.
        smallest = min(labels.values(), key=len)
        for node in smallest:
            if all(node in ls for ls in labels.values()):
                consider([labels[i][node] for i in range(len(points))])
    else:
        for rank,node in enumerate(per_source[anchor]):
            if all(node in ls for ls in labels.values()):
                ranks = [labels[i][node] if i in labels else 0 for i in range(len(points))]
                ranks[anchor] = rank
                consider(ranks)
    return selected


def recover_local_snap(graph, coverage, points, speeds, max_snap, *, prove_stable=False):
    """Try alternative local snaps only after the ordinary solver failed.

    Once a closed, disconnected component is detected, use the configured
    radius for every source, preferring unchanged snaps of non-isolated sources.
    A candidate never crosses graph barriers as an arc: its connector is
    the existing air-line model, so physical connector walkability is not
    asserted. Candidates are per-edge projections and in-radius one-way
    endpoints, not a continuous optimization of the off-network connector.
    If the entire candidate domain of a necessary source is closed and no combination is reachable,
    further tiles cannot fix that failure in the current snapshot.
    """
    try:
        original = tuple(nearest(graph,p,max_distance=max_snap) for p in points)
    except ValueError:
        return Recovery()
    components = Components(graph,coverage)
    labels = tuple(components.label(c) for c in original)
    if len(set(labels)) < 2:
        return Recovery()
    isolated = tuple(i for i,label in enumerate(labels) if components.closed[label])
    if not isolated:
        return Recovery()
    options = []
    for i,p in enumerate(points):
        o = original[i]
        # Preserve nearest as first even in floating-point ties.
        candidates = radius_snaps(graph,p,max_snap,directed_endpoints=True)
        options.append((o, *(c for c in candidates if c != o)))
    choice_labels = [set(components.label(c) for c in choices) for choices in options]
    common = set.intersection(*choice_labels)
    # Filter only impossible weak components for the loaded-graph feasibility
    # check. Do not discard them from the no-expansion proof below.
    choices = None
    if common and all(components.bidirectional[label] for label in common):
        # In a bidirectional component every snap reaches every vertex.
        # Nearest per component is exact for this connector-selection objective,
        # not for an unrestricted route-cost multi-snap objective.
        choices = min((tuple(next(c for c in opts if components.label(c) == label)
                             for opts in options) for label in common),
                      key=lambda cs: choice_score(graph,points,cs,original,isolated))
    elif common:
        feasible = [tuple(c for c in opts if components.label(c) in common) for opts in options]
        choices = choose_reachable(graph,points,speeds,feasible,original,max_snap,isolated)
    if choices is not None:
        stable=False
        if (prove_stable and 0 not in speeds and
                all(coverage.clearance(p)>max_snap+SAFETY_M for p in points)):
            # All radius candidates are present. Closed components cannot
            # connect to newly loaded ways. Relax every open component into
            # a single bidirectional component, and drop the first score
            # term (future expansions may close more original components).
            # If the feasible choice already attains this optimistic score
            # and changes no non-isolated original, no future attachment
            # can select a better alternative in the same snapshot.
            open_label=object()
            def relaxed(c):
                label=components.label(c)
                return label if components.closed[label] else open_label
            labels=[{relaxed(c) for c in opts} for opts in options]
            relaxed_common=set.intersection(*labels)
            def rank(i,c):
                return (c!=original[i],c[2],graph.arc(c[0])[4],c[1])
            optimistic=[]
            for label in relaxed_common:
                combo=tuple(min((c for c in opts if relaxed(c)==label),key=lambda c:rank(i,c))
                            for i,opts in enumerate(options))
                optimistic.append(choice_score(graph,points,combo,original,isolated)[1:])
            score=choice_score(graph,points,choices,original,isolated)
            stable=bool(optimistic and score[0]==0 and score[1:]==min(optimistic))
        return Recovery(isolated, choices, original, stable=stable)
    # At least one necessary source is restricted to closed components and
    # its entire radius is covered. New snaps of OTHER sources cannot help:
    # all edges in those closed components are already enumerated, even if
    # another source's radius extends beyond the downloaded area.
    # For fixed targets, a colocated mobile can bypass its graph connector,
    # but the stationary source itself still constrains the target component.
    anchor = speeds.index(0) if 0 in speeds else None
    necessary = [i for i in range(len(points)) if anchor is None or i == anchor
                 or tuple(points[i]) != tuple(points[anchor])]
    sealed = any(all(components.closed[label] for label in choice_labels[i])
                 and coverage.clearance(points[i]) > max_snap + SAFETY_M
                 for i in necessary)
    return Recovery(isolated, None, original, sealed)
