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
from .graph_bounds import OpenNodeIndex
from .cancellation import check_cancelled
from .search import SAFETY_M, strictly_covered


@dataclass(frozen=True)
class Recovery:
    isolated: tuple = ()  # effective source indices (zero based)
    choices: tuple | None = None
    original: tuple = ()
    exhausted: bool = False
    stable: bool = False  # choices invariant under consistent append-only coverage
    frontier: tuple = ()
    pending: bool = False


class Components:
    """Label only components encountered by snaps; use undirected incidence.

    Weak connectivity is a conservative prerequisite, not a directional
    reachability test. Keeping it separate avoids declaring one-way paths
    locally isolated simply because a forward search did not find a route.
    """
    def __init__(self, graph, coverage, cancel=None, *, markers=()):
        self.graph = graph
        self.coverage = coverage
        self.labels = {}
        self.closed = {}
        self.bidirectional = {}
        self.boxes = {}
        self.cancel=cancel
        self.open_nodes={}
        self.markers=markers
        self.marker_hits={}

    def inside(self, p):
        return strictly_covered(p,self.coverage.keys,self.boxes)

    def label(self, choice):
        return self.label_node(self.graph.edges[choice[0]].u)

    def label_node(self,root):
        graph = self.graph
        if root in self.labels:
            return self.labels[root]
        label = root
        self.labels[root] = label
        closed = True
        bidirectional = True
        pending = [root]
        outside=[]
        hits=[False]*len(self.markers)
        iterations=0
        while pending:
            iterations+=1
            if iterations&255==0: check_cancelled(self.cancel)
            u = pending.pop()
            for i,marker in enumerate(self.markers):
                if not hits[i] and u in marker:hits[i]=True
            if not self.inside(graph.nodes[u]):
                closed = False
                outside.append(graph.nodes[u])
            for j in graph.incidence.get(u, ()):
                e = graph.edges[j]
                bidirectional = bidirectional and e.forward and e.backward
                v = e.v if e.u == u else e.u
                if v not in self.labels:
                    self.labels[v] = label
                    pending.append(v)
        self.open_nodes[label]=tuple(outside)
        self.marker_hits[label]=tuple(hits)
        self.closed[label] = closed
        self.bidirectional[label] = bidirectional
        return label

    def frontier(self,labels,candidates):
        cells={c.key:c.key for c in candidates if c.key is not None}
        return tuple(sorted({k for label in labels for point in self.open_nodes[label]
                             for k in OpenNodeIndex.rank_targets(point,cells)}))


def car_stop_reachability(graph,coverage,common,arrivals,open_nodes,candidates,cancel=None):
    """Actual reachable stops and optimistic stops via unloaded connections.

    A closed car component cannot acquire a connection by adding tiles.
    All open components may join, so never discard a nearer pedestrian
    attachment merely because a route through them is currently missing.
    """
    reachable=set(common)
    possible=set(common)
    components=None
    frontier=set()
    for reached in arrivals:
        check_cancelled(cancel)
        reachable.intersection_update(reached)
        outside=[node for node,_ in open_nodes if node in reached and node in graph.nodes]
        if not outside:
            possible.intersection_update(reached)
            continue
        if components is None:
            components=Components(graph,coverage,cancel)
            # Traverse each OPEN car component at most once; never scan
            # closed unrelated islands solely to prove they are closed.
            for node,_ in open_nodes:
                if node in graph.nodes:components.label_node(node)
            open_labels={label for label,closed in components.closed.items() if not closed}
            potential={node for node in common if components.labels.get(node) in open_labels}
        possible={node for node in possible if node in reached or node in potential}
        frontier.update(components.frontier(open_labels,candidates))
        cells={c.key:c.key for c in candidates if c.key is not None}
        frontier.update(k for node in outside for k in OpenNodeIndex.rank_targets(graph.nodes[node],cells))
    return reachable,possible,tuple(sorted(frontier))


def walking_start_recovery(graph,coverage,points,indices,max_snap,candidates,*,target=None,
                           target_radius=None,target_all=True,shared_nodes=None,possible_shared_nodes=None,
                           car_frontier=(),cancel=None):
    """Geographic recovery only after failure of the normal walking route.

    A pedestrian may use a small closed component when it serves the actual
    destination. Never replace a nearest open component just because the
    incomplete graph currently cannot route from it. A closed component
    without any eligible destination can be excluded once the full target
    and source snap domains are covered. This is not travel-time ranking.
    """
    indices=tuple(indices)
    if not indices: return {},False,()
    shared_nodes=set(shared_nodes or ())
    possible_shared_nodes=set(shared_nodes if possible_shared_nodes is None else possible_shared_nodes)
    components=Components(graph,coverage,cancel,markers=(shared_nodes,possible_shared_nodes) if target is None else ())
    try:
        original={i:nearest(graph,points[i],max_distance=max_snap) for i in indices}
    except ValueError:
        return {},False,()
    labels={i:components.label(c) for i,c in original.items()}
    if target is not None:
        # No target-domain certificate until every possible attachment is loaded.
        if coverage.clearance(target)<=target_radius+SAFETY_M:
            return {},True,components.frontier(set(labels.values()),candidates)
        targets=radius_snaps(graph,target,target_radius,directed_endpoints=target_all,
                             endpoint_edges=range(len(graph.edges)) if target_all else ())
        if not target_all: targets=targets[:1]
        possible={components.label(c) for c in targets}
    else:
        possible=None
    # Mark reachable stops during component traversal, not by repeatedly
    # scanning the whole shared-road network for each alternative snap.
    def serves(label,nodes=shared_nodes):
        if target is not None:return label in possible
        return components.marker_hits[label][int(nodes is possible_shared_nodes)]
    distinct=len(set(labels.values()))>1
    open_labels={v for v in labels.values() if not components.closed[v]}
    # For a fixed destination, another pedestrian's component is irrelevant.
    # For a free meeting, all walking sources need the same weak component.
    unresolved={label for label in open_labels if not serves(label) or (target is None and distinct)}
    if unresolved:
        return {},True,components.frontier(unresolved,candidates)
    if target is not None:
        # A closed component can contain one-way footpaths. Weak membership
        # alone does not prove that a start can actually reach the zone.
        # Split all candidate positions once, then propagate reachability
        # backwards from the real admissible destination attachments.
        options={}
        for i in indices:
            o=original[i]
            if not components.closed[labels[i]]:
                options[i]=(o,);continue
            alternatives=radius_snaps(graph,points[i],max_snap,directed_endpoints=True)
            options[i]=(o,*(c for c in alternatives if c!=o))
        flat=[(i,c) for i,opts in options.items() for c in opts]
        if not targets:return {},False,()
        view,starts,_=snap(graph,[target]*len(targets)+[points[i] for i,_ in flat],
                           max(max_snap,target_radius),False,choices=tuple(targets)+tuple(c for _,c in flat))
        reached=set(starts[:len(targets)]);stack=list(reached)
        reverse=view.reverse_adjacency
        iteration=0
        while stack:
            iteration+=1
            if iteration&255==0:check_cancelled(cancel)
            node=stack.pop()
            for v,_ in reverse.get(node,()):
                if v not in reached:reached.add(v);stack.append(v)
        changed={};unresolved=set();selected=set()
        targets_open=any(not components.closed[label] for label in possible)
        for (i,c),node in zip(flat,starts[len(targets):]):
            if i in selected:continue
            label=components.label(c)
            if node in reached:
                selected.add(i)
                if c!=original[i]:
                    if coverage.clearance(points[i])<=max_snap+SAFETY_M:
                        return {},True,components.frontier(open_labels,candidates)
                    changed[i]=c
            elif not components.closed[label] and (targets_open or label in possible):
                # A better-ranked open attachment may acquire a directed
                # connection later. Never silently bypass that possibility.
                unresolved.add(label)
        if unresolved:return {},True,components.frontier(unresolved,candidates)
        return changed,False,()
    options={}
    for i in indices:
        label=labels[i];o=original[i]
        if not components.closed[label]:
            options[i]=(o,);continue
        if coverage.clearance(points[i])<=max_snap+SAFETY_M:
            return {},True,components.frontier(open_labels,candidates)
        if not distinct and serves(label) and components.bidirectional[label]:
            options[i]=(o,);continue
        alternatives=radius_snaps(graph,points[i],max_snap,directed_endpoints=True)
        options[i]=(o,*(c for c in alternatives if c!=o))
        for c in options[i]:components.label(c)
    # A common weak component containing a shared stopping point. Prefer
    # retaining nearest starts, then geometric connector lengths.
    common=set.intersection(*(set(components.label(c) for c in opts) for opts in options.values()))
    feasible=[]
    optimistic_car=[]
    def score_for(selected):
        return (sum(selected[i]!=original[i] for i in indices),
                fsum(selected[i][2] for i in indices),
                max(selected[i][2] for i in indices),tuple((i,selected[i]) for i in indices))
    directed={label for label in common if not components.bidirectional[label] and serves(label,possible_shared_nodes)}
    for label in common-directed:
        if not serves(label,possible_shared_nodes):continue
        selected={i:next(c for c in opts if components.label(c)==label) for i,opts in options.items()}
        score=score_for(selected)
        if serves(label):feasible.append((score,selected))
        else:optimistic_car.append(score)
    if directed:
        # A shared weak component is insufficient on one-way footpaths.
        # Split candidate positions once, reuse the ranked directed
        # reachability traversal and consider only actual common car stops.
        flat=[(i,c) for i,opts in options.items() for c in opts if components.label(c) in directed]
        view,starts,_=snap(graph,[points[i] for i,c in flat],max_snap,False,choices=tuple(c for i,c in flat))
        by_source={i:[] for i in indices}
        for (i,c),node in zip(flat,starts):by_source[i].append((c,node))
        reachable={i:reachability_labels(view,[node for c,node in by_source[i]],cancel=cancel) for i in indices}
        smallest=min(reachable.values(),key=len)
        seen=set()
        for iteration,node in enumerate(smallest):
            if iteration&255==0:check_cancelled(cancel)
            if node not in possible_shared_nodes or not all(node in reachable[i] for i in indices):continue
            ranks=tuple(reachable[i][node] for i in indices)
            actual=node in shared_nodes
            if (ranks,actual) in seen:continue
            seen.add((ranks,actual))
            selected={i:by_source[i][rank][0] for i,rank in zip(indices,ranks)}
            score=score_for(selected)
            if actual:feasible.append((score,selected))
            else:optimistic_car.append(score)
    # Optimistically merge all open candidate components and allow a
    # future shared stop there. If this could select a geographically
    # preferable assignment, expand those boundaries before committing.
    open_label=object()
    def relaxed(c):
        label=components.label(c)
        return label if components.closed[label] else open_label
    relaxed_common=set.intersection(*(set(relaxed(c) for c in opts) for opts in options.values()))
    best=min(feasible) if feasible else None
    if optimistic_car and (best is None or min(optimistic_car)<best[0]):
        return {},True,tuple(car_frontier)
    if open_label in relaxed_common:
        selected_open={i:next(c for c in opts if relaxed(c) is open_label) for i,opts in options.items()}
        score=(sum(selected_open[i]!=original[i] for i in indices),
               fsum(selected_open[i][2] for i in indices),
               max(selected_open[i][2] for i in indices),tuple((i,selected_open[i]) for i in indices))
        if best is None or score<best[0]:
            unresolved={components.label(c) for opts in options.values() for c in opts
                        if relaxed(c) is open_label}
            return {},True,components.frontier(unresolved,candidates)
    if best is None:return {},False,()
    _,selected=best
    return {i:c for i,c in selected.items() if c!=original[i]},False,()


def reachability_labels(view, options, *, cancel=None):
    """Best-ranked snap able to reach each vertex, in directed graph order.

    Visit each vertex/arc at most once per source: an already reached node's
    entire outgoing closure was visited by an earlier, preferable snap.
    This avoids the Cartesian product of candidate edges.
    """
    labels = {}
    adj = view.adjacency
    iterations=0
    for rank, start in enumerate(options):
        if start in labels:
            continue
        labels[start] = rank
        pending = [start]
        while pending:
            iterations+=1
            if iterations&255==0:check_cancelled(cancel)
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


def choose_reachable(graph, points, speeds, options, original, max_snap, isolated, *, cancel=None):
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
    labels = {i: reachability_labels(view, per_source[i],cancel=cancel) for i in active}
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
        for iteration,node in enumerate(smallest):
            if iteration&255==0: check_cancelled(cancel)
            if all(node in ls for ls in labels.values()):
                consider([labels[i][node] for i in range(len(points))])
    else:
        for rank,node in enumerate(per_source[anchor]):
            if all(node in ls for ls in labels.values()):
                ranks = [labels[i][node] if i in labels else 0 for i in range(len(points))]
                ranks[anchor] = rank
                consider(ranks)
    return selected


def recover_local_snap(graph, coverage, points, speeds, max_snap, *, prove_stable=False,candidates=(),cancel=None):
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
    components = Components(graph,coverage,cancel)
    labels = tuple(components.label(c) for c in original)
    if len(set(labels)) < 2:
        return Recovery()
    isolated = tuple(i for i,label in enumerate(labels) if components.closed[label])
    open_labels={label for label in labels if not components.closed[label]}
    frontier=components.frontier(open_labels,candidates)
    if not isolated:
        return Recovery(original=original,frontier=frontier,pending=True)
    options = []
    for i,p in enumerate(points):
        o = original[i]
        # Preserve nearest as first even in floating-point ties.
        snap_candidates = radius_snaps(graph,p,max_snap,directed_endpoints=True)
        options.append((o, *(c for c in snap_candidates if c != o)))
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
        choices = choose_reachable(graph,points,speeds,feasible,original,max_snap,isolated,cancel=cancel)
    if choices is not None:
        # Preserve all nearest attachments on still-open components. An
        # alternative chosen merely because their missing connection is
        # not loaded would change the geographic snap prematurely.
        if (any(c!=o and i not in isolated for i,(c,o) in enumerate(zip(choices,original)))
                and not all(coverage.clearance(p)>max_snap+SAFETY_M for p in points)):
            return Recovery(isolated,None,original,frontier=frontier,pending=True)
        # All open components may join beyond the loaded area. If that
        # optimistic merge permits a geographically preferable assignment,
        # the current alternative is not yet the final snap selection.
        open_options=[tuple(c for c in opts if not components.closed[components.label(c)]) for opts in options]
        if all(open_options):
            optimistic=tuple(min(opts,key=lambda c:(c!=original[i],c[2],graph.arc(c[0])[4],c[1]))
                             for i,opts in enumerate(open_options))
            if choice_score(graph,points,optimistic,original,isolated)<choice_score(graph,points,choices,original,isolated):
                unresolved={components.label(c) for opts in open_options for c in opts}
                return Recovery(isolated,None,original,frontier=components.frontier(unresolved,candidates),pending=True)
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
    if not sealed:
        open_labels.update(label for labels_ in choice_labels for label in labels_ if not components.closed[label])
        frontier=components.frontier(open_labels,candidates)
    return Recovery(isolated, None, original, sealed,frontier=frontier,pending=not sealed)
