"""Best-first geographic search over a possibly disconnected union of OSM tiles.

A route of cost <= U from i to a meeting point, followed by the reverse
of j's route, has length <= 2U. If i's route crosses a frontier segment at
x, d(i,x)+d(j,x) <= 2U for EVERY partner j. This yields a lower bound
on any solution which uses the missing side, without querying the server.

Frontier segments, not the bounding rectangle, define covered territory.
Geometry uses the same spherical distance model as the router. In time
mode each source has an individual speed, and all search priorities are
seconds (snap clearances remain metres). See bounds.weighted_side_bounds.
"""
from dataclasses import dataclass, replace
from functools import cached_property, lru_cache
from math import ceil, cos, floor, inf, radians, isfinite

from .routing import R, bbox_area, distance, travel_speeds
from .bounds import weighted_side_bounds, fixed_side_bounds, fixed_individual_lower, gps_free_seconds
from .tile_grid import ROW_COUNT, point_tile, tile_bbox

SAFETY_M = 2.0
SAMPLE_M = 40.0
INTERIOR_MARGIN_DEG = 2e-6


def strictly_covered(point, keys, boxes):
    """Prove a small margin box around a node lies in the loaded XYZ union.

    The query bbox is rounded outwards to six decimals. Four corner cells
    suffice for this tiny box on the fixed, aligned z13 grid; internal
    seams are not an open boundary. Unsupported coordinates stay open.
    """
    try:
        key = point_tile(point)
        if key not in keys:
            return False
        if key not in boxes:
            boxes[key] = tile_bbox(key)
        s,w,n,e = boxes[key]
        lat,lon = point
        m = INTERIOR_MARGIN_DEG
        if s+m < lat < n-m and w+m < lon < e-m:
            return True
        return all(point_tile((lat+dy,lon+dx)) in keys
                   for dy in (-m,m) for dx in (-m,m))
    except ValueError:
        return False


@dataclass(frozen=True,slots=True)
class Side:
    neighbor: tuple | None
    a: tuple
    b: tuple


@lru_cache(maxsize=4096)
def cell_sides(key):
    """XYZ sides and conservative diagonal point contacts, no wrapping."""
    y, x = key
    s, w, n, e = tile_bbox(key)
    def neighbor(dy, dx):
        a, b = y+dy, x+dx
        return (a,b) if 0 <= a < ROW_COUNT and 0 <= b < ROW_COUNT else None
    return (Side(neighbor(0,-1),(s,w),(n,w)), Side(neighbor(0,1),(s,e),(n,e)),
            Side(neighbor(-1,0),(n,w),(n,e)), Side(neighbor(1,0),(s,w),(s,e)),
            Side(neighbor(-1,-1),(n,w),(n,w)), Side(neighbor(-1,1),(n,e),(n,e)),
            Side(neighbor(1,-1),(s,w),(s,w)), Side(neighbor(1,1),(s,e),(s,e)))


@lru_cache(maxsize=4096)
def side_samples(a, b):
    """Sample along a meridian or parallel, with a known maximum spacing."""
    length = R * (abs(radians(b[0] - a[0])) if a[1] == b[1]
                  else cos(radians(a[0])) * abs(radians(b[1] - a[1])))
    count = max(1, ceil(length / SAMPLE_M))
    return tuple((a[0] + (b[0] - a[0]) * k / count,
                  a[1] + (b[1] - a[1]) * k / count) for k in range(count + 1)), length / count


def side_bounds(side, points, speeds):
    """Conservative time bound and metre clearances for a frontier segment."""
    samples, spacing = side_samples(side.a, side.b)
    return weighted_side_bounds(samples, spacing, points, speeds)


@dataclass(frozen=True,slots=True)
class Candidate:
    key: tuple | None
    lower_cost: float  # seconds; raw frontier bound or ranked-copy source bound
    clearance_m: tuple
    source_lower_seconds: tuple = ()

@dataclass(frozen=True)
class TileCoverage:
    """Explicit union of downloaded cells; bbox is diagnostic only."""
    keys: frozenset

    @cached_property
    def bbox(self):
        boxes = [tile_bbox(k) for k in self.keys]
        return (min(b[0] for b in boxes), min(b[1] for b in boxes),
                max(b[2] for b in boxes), max(b[3] for b in boxes))

    @cached_property
    def area(self):
        return sum(bbox_area(tile_bbox(k)) for k in self.keys)

    @cached_property
    def frontier(self):
        return tuple(side for k in sorted(self.keys) for side in cell_sides(k)
                     if side.neighbor not in self.keys)

    def contains(self, point):
        try:
            return point_tile(point) in self.keys
        except ValueError:
            return False

    def candidates(self, points, speeds, *, side_cache=None):
        """One priority per unfilled neighboring cell, including holes."""
        out = {}
        for side in self.frontier:
            # Cache only within a single search with immutable input
            # positions/speeds; key by geometry, not neighbor identity.
            key=(side.a,side.b)
            cached=side_cache.get(key) if side_cache is not None else None
            if cached is None:
                source=()
                if 0 in speeds:
                    samples,spacing=side_samples(side.a,side.b)
                    source,clearance=fixed_side_bounds(samples,spacing,points,speeds)
                    bound=min(source)
                else:
                    bound,clearance=side_bounds(side,points,speeds)
                if side_cache is not None: side_cache[key]=(bound,clearance,source)
            else:
                bound,clearance,source=cached
            previous = out.get(side.neighbor)
            if previous:
                bound = min(bound, previous.lower_cost)
                clearance = tuple(min(a, b) for a, b in zip(clearance, previous.clearance_m))
                if source:
                    source = tuple(map(min, zip(source, previous.source_lower_seconds)))
            out[side.neighbor] = Candidate(side.neighbor, bound, clearance, source)
        return sorted(out.values(), key=lambda c: (c.lower_cost, c.key is None, c.key or (0, 0)))

    def clearance(self, point):
        """Conservative radius of a ball fully within the union."""
        if not self.contains(point):
            return 0.
        return min((max(0., min(distance(point, x) for x in samples) - spacing / 2 - .01)
                    for side in self.frontier for samples, spacing in [side_samples(side.a, side.b)]),
                   default=inf)

    def certificate(self, points, result, candidates=None, *, speeds, graph_bounds=None):
        candidates = self.candidates(points, speeds) if candidates is None else candidates
        free=gps_free_seconds(result,speeds)
        escape = max(0.,min((c.lower_cost for c in candidates), default=inf)-max(free))
        clearances = [min((c.clearance_m[i] for c in candidates), default=inf)
                      if self.contains(p) else 0. for i, p in enumerate(points)]
        snap_ok = not result.get('gps_snap_network_pending',False) and all(d > o + SAFETY_M for d, o in zip(clearances, result.get('snap_domain_m',result['snap_m'])))
        safety_seconds = SAFETY_M/min(v for v in travel_speeds(points,speeds) if v)
        geometric_escape = escape
        # Global attachment bounds cannot be assigned to particular cells.
        # For fixed targets combine separately for each mobile source.
        graph_sources = (graph_bounds or {}).get('source_bounds') if snap_ok else None
        if graph_sources is not None and (len(graph_sources) != len(points) or not all(b >= 0 for b in graph_sources)):
            graph_sources = None
        if graph_sources is not None and 0 not in speeds:
            escape = max(escape, min(graph_sources))
        detail = {'checked':snap_ok and escape>result['travel_seconds']+safety_seconds,
                  'escape_lower_seconds':escape,'safety_seconds':safety_seconds,
                  'snap_covered':snap_ok,'safety_m':SAFETY_M, 'snap_clearance_m':clearances,
                  'frontier_tiles':len(candidates), 'geometric_escape_lower_seconds':geometric_escape}
        if 0 in speeds and all(c.source_lower_seconds for c in candidates):
            bounds = tuple(max(0.,min((c.source_lower_seconds[i] for c in candidates), default=inf)-free[i])
                           for i in range(len(points)))
            if graph_sources is not None:
                bounds = tuple(map(max, zip(bounds, graph_sources)))
                detail['escape_lower_seconds'] = min(bounds)
            individual_lower = fixed_individual_lower(points, speeds, result['individual_seconds'], bounds,
                                                      tuple(SAFETY_M/v if v else 0. for v in speeds),free)
            lower = max(individual_lower)
            detail.update(fixed_lower_seconds=lower, fixed_individual_lower_seconds=individual_lower,
                          checked=snap_ok and lower >= result['travel_seconds'])
        return detail


def partial_snap_needed(candidate, progress):
    """Urgent snap repairs while establishing feasibility at a fixed target.

    Repair the anchor and disconnected starts first. A connected start's
    uncertain snap has lower urgency while establishing feasibility;
    its candidate remains eligible by route bound, and all snaps must still
    be certified before declaring an optimum. If the anchor is unknown, consider all snaps.
    """
    if candidate.key in progress.get('gps_snap_frontier_keys',()): return True
    offsets = progress.get('snap_m')
    if offsets is None:
        return False
    missing = progress.get('unreachable', ())
    anchor = progress.get('anchor')
    sources = set(missing) | {anchor} if missing and anchor is not None else range(len(offsets))
    return any(candidate.clearance_m[i] <= offsets[i] + SAFETY_M for i in sources)


def result_snap_needed(candidate, result):
    """Prioritize the complete snap domain, not just the selected offset."""
    if candidate.key in result.get('gps_snap_frontier_keys',()): return True
    # The published snap_domain_m belongs to the actual route. A joint
    # search must also keep tiles needed by alternative recovery domains.
    offsets=result.get('multimodal_search_snap_domain_m',result.get('gps_search_snap_domain_m',result.get('snap_domain_m',result.get('snap_m'))))
    return offsets is not None and any(d<=o+SAFETY_M for d,o in zip(candidate.clearance_m,offsets))


def prioritized(candidates, result, max_snap, failed_index=None, *, fixed_progress=None):
    """Snap coverage first, then the geometric ellipse bound.

    If snapping failed, only nearby missing cells could repair that error.
    If all starts snapped but no rendezvous exists, keep expanding outward.
    """
    if failed_index is not None and failed_index < 0:
        raise ValueError("Invalid real tracker index")
    if not candidates:
        return []
    if failed_index is not None and failed_index >= len(candidates[0].clearance_m):
        raise ValueError("Invalid real tracker index")
    if failed_index is not None:
        domains=(fixed_progress or {}).get('snap_m') or ()
        radius=domains[failed_index] if failed_index<len(domains) else max_snap
        return sorted((c for c in candidates if c.clearance_m[failed_index] <= radius + SAFETY_M),
                      key=lambda c: (c.clearance_m[failed_index], c.lower_cost, c.key or (0, 0)))
    # A partial fixed-target solve already knows which sources are connected.
    # Only missing routes can establish feasibility. Prioritize their snaps
    # and the anchor; connected starts retain their ordinary route priority.
    progress = fixed_progress or {}
    missing = progress.get('unreachable', ()) if result is None else ()
    if missing:
        candidates = [replace(c, lower_cost=min(c.source_lower_seconds[i] for i in missing))
                      if c.source_lower_seconds else c for c in candidates]
    def priority(c):
        snap_needed = (partial_snap_needed(c, progress) if result is None else
                       result_snap_needed(c,result))
        frontier=(result or progress).get('gps_snap_frontier_keys',())
        return (c.key not in frontier,not snap_needed, c.lower_cost, c.key or (0, 0))
    return sorted(candidates, key=priority)


# Ordered priorities, NOT certificates about the contents of missing cells.
JOINT_COMPONENT=0
JOINT_SNAP=1
JOINT_ROUTE=2
JOINT_EXPLORATORY=3


@dataclass(frozen=True,slots=True)
class JointFrontier:
    ordered: tuple
    tiers: dict

    def tier(self,candidate):
        return self.tiers[candidate.key]

    def batch(self,candidates):
        """Cache/local extraction cannot leapfrog a higher priority tier."""
        if not candidates:return []
        tier=self.tier(candidates[0])
        if tier==JOINT_EXPLORATORY:return list(candidates[:1])
        return [c for c in candidates if self.tier(c)==tier]


def optional_map_probe(previous,signature,keys,eta,tolerance):
    """Practical optional exploration budget, NOT an optimality bound.

    Count two evaluated expansions without material ETA improvement on
    the same routing inputs. Repeated evaluation of the same footprint
    consumes no budget. A changed input, shrink or meaningful new ETA
    on the same graph starts a fresh comparison.
    """
    keys=frozenset(keys)
    delta=max(1.,tolerance)
    if previous is None or previous[0]!=signature or not previous[1]<=keys:
        return (signature,keys,eta,eta,0)
    _,old_keys,best,last_eta,stalled=previous
    if old_keys==keys:
        if abs(eta-last_eta)>delta:return (signature,keys,eta,eta,0)
        return (signature,keys,min(best,eta),eta,stalled)
    if eta<best-delta:return (signature,keys,eta,eta,0)
    return (signature,keys,min(best,eta),eta,stalled+1)


def joint_frontier_plan(candidates,result,speeds,tolerance,*,attachment_scores=None):
    """Rank the full joint-domain frontier without discarding any cell.

    The via-side bound is conditional on a route crossing that side.
    An unseen full OSM way can overhang the boundary; a remote connection
    can also change the selected strict GPS network. No provider or
    maximum unknown edge length is assumed. The incumbent may itself
    cease to be feasible after remapping. Thus use these bounds only to
    order work, not to certify that a missing tile cannot help.

    Explicit component frontiers precede all snap-ball cells. For fixed
    targets any source may become the critical one after remapping:
    consider every source, not only the current bottleneck. A pending
    flag alone does not turn every cell into an urgent snap repair.
    Without a verified upper, retain all ordinary cells in the route
    tier, never downgrade one based on the displayed nominal ETA.
    """
    speeds=tuple(speeds)
    upper=result.get('upper_bound_seconds')
    if upper is None or not isfinite(upper) or upper<0:upper=None
    # Some internal priority results have only a numeric verified upper,
    # but an explicit unverified flag always takes precedence.
    if result.get('multimodal_route_verified') is False:upper=None
    free=gps_free_seconds(result,speeds)
    safety=SAFETY_M/min(v for v in speeds if v)
    component=set(result.get('gps_snap_frontier_keys',()))
    radii=result.get('multimodal_search_snap_domain_m',
                     result.get('gps_search_snap_domain_m',result.get('snap_domain_m',result.get('snap_m'))))
    times=result.get('individual_seconds',())
    attachment_scores=attachment_scores or {}
    mobile=tuple(i for i,v in enumerate(speeds) if v)
    rows=[];tiers={}
    for c in candidates:
        lower=max(0.,c.lower_cost-max(free))
        bottleneck=0.
        sources=mobile
        if 0 in speeds and c.source_lower_seconds:
            source=[(i,max(0.,b-free[i])) for i,(v,b) in enumerate(zip(speeds,c.source_lower_seconds)) if v]
            possible=[(i,b) for i,b in source if upper is None or b<=upper+SAFETY_M/speeds[i]]
            if possible:
                bottleneck=max((times[i] if i<len(times) else 0. for i,_ in possible),default=0.)
                critical=[(i,b) for i,b in possible if (times[i] if i<len(times) else 0.)>=bottleneck-1e-8]
                sources=tuple(i for i,_ in critical)
                rank_bound=min(b for _,b in critical)
            else:
                rank_bound=min((b for _,b in source),default=lower)
            plausible=bool(possible)
        else:
            rank_bound=lower
            plausible=upper is None or lower<=upper+safety
        if c.key in component:tier=JOINT_COMPONENT
        elif radii is not None and any(d<=r+SAFETY_M for d,r in zip(c.clearance_m,radii)):tier=JOINT_SNAP
        elif plausible or upper is None:tier=JOINT_ROUTE
        else:tier=JOINT_EXPLORATORY
        tiers[c.key]=tier
        # A selected finite branch's prefix evidence is not a joint-domain
        # lower bound. Only use competitive known attachments as a tie
        # breaker within the route tier and the same bottleneck tier.
        # Unknown or expensive scores never change eligibility or tier.
        graph_priority=1
        score=rank_bound
        if tier==JOINT_ROUTE:
            values=attachment_scores.get(c.key,())
            graph=min((values[i] for i in sources if i<len(values)),default=inf)
            # When traffic has no verified upper, a nominal route may
            # guide ordering but must not demote a cell to exploration.
            horizon=upper if upper is not None else result.get('travel_seconds')
            if isfinite(graph) and graph>=0. and (horizon is None or graph<=horizon+max(safety,tolerance)):
                graph_priority=0
                score=max(rank_bound,graph)
        # Preserve the raw Candidate and every original priority tier.
        rows.append(((tier,-bottleneck,graph_priority,score,c.key is None,c.key or (0,0)),c))
    return JointFrontier(tuple(c for _,c in sorted(rows,key=lambda row:row[0])),tiers)


def relevant_candidates(candidates, result, speeds, tolerance):
    """Rank only escapes that can improve a time-determining fixed route.

    For mobile rendezvous, keep the original common lower bound. Snap
    certification always takes priority, even when no time gain is possible.
    """
    safety = SAFETY_M/min(v for v in speeds if v)
    if result.get('multimodal_joint_domain'):
        return list(joint_frontier_plan(candidates,result,speeds,tolerance).ordered)
    threshold = result['optimal_travel_seconds'] - tolerance
    free=gps_free_seconds(result,speeds)
    ranked = []
    for c in candidates:
        snap_needed = result_snap_needed(c,result)
        snap_needed |= bool(result.get('gps_snap_network_pending'))
        lower = max(0.,c.lower_cost-max(free))
        bottleneck = 0.
        if 0 in speeds and c.source_lower_seconds:
            # Every source that might prevent reaching the tolerance remains
            # eligible. Prefer the largest CURRENT travel time that could be
            # improved here. Re-evaluate after each newly loaded snapshot;
            # this is only a ranking, not an exclusion/certification rule.
            possible = [(t, b) for v, t, b in zip(speeds, result['individual_seconds'], (max(0.,b-f) for b,f in zip(c.source_lower_seconds,free)))
                        if v and t >= threshold - 1e-8 and b <= threshold + SAFETY_M/v]
            bottleneck = max((t for t, _ in possible), default=0.)
            # Within the bottleneck tier, use the bound of that source, not
            # a deceptively small bound belonging to a noncritical source.
            rank_bound = min((b for t, b in possible if t >= bottleneck - 1e-8), default=lower)
            relevant = bool(possible)
        else:
            rank_bound = lower
            relevant = lower <= threshold + safety
        if snap_needed or relevant:
            # Report the same source bound used for ranking, not the bound
            # of another (shorter) route. Raw frontier candidates stay intact
            # for certification and the unfiltered diagnostic.
            updated = replace(c, lower_cost=rank_bound)
            rank = (c.key not in result.get('gps_snap_frontier_keys',()),not snap_needed, -bottleneck, rank_bound, c.key or (0, 0))
            ranked.append((rank, updated))
    return [candidate for _, candidate in sorted(ranked, key=lambda item: item[0])]


def rank_graph_frontier(candidates, scores, result, speeds, tolerance, fixed_progress=None):
    """Order already eligible cells using observed attachment costs ONLY.

    The graph scores are heuristic: OSM ways may overhang the downloaded
    cell. No candidate is removed or its geometric lower bound altered.
    Preserve snap repair priority and the critical fixed-target source tier.
    """
    if not scores: return list(candidates)
    progress=fixed_progress or {}
    threshold=result['optimal_travel_seconds']-tolerance if result else inf
    def key(c):
        if result:
            snap=result_snap_needed(c,result)
        else: snap=partial_snap_needed(c,progress)
        if c.key in (result or progress).get('gps_snap_frontier_keys',()): return (-1,0,0,c.lower_cost,c.key or (0,0))
        if snap: return (0,0,0,c.lower_cost,c.key or (0,0))
        sources=[i for i,v in enumerate(speeds) if v]
        bottleneck=0.
        if 0 in speeds:
            if result and c.source_lower_seconds:
                possible=[i for i in sources if result['individual_seconds'][i]>=threshold-1e-8 and c.source_lower_seconds[i]<=threshold+SAFETY_M/speeds[i]]
                if possible:
                    bottleneck=max(result['individual_seconds'][i] for i in possible)
                    sources=[i for i in possible if result['individual_seconds'][i]>=bottleneck-1e-8]
            elif not result and progress.get('unreachable'): sources=list(progress['unreachable'])
        vals=scores.get(c.key,())
        graph=min((vals[i] for i in sources if i<len(vals)),default=inf)
        # An unscored cell can still contain a useful unseen way. Rank it
        # by geometry, not by infinity. Prefer a known plausible attachment
        # when its estimated arrival is competitive with the current route.
        plausible=isfinite(graph) and (not result or graph<=result['travel_seconds']+tolerance)
        return (1,-bottleneck,0 if plausible else 1,max(c.lower_cost,graph) if plausible else c.lower_cost,c.key or (0,0))
    return sorted(candidates,key=key)
