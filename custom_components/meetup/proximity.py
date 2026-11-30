"""Short-distance grouping, independent of the map and the route solver.

A group is an explicit approximation, not evidence of physical connectivity.
Never merge through a chain: every pair in a group must pass the
entry or retention distance. Exhaustive partitions are cheap for 2–4 people.
"""
from dataclasses import dataclass
from itertools import combinations
from math import atan2, ceil, degrees, fsum, hypot

from .routing import distance, interpolate, unit_vector
from .uncertainty import empty_estimate
from .route_geometry import local_features

NEAR_M = 10.0
RELEASE_M = 15.0
ACCURACY_LIMIT_M = 35.0


def center(points):
    """Unweighted spherical centroid (only used for very close positions)."""
    vectors = [unit_vector(p) for p in points]
    x, y, z = (fsum(v[i] for v in vectors) for i in range(3))
    return degrees(atan2(z, hypot(x, y))), degrees(atan2(y, x))


@dataclass(frozen=True)
class Groups:
    points: tuple
    accuracy: tuple
    members: tuple  # zero-based original person indices
    diameter_m: float

    def __post_init__(self):
        if not self.members or len(self.points) != len(self.members) or len(self.accuracy) != len(self.members):
            raise ValueError('Invalid effective group lengths')
        indices = sorted(i for group in self.members for i in group)
        if any(not group for group in self.members) or indices != list(range(len(indices))):
            raise ValueError('Groups must partition the original sources')

    @property
    def mode(self):
        if len(self.points) == 1:
            return 'co_located'
        return 'grouped_network' if len(self.points) < sum(map(len, self.members)) else 'network'

    def metadata(self):
        return {'calculation_mode': self.mode,
                'routing_groups': [[i + 1 for i in group] for group in self.members],
                'effective_gps_accuracy_m': list(self.accuracy),
                'effective_person_count': len(self.points),
                'max_pair_distance_m': round(self.diameter_m, 3)}

    def expand(self, values):
        """Return one value per physical tracker, in the original order."""
        if len(values) != len(self.members):
            raise ValueError("Effective value count does not match groups")
        expanded = [None] * sum(map(len, self.members))
        for group, value in zip(self.members, values):
            for i in group:
                expanded[i] = value
        return expanded


def partitions(indices):
    """Yield each unordered set partition exactly once."""
    if not indices:
        yield ()
        return
    first, *rest = indices
    for partition in partitions(rest):
        yield ((first,), *partition)
        for j, group in enumerate(partition):
            yield (*partition[:j], (first, *group), *partition[j+1:])


def _center_radius(points, accuracy, group):
    """Keep the old exact two-person midpoint/radius convention."""
    if len(group) == 1:
        i = group[0]
        return tuple(points[i]), accuracy[i]
    ordered = sorted(group, key=lambda i: tuple(points[i]))
    locations = [tuple(points[i]) for i in ordered]
    if all(p == locations[0] for p in locations):
        midpoint, extent = locations[0], 0.
    elif len(group) == 2:
        midpoint = interpolate(*locations, 0.5)
        extent = distance(*locations) / 2
    else:
        midpoint = center(locations)
        extent = max(distance(p, midpoint) for p in locations)
    radius = max(accuracy[i] for i in group) + extent if all(accuracy[i] is not None for i in group) else None
    return midpoint, radius


def _make_groups(points, accuracy, members, diameter):
    centers = [_center_radius(points, accuracy, g) for g in members]
    return Groups(tuple(p for p, _ in centers), tuple(a for _, a in centers), members, diameter)


def group_positions(points, accuracy, previous_members=(), *, identities=None, exact=()):
    """Complete-link groups with intact old groups first; compact splits next.

    Every pair in a new group must be within 10 m. A subset of an old
    group may remain together up to 15 m. Accuracy gates both cases.
    Geographic tie-breaking is independent of input order; stable tracker
    identities resolve otherwise indistinguishable inputs when supplied.
    """
    n = len(points)
    if not n or len(accuracy) != n or (identities is not None and len(identities) != n):
        raise ValueError('Invalid grouping input lengths')
    indices = tuple(range(n))
    pairs = { (i, j): distance(points[i], points[j]) for i, j in combinations(indices, 2) }
    diameter = max(pairs.values(), default=0.)
    previous = tuple(frozenset(g) for g in previous_members)
    good = [i in exact or (a is not None and 0 < a < ACCURACY_LIMIT_M) for i,a in enumerate(accuracy)]
    # Cache eligibility and score components per subset, not per partition.
    metrics = {}
    for size in range(1, n+1):
        for group in combinations(indices, size):
            edges = tuple(combinations(group, 2))
            extent = max((pairs[e] for e in edges), default=0.)
            if any(i in exact and j in exact and tuple(points[i])!=tuple(points[j]) for i,j in edges):
                continue
            retained = any(set(group) <= old for old in previous)
            if size > 1 and (not all(good[i] for i in group) or extent > (RELEASE_M if retained else NEAR_M)):
                continue
            # Only reward complete previous groups that still fit together.
            # Once a group breaks, prefer fewer, compact groups. Count
            # retained people only as a tie-breaker, not quadratic bonds.
            intact = sum(len(old) for old in previous if len(old) > 1 and old <= set(group))
            retained_people = sum(any(i in old and len(old.intersection(group)) >= 2
                                      for old in previous) for i in group)
            signature = tuple(sorted((tuple(points[i]), accuracy[i] is None,
                                      accuracy[i] if accuracy[i] is not None else 0.,
                                      identities[i] if identities is not None else '') for i in group))
            metrics[group] = intact, retained_people, extent, signature
    def score(partition):
        values = [metrics[g] for g in partition]
        return (-sum(v[0] for v in values), len(partition),
                max(v[2] for v in values), fsum(sorted(v[2] for v in values)),
                -sum(v[1] for v in values), tuple(sorted(v[3] for v in values)))
    valid = (p for p in partitions(indices) if all(g in metrics for g in p))
    best = min(valid, key=score)
    # Preserve the historical grouped-first, then physical-index ordering.
    members = tuple(sorted(best, key=lambda g: (-len(g), g)))
    return _make_groups(points, accuracy, members, diameter)


def anchor_groups(points, accuracy, groups, speeds, previous_members=(), *, identities=None, exact=()):
    """One compatible stationary anchor; independently partition mobile starts."""
    n = len(points)
    if len(accuracy) != n or len(speeds) != n:
        raise ValueError('Invalid anchor input lengths')
    stationary = tuple(i for i, v in enumerate(speeds) if v == 0)
    if not stationary:
        return groups
    fixed=tuple(i for i in stationary if i in exact)
    if fixed and any(tuple(points[i])!=tuple(points[fixed[0]]) for i in fixed):
        return None  # distinct configured centres cannot share an exact target
    identical = all(tuple(points[i]) == tuple(points[stationary[0]]) for i in stationary)
    if not identical:
        retained = any(set(stationary) <= set(g) for g in previous_members)
        threshold = RELEASE_M if retained else NEAR_M
        if not (all(i in exact or (accuracy[i] is not None and 0 < accuracy[i] < ACCURACY_LIMIT_M) for i in stationary)
                and all(distance(points[i], points[j]) <= threshold for i, j in combinations(stationary, 2))):
            return None
    target, radius = (tuple(points[fixed[0]]),0.) if fixed else _center_radius(points, accuracy, stationary)
    if len(groups.members) == 1 or all(tuple(p) == tuple(points[0]) for p in points) or len(stationary) == n:
        return Groups((target,), (radius,), (tuple(range(n)),), groups.diameter_m)
    mobile = tuple(i for i in range(n) if i not in stationary)
    index = {i: j for j, i in enumerate(mobile)}
    prior = tuple(tuple(index[i] for i in g if i in index) for g in previous_members if any(i in index for i in g))
    mg = group_positions([points[i] for i in mobile], [accuracy[i] for i in mobile], prior,
                         identities=[identities[i] for i in mobile] if identities is not None else None)
    members = (stationary,) + tuple(tuple(mobile[i] for i in g) for g in mg.members)
    # Keep original ordering when every person is an independent source.
    if all(len(g) == 1 for g in members):
        members = tuple(sorted(members))
    result=_make_groups(points, accuracy, members, groups.diameter_m)
    if fixed:
        ps=list(result.points); radii=list(result.accuracy)
        j=members.index(stationary);ps[j]=target;radii[j]=radius
        return Groups(tuple(ps),tuple(radii),members,result.diameter_m)
    return result


def local_result(points, accuracy, groups, speeds_kmh):
    """Map-free local estimate; deliberately no OSM optimality certificate.

    Radius encloses the reported GPS circles around the published center if
    the input radii are treated as hard bounds (real GPS accuracy is not).
    The time estimate assumes unobstructed local movement to that center.
    """
    if len(points) != len(accuracy) or len(points) != len(speeds_kmh) or len(groups.points) != 1:
        raise ValueError('Invalid local estimate input lengths')
    midpoint = groups.points[0]
    distances = [distance(p, midpoint) for p in points]
    speeds = tuple(v/3.6 for v in speeds_kmh)
    distances = [d if v else 0. for d,v in zip(distances,speeds)]
    times = [d/v if v else 0. for d,v in zip(distances,speeds)]
    upper = max(times)
    uncertainty = empty_estimate(accuracy)
    radius = groups.accuracy[0]
    uncertainty.update(uncertainty_method='local_gps_radius',
                       meeting_accuracy_m=ceil(radius) if radius is not None else None)
    # For a stationary target, its own uncertain position also contributes
    # to mobile arrival-time uncertainty. Stationary durations remain zero.
    if not any(speeds) or (all(a is not None for a in accuracy) and radius is not None):
        target_error = radius if 0 in speeds else 0.
        earliest = max((max(0., d-a-target_error)/v if v else 0.)
                       for d,a,v in zip(distances,accuracy,speeds))
        latest = max(((d+a+target_error)/v if v else 0.)
                     for d,a,v in zip(distances,accuracy,speeds))
        uncertainty.update(uncertainty_status='estimated',
                           time_uncertainty_seconds=ceil(max(upper - earliest, latest - upper)),
                           local_earliest_seconds=round(earliest, 2),
                           local_latest_seconds=round(latest, 2))
    else:
        uncertainty['uncertainty_status'] = 'missing_gps_accuracy'
    return {'status': 'co_located', 'reason': None, 'latitude': midpoint[0], 'longitude': midpoint[1],
            'distance_m': max(distances), 'individual_m': distances, 'travel_seconds':upper,
            'route_geometry':[local_features(p,midpoint) if v else [] for p,v in zip(points,speeds)],
            'individual_seconds':times,'minutes':round(upper/60,2),
            'individual_minutes':[round(t/60,2) for t in times],
            'snap_m': [None] * len(points), 'boundary_checked': False, 'snap_covered': False,
            'within_tolerance': None, 'held_previous_point': False,
            'lower_bound_seconds':None,'upper_bound_seconds':None,'lower_bound_minutes': None, 'upper_bound_minutes': None, 'optimality_gap_seconds': None,
            'bound_scope': 'local_geometric_estimate', 'osm_data_status': 'not_required',
            'search_pending': False, 'search_exhausted': False, 'search_strategy': 'not_required',
            **groups.metadata(), **uncertainty}
