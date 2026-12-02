"""Exact small-cell oracle for the continuous one-ride transfer theorem.

Only closed, already validated homogeneous route templates are accepted.
The caller owns topology, endpoint/turn legality and positive-vs-zero ride
eligibility. No graph-wide certificate follows from solving one cell.
Rational arithmetic is deliberate: this is an independent reference for
AP12, not an operation on every edge of the regional production graph.
"""
from dataclasses import dataclass
from fractions import Fraction
from itertools import product


def _interval(row):
    lo, hi = map(Fraction, row)
    if not 0 <= lo <= hi <= 1:
        raise ValueError('Invalid continuous interval')
    return lo, hi


@dataclass(frozen=True, slots=True)
class ArrivalLine:
    intercept: Fraction
    slope: Fraction
    lo: Fraction
    hi: Fraction
    # None means the common terminal fraction, not an unknown coordinate.
    transfers: tuple

    def value(self, x):
        x = Fraction(x)
        if not self.lo <= x <= self.hi:
            raise ValueError('Terminal outside line domain')
        return self.intercept + self.slope*x

    def witness(self, x):
        self.value(x)
        x = Fraction(x)
        return tuple(x if v is None else v for v in self.transfers)


def arrival_lines(intercept, slopes, domains, *, terminal=(0, 0),
                  terminal_slope=0, orders=()):
    """Eliminate up to two transfer fractions from a homogeneous cell.

    Cost = intercept + sum(slopes[i]*z[i]) + terminal_slope*x.
    Each z[i] and x lies in a supplied CLOSED interval. An order (i,j)
    means coordinate i <= coordinate j; terminal has index len(domains).
    Order constraints may only couple positions on the same canonical
    physical segment. Reverse traversal reverses the inequality.

    For each fixed x, a linear minimum exists at a vertex of the order
    polytope. At a vertex each connected block of equal coordinates is
    pinned to an interval endpoint or to x; otherwise the block can be
    shifted in both directions. Enumerate these possible assignments,
    intersect their feasible x ranges, and retain their affine costs and
    reconstructible transfer witnesses. Their lower envelope is exact.
    This includes isolated feasible points, equality and zero slopes.
    """
    bounds = tuple(_interval(d) for d in domains)
    n = len(bounds)
    coeff = tuple(map(Fraction, slopes))
    if n > 2 or len(coeff) != n:
        raise ValueError('Expected at most two transfer variables')
    base, slope = Fraction(intercept), Fraction(terminal_slope)
    left, right = _interval(terminal)
    orders = tuple(tuple(o) for o in orders)
    if any(len(o) != 2 or any(type(i) is not int or not 0 <= i <= n for i in o)
           for o in orders):
        raise ValueError('Invalid transfer order')
    cuts = sorted({v for d in bounds for v in d})
    options = []
    for lo, hi in bounds:
        values = [v for v in cuts if lo <= v <= hi]
        if max(lo, left) <= min(hi, right):
            values.append(None)
        options.append(values)
    lines = {}
    for chosen in product(*options):
        l, r, b, m = left, right, base, slope
        for v, c, (lo, hi) in zip(chosen, coeff, bounds):
            if v is None:
                l, r, m = max(l, lo), min(r, hi), m+c
            else:
                b += c*v
        coords = chosen+(None,)
        for i, j in orders:
            a, z = coords[i], coords[j]
            if a is None and z is None:
                continue
            if a is None:
                r = min(r, z)
            elif z is None:
                l = max(l, a)
            elif a > z:
                break
        else:
            if l <= r:
                line = ArrivalLine(b, m, l, r, chosen)
                lines.setdefault(line, None)
    return tuple(lines)


def exact_minimax(groups):
    """Small independent minimax oracle over closed arrival-line domains.

    Returns (time, common fraction, selected lines), or None. Between
    interval boundaries and pairwise line crossings, the minimum line
    for each source and the maximum of those minima are affine. Their
    optimum is therefore attained at one of these events. This oracle
    deliberately retains even tiny slope differences and isolated points.
    """
    groups = tuple(tuple(g) for g in groups)
    if not 1 <= len(groups) <= 4 or any(not g for g in groups):
        return None
    lines = tuple(line for g in groups for line in g)
    cuts = {v for line in lines for v in (line.lo, line.hi)}
    for i, a in enumerate(lines):
        for b in lines[i+1:]:
            if a.slope != b.slope:
                x = (b.intercept-a.intercept)/(a.slope-b.slope)
                if max(a.lo, b.lo) <= x <= min(a.hi, b.hi):
                    cuts.add(x)
    best = None
    for x in sorted(cuts):
        selected = []
        for g in groups:
            active = [line for line in g if line.lo <= x <= line.hi]
            if not active:
                break
            selected.append(min(active, key=lambda line: line.value(x)))
        else:
            times = tuple(line.value(x) for line in selected)
            score = (max(times), sum(times), x)
            if best is None or score < best[0]:
                best = (score, tuple(selected))
    return None if best is None else (best[0][0], best[0][2], best[1])
