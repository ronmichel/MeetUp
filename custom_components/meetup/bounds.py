"""Conservative spherical ellipse bounds and source freshness diagnostics."""
from datetime import datetime, timezone
from itertools import combinations
from math import asin, isfinite, sin, sqrt
from .routing import R, distance, travel_speeds


def weighted_side_bounds(samples, spacing, points, speeds):
    """Conservative seconds until a solution could use this frontier.

    If source i crosses at x before reaching the meeting point in time T,
    d(i,x) <= v_i*T and d(i,x)+d(j,x) <= (v_i+v_j)*T for every j.
    The latter follows by concatenating the remaining i-route with the
    reverse j-route; this is a geometric bound even on directed graphs.
    For a fixed crossing source take the maximum of these necessary bounds;
    then minimize over crossing sources and x. Each source function is
    Lipschitz with constant max(1/v_i, 2/(v_i+v_j)).
    """
    speeds = travel_speeds(points, speeds)
    if 0 in speeds:
        lower, clearance = fixed_side_bounds(samples, spacing, points, speeds)
        return min(lower), clearance
    pairs = tuple(combinations(range(len(points)), 2))
    singles = [float('inf')] * len(points)
    minima = [float('inf')] * len(points)
    constants = [max([1/vi, *(2/(vi+vj) for j,vj in enumerate(speeds) if i!=j)])
                 for i,vi in enumerate(speeds)]
    pair_minima = {pair: float('inf') for pair in pairs}
    for x in samples:
        ds = [distance(p,x) for p in points]
        for i,(d,vi) in enumerate(zip(ds,speeds)):
            singles[i] = min(singles[i], d)
            value = max([d/vi, *((d+ds[j])/(vi+vj) for j,vj in enumerate(speeds) if i!=j)])
            minima[i] = min(minima[i],value)
        for i,j in pairs:
            pair_minima[i,j] = min(pair_minima[i,j], (ds[i]+ds[j])/(speeds[i]+speeds[j]))
    # The 1 cm spatial margin also covers floating-point arithmetic.
    correction = spacing/2 + .01
    clearance = tuple(max(0.,d-correction) for d in singles)
    pair_bounds = {(i,j):max(distance(points[i],points[j])/(speeds[i]+speeds[j]),
                             value-2*correction/(speeds[i]+speeds[j]))
                   for (i,j),value in pair_minima.items()}
    lower = min(max(0., minima[i]-constants[i]*correction, clearance[i]/vi,
                    *(pair_bounds[tuple(sorted((i,j)))] for j in range(len(points)) if i!=j))
                for i,vi in enumerate(speeds))
    return lower, clearance


def fixed_side_bounds(samples, spacing, points, speeds):
    """Per-mobile-source escape bounds for a fixed target, in seconds.

    Each path via x is at least d(start,x)+d(x,target). The two-distance
    sum is 2-Lipschitz, so subtract the full sample spacing and 2 cm.
    The stationary source cannot cross a frontier (infinite bound).
    """
    anchor = speeds.index(0)
    singles = [float('inf')] * len(points)
    sums = [float('inf')] * len(points)
    for x in samples:
        ds = [distance(p, x) for p in points]
        for i, d in enumerate(ds):
            singles[i] = min(singles[i], d)
            if speeds[i]:
                sums[i] = min(sums[i], d + ds[anchor])
    bounds = tuple(max(distance(points[i], points[anchor]),
                       sums[i] - spacing - .02) / v if v else float('inf')
                   for i, v in enumerate(speeds))
    return bounds, tuple(max(0., d-spacing/2-.01) for d in singles)


def fixed_individual_lower(points, speeds, individual, escape, safety_seconds, free_seconds=None):
    """Independently valid lower bounds on each shortest path.

    A globally shorter route either stays inside (loaded optimum) or
    leaves at a frontier (escape bound). This certifies the minimax time,
    not necessarily every non-time-determining individual duration.
    The safety margin is specified in seconds per effective source.
    """
    target = points[speeds.index(0)]
    free_seconds=free_seconds or (0.,)*len(points)
    return tuple(min(t, max(0.,distance(p, target)/v-free, b-margin)) if v else 0.
                 for p, v, t, b, margin, free in zip(points, speeds, individual, escape, safety_seconds, free_seconds))


def source_metadata(raw, now, max_age_days):
    metadata=raw.get('osm3s')
    value=metadata.get('timestamp_osm_base') if isinstance(metadata,dict) else None
    out={'osm_data_timestamp':value if isinstance(value,str) else None,'osm_data_age_hours':None,'osm_data_status':'unknown'}
    if not isinstance(value,str):
        return out
    try:
        stamp=datetime.fromisoformat(value.replace('Z','+00:00'))
        if stamp.tzinfo is None:
            return out
        age=(now-stamp.timestamp())/3600
        if not isfinite(age) or age < -5/60:
            return out
        out['osm_data_age_hours']=round(max(0.,age),0)
        out['osm_data_status']='stale' if age>max_age_days*24 else 'fresh'
    except (ValueError,OverflowError,OSError):
        pass
    return out


def _triple_lower_m(points):
    """Enclosing ball of three Earth-centered chord points, then arc conversion.

    The Euclidean minimum enclosing circle in the triangle plane is a lower
    bound on the radius of any ball centered on Earth's surface. Convert its
    chord radius monotonically to a geodesic radius. Avoid unstable nearly
    right/degenerate triangles; the diameter bound remains exact in that case.
    """
    arcs = sorted(distance(a,b) for a,b in combinations(points,2))
    diameter = arcs[-1] / 2
    a,b,c = (2*R*sin(v/(2*R)) for v in arcs)
    if not a or a*a+b*b <= c*c*(1+1e-12):
        return diameter
    # Stable Heron formula for a triangle with a <= b <= c.
    area4 = sqrt(max(0.,(c+(b+a))*(a-(c-b))*(a+(c-b))*(c+(b-a))))
    if not area4:
        return diameter
    radius = a*b*c/area4
    return max(diameter, 2*R*asin(min(1.,radius/(2*R))) - .01)


def geometric_lower_m(points):
    """Maximum of valid diameter and triangle lower bounds for any n."""
    diameter = max((distance(a, b) / 2 for a, b in combinations(points, 2)), default=0.)
    return max(diameter, max((_triple_lower_m(triple) for triple in combinations(points, 3)), default=0.))


def gps_free_seconds(result,speeds):
    """Maximum uncharged GPS relocation in seconds at the bound speed."""
    radii=(result or {}).get('gps_free_snap_m',(0.,)*len(speeds))
    if len(radii)!=len(speeds): raise ValueError('GPS snap bound source count mismatch')
    return tuple(r/v if v else 0. for r,v in zip(radii,speeds))


def geometric_lower_seconds(points, speeds, result=None):
    """Weighted pairwise triangle inequality, plus enclosing-ball bound.

    A common arrival by T implies d(i,j) <= (v_i+v_j)*T. It also
    implies every source lies within vmax*T of the meeting point. Both
    inequalities are necessary, so the maximum is a safe lower bound.
    """
    speeds = travel_speeds(points, speeds)
    free=gps_free_seconds(result,speeds)
    if 0 in speeds:
        target = points[speeds.index(0)]
        return max(max(0.,distance(p, target) / v-f) for p, v, f in zip(points, speeds, free) if v)
    return max(0.,geometric_lower_m(points)/max(speeds)-max(free),
               max((distance(points[i],points[j])-free[i]*speeds[i]-free[j]*speeds[j])/(speeds[i]+speeds[j])
                   for i,j in combinations(range(len(points)),2)))


def joint_geometric_lower_seconds(points,speeds,radii):
    """Additional global weighted chord-ball lower bound for 2–4 sources.

    For any common meeting point x and normalized nonnegative weights w,
    sum_i w_i |p_i-x|^2 >= sum_{i<j} w_i w_j |p_i-p_j|^2.
    Arrival by T requires |p_i-x| <= v_i*T + r_i (arc distance
    bounds chord distance). Solve the resulting quadratic necessary
    inequality for T. No loaded topology or GPS-root identity assumed.
    Fixed targets already have their exact geometric lower bound.
    """
    points=tuple(points);speeds=tuple(speeds);radii=tuple(radii)
    if len(points)!=len(speeds) or len(points)!=len(radii):
        raise ValueError('Joint geometry dimension mismatch')
    lower=geometric_lower_seconds(points,speeds,{'gps_free_snap_m':radii})
    if len(points)<3 or 0 in speeds:return lower
    # Outward rounding margin on balls, inward margin on chords.
    # Work in squared metres; use the stable positive quadratic root.
    chords={(i,j):max(0.,2*R*sin(distance(points[i],points[j])/(2*R))-.01)**2
            for i,j in combinations(range(len(points)),2)}
    radii=tuple(r+.01 for r in radii)
    for count in range(3,len(points)+1):
        for subset in combinations(range(len(points)),count):
            # Each weighting is independently admissible. Inverse-speed
            # weights help when one participant is much slower.
            for power in (0,1,2):
                raw=tuple((min(speeds[i] for i in subset)/speeds[i])**power for i in subset)
                total=sum(raw);w=tuple(v/total for v in raw)
                variance=sum(w[a]*w[b]*chords[i,j] for a,i in enumerate(subset)
                             for b,j in enumerate(subset) if a<b)
                c=variance-sum(w[a]*radii[i]**2 for a,i in enumerate(subset))
                if c<=0:continue
                a=sum(w[k]*speeds[i]**2 for k,i in enumerate(subset))
                b=sum(w[k]*speeds[i]*radii[i] for k,i in enumerate(subset))
                root=c/(sqrt(b*b+a*c)+b)
                lower=max(lower,max(0.,root-.01/min(speeds)))
    return lower


def select_time_result(exact, points, boundary, tolerance_seconds, speeds):
    """Use a single global time-error budget including optional hysteresis."""
    if exact is None:
        return None
    upper = exact['travel_seconds']
    geometric = geometric_lower_seconds(points,speeds,exact)
    if boundary.get('checked'):
        lower = upper
    elif boundary.get('snap_covered'):
        if 'fixed_lower_seconds' in boundary:
            lower = max(geometric, boundary['fixed_lower_seconds'])
        else:
            lower = max(geometric, min(upper, max(0., boundary['escape_lower_seconds'] - boundary['safety_seconds'])))
    else:
        lower = geometric
    lower = min(upper,lower)
    out = {k:v for k,v in exact.items() if k!='preferred'}
    out.update(optimal_travel_seconds=upper, optimal_distance_m=exact['distance_m'],
               optimal_latitude=exact['latitude'],optimal_longitude=exact['longitude'],
               lower_bound_seconds=lower,held_previous_point=False)
    candidate = exact.get('preferred')
    if (tolerance_seconds>0 and candidate and boundary.get('snap_covered',True)
            and candidate['travel_seconds']-lower<=tolerance_seconds+1e-8):
        out.update(candidate,held_previous_point=True)
    out['optimality_gap_seconds'] = max(0.,out['travel_seconds']-lower)
    out['within_tolerance'] = (out['optimality_gap_seconds']<=tolerance_seconds+1e-8
                               and boundary.get('snap_covered',True))
    return out

