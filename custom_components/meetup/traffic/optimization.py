"""Conditional model witnesses, deliberately separate from nominal ETA.

In hybrid and raster_first, green uses the explicit OSM = free-flow assumption.
Absent vector observations use static OSM costs after all edge tiles are loaded.
Other raster colours do not bound absolute costs. Unknown costs stay at the
static lower bound, never become a finite upper bound. An incumbent is a
feasible route with finite pessimistic costs, not merely a low estimated ETA.
"""
from math import inf, isfinite
import logging,time

from ..logutil import DetailLogger
_LOG=DetailLogger(__name__)
from .matching import Observation
from ..driving import choices, solve_profiles, position_allowed, open_at, car_attachment_choices, strict_gps_choices, target_attachment_choices, blocks_departure_to_endpoint
from ..routing import SnapError, radius_snaps


def known_arc(o):
    # A fully modeled closed arc can still have finite, usable portions.
    return ((o.state in ('vector','vector_fallback','unmonitored','raster_green') and (isfinite(o.hi) or bool(o.closed)))
            or (o.state=='ambiguous' and isfinite(o.hi)))


def traversal_coverage(obs, segments):
    """Distinguish absent data from measured intervals on actual traversals.

    Returns (incomplete observations, unbounded missing costs, bounded
    interval/ambiguous evidence). Attachment support and unused reverse
    directions are deliberately not traversals. A matched vector tile
    with no observation has conditional free-flow cost, not live coverage.
    Evaluated unmonitored roads and matcher-approved vector gap fallback
    are complete for this conditional model, not missing tile evidence.
    """
    incomplete=missing=interval=False
    for j,f,a,b in segments:
        lo,hi=sorted((a,b))
        if hi-lo<=1e-9:continue
        o=obs.get((j,f))
        if o is None or o.state in ('unknown','raster_unknown','raster_needs_vector'):
            incomplete=missing=True
        elif o.state=='partial_vector':
            covered=sum(max(0.,min(hi,r)-max(lo,l)) for l,r in o.covered)
            incomplete=True
            if covered<hi-lo-1e-6:missing=True
        elif o.state in ('ambiguous','raster_estimate'):
            incomplete=interval=True
        elif o.state=='raster_green':
            interval=True
        # unmonitored and vector_fallback are the explicitly evaluated
        # OSM-cost domains of the vector model. A genuinely unknown or
        # partial arc above must still mark the traversal incomplete.
    return incomplete,missing,interval



def interval_estimate_costs(profile,obs,costs,pieces):
    """One mixed ETA model: free flow where absent, bounded rates where known.

    Keep the raw nominal and optimistic models independent for proof.
    A bounded ambiguous/green interval is evaluated at its conservative
    endpoint, exactly as in the existing verified model. Unknown arcs
    remain at OSM cost and are NOT removed from the estimate. Preserve
    directional vector pieces and every known closure. This is not a
    verified upper model: an unknown arc can have arbitrarily larger cost.
    """
    times,rates=costs,pieces
    for key,o in obs.items():
        if o.state not in ('raster_green','ambiguous') or not isfinite(o.hi):continue
        if o.closed:continue  # never override a confirmed closed range
        if times is costs:times,rates=dict(costs),dict(pieces)
        base=profile.base_times[key]
        if o.state=='raster_green' and o.raster_fill:
            rows=pieces.get(key,((0.,1.,base),))
            cuts=sorted({0.,1.,*(x for l,r,_ in rows for x in (l,r)),
                         *(x for l,r in o.raster_fill for x in (l,r))})
            v=tuple((l,r,base/.75 if any(a<=(l+r)/2<=b for a,b in o.raster_fill)
                     else next(rate for a,b,rate in rows if a<=(l+r)/2<=b))
                    for l,r in zip(cuts,cuts[1:]))
        else:
            v=((0.,1.,max(base,o.hi)),)
        total=sum((r-l)*rate for l,r,rate in v)
        if total!=base or any(rate!=base for _,_,rate in v):
            times[key]=total;rates[key]=v
        else:
            times.pop(key,None);rates.pop(key,None)
    return times,rates


def uses_bounded_interval(obs,segments):
    return any(a!=b and (o:=obs.get((j,f))) is not None
               and o.state in ('raster_green','ambiguous') and isfinite(o.hi)
               for j,f,a,b in segments)


def missing_cost_advantage(obs, segments):
    """Actual absent costs; callers must use the mixed interval estimate.

    Observed bounded intervals no longer veto a route containing a
    genuinely missing segment. They must already have been evaluated at
    their conservative rate, rather than at an optimistic endpoint.
    """
    return traversal_coverage(obs,segments)[1]


def speedup_lower_costs(profile,obs,pieces,*,retain_closures=True):
    """Potential faster rates on the current loaded graph.

    A missing segment is free-flow for ETA, but may be faster when an
    absolute observation arrives. Use the modeled speed ceiling for
    unobserved, ambiguous and partial arcs. Fully evaluated vector
    domains retain their actual costs (including defined OSM fallback).
    Green intervals retain their explicit OSM-relative lower endpoint.
    Return only rates different from the reference, with exact pieces.
    """
    floors=profile.speedup_floor_times
    # Copy only the uniform unknown-rate mapping; do not allocate a
    # Python tuple of pieces for every unexplored road on every refresh.
    times=dict(floors);rates={}
    for key,o in obs.items():
        floor=floors.get(key)
        if floor is None:continue
        base=profile.base_times[key]
        if known_arc(o) and o.state!='ambiguous':
            rows=pieces.get(key,((0.,1.,o.lo),))
            if o.closed and key not in pieces:rows=((0.,1.,floor),)
            if not retain_closures:rows=tuple((a,b,floor if v==inf else v) for a,b,v in rows)
        else:continue
        total=sum((b-a)*v for a,b,v in rows)
        if total!=base or any(v!=base for _,_,v in rows):
            times[key]=total
            if len(rows)>1:rates[key]=rows
        else:
            times[key]=base
    return times,rates


def known_open(obs, profile, edge, fraction=None):
    for a in profile.by_edge[edge]:
        o=obs.get((a.edge,a.forward))
        if o is None or not known_arc(o): continue
        if isfinite(o.hi): return True
        end=0.; open_ranges=[]
        for lo,hi in o.closed:
            if lo>end: open_ranges.append((end,lo,1.))
            end=max(end,hi)
        if end<1.: open_ranges.append((end,1.,1.))
        if open_ranges and (fraction is None or open_at(open_ranges,fraction)): return True
    return False


def known_departure_open(obs,arc,fraction):
    """Recovery must admit a complete directed departure to an endpoint.
    An incoming-only or downstream-blocked prefix is insufficient."""
    o=obs.get((arc.edge,arc.forward))
    return bool(o is not None and o.state in ('vector','vector_fallback','unmonitored')
                and known_arc(o) and not any(blocks_departure_to_endpoint(lo,hi,fraction,arc.forward) for lo,hi in o.closed))


def known_snaps(result, profile, obs, sources, *, require_nearest=True):
    if result is None or (require_nearest and result.get('snap_strategy')!='nearest'): return False
    positions=result.get('traffic_snap_positions')
    if positions is not None:
        zero=result.get('car_zero_drive_zone_egress',())
        # No car arc is traversed by an immediate terminal walking leg.
        # Its existing GPS projection need not be open to new vehicles.
        return all(known_open(obs,profile,j,f) for i in sources
                   if not (i<len(zero) and zero[i] and not any(a!=b for _,_,a,b in result['route_paths'][i]))
                   for j,f in positions[i])
    return all(known_open(obs,profile,j) for i in sources for j in result['traffic_snap_edges'][i])


def stop_support(profile, result, obs):
    # A vertex reached from a motorway may be a legal meeting point only
    # because an adjoining local street permits stopping. Verify one such
    # street, not all streets at that junction.
    p=(result['latitude'],result['longitude'])
    options=[(j,f) for j,f,_ in radius_snaps(profile.graph,p,.05) if j in profile.target_edges]
    verified=next((j for j,f in options if known_open(obs,profile,j,f)),None)
    if verified is not None: return verified
    return next((j for j,f in options if any((o:=obs.get((a.edge,a.forward))) is None or o.estimate!=inf or
                (o.closed and not any(lo<f<hi for lo,hi in o.closed)) for a in profile.by_edge[j])),None)


def stop_verified(profile, result, obs, args):
    if 'stationary' in args['modes']: return True
    p=(result['latitude'],result['longitude'])
    return any(j in profile.target_edges and known_open(obs,profile,j,f) for j,f,_ in radius_snaps(profile.graph,p,.05))


def witness(result, args, profile, obs, sources, *, require_nearest=True):
    if not known_snaps(result,profile,obs,sources,require_nearest=require_nearest): return False
    for i in sources:
        for j,f,a,b in result['route_paths'][i]:
            if a==b: continue
            o=obs.get((j,f),Observation(0,0,inf,'unknown'))
            if not known_arc(o) or any(min(max(a,b),hi)>max(min(a,b),lo) for lo,hi in o.closed): return False
    return stop_verified(profile,result,obs,args)


def bounds_and_incumbent(args, profile, obs, costs, pieces, sources, nominal, nominal_bounds, static_reference=None):
    """Solve the verified subgraph for a current incumbent, then a relaxation.

    Unknown traversal arcs are excluded from the upper search WITHOUT
    changing snap or meeting eligibility. Re-solving on each data generation
    revalidates the incumbent even when buffered features conflict. The lower
    search allows all possible snaps when no fixed-snap witness exists.
    """
    proof_started=time.monotonic()
    upper_seconds=lower_seconds=0.
    base_args={**args,'fixed_progress':None,'preferred':None,'preference_extra_seconds':0.}
    green={k:o for k,o in obs.items() if o.state=='raster_green'}
    # A nominal result may use the optimistic endpoint of a green interval.
    # It is not an upper witness unless its actual traversals are exact.
    ambiguity={k:o for k,o in obs.items() if o.state=='ambiguous' and isfinite(o.hi)}
    intervals={**green,**ambiguity}
    uses_interval=nominal is not None and any((j,f) in intervals for i in sources for j,f,a,b in nominal['route_paths'][i] if a!=b)
    optimized=bool(args.get('optimize_car_snaps'))
    upper=nominal if not uses_interval and witness(nominal,args,profile,obs,sources,require_nearest=not optimized) else None
    can_speedup=bool(profile.speedup_floor_times)
    if upper is not None and not can_speedup and not args.get('alternative') and all(isfinite(o.estimate) and o.lo==o.estimate for o in obs.values()):
        _LOG.debug('TRAFFIC proof upper_s=0 lower_s=0 total_s=%.3f reused_nominal=True',time.monotonic()-proof_started)
        return upper,nominal,nominal_bounds,False
    allowed={k for k,o in obs.items() if known_arc(o)}
    snaps_ready=known_snaps(nominal,profile,obs,sources,require_nearest=not optimized)
    if upper is None and allowed and (optimized or snaps_ready) and (optimized or not args.get('alternative')):
        try:
            upper_costs={**costs,**{k:o.hi for k,o in intervals.items()}}
            upper_pieces={k:v for k,v in pieces.items() if k not in intervals}
            # Mixed vector/green arcs must retain measured piecewise rates.
            # A whole-edge average would distort snaps and continuous minima.
            for k,o in green.items():
                if not o.covered: continue
                base=next(a.base_time_s for a in profile.by_edge[k[0]] if a.forward==k[1])
                v=pieces.get(k,((0.,1.,base),))
                cuts=sorted({0.,1.,*(x for lo,hi,_ in v for x in (lo,hi)),*(x for lo,hi in o.raster_fill for x in (lo,hi))})
                upper_pieces[k]=tuple((lo,hi,base/.75 if any(l<=(lo+hi)/2<=h for l,h in o.raster_fill)
                    else next(rate for l,h,rate in v if l<=(lo+hi)/2<=h)) for lo,hi in zip(cuts,cuts[1:]))
            upper_started=time.monotonic()
            upper_args={**base_args,'index':None,'reverse_potential_index':args.get('index')}
            if optimized:
                radii=args.get('snap_radii') or (args['max_snap'],)*len(args['points'])
                anchor=args['modes'].index('stationary') if 'stationary' in args['modes'] else None
                eligibility=position_allowed(profile,upper_costs,upper_pieces)
                upper_args['snap_options']={}
                for i in sources:
                    if anchor is not None and args['points'][i]==args['points'][anchor]: continue
                    for target,slot in [(False,i)]+([(True,anchor)] if anchor is not None else []):
                        mixed=(args.get('car_start_walk') or (True,)*len(args['points']))[i]
                        if target or mixed:
                            if target:
                                options=target_attachment_choices(profile,args['points'][slot],radii[slot],position_filter=eligibility,hint=(args.get('snap_hints') or {}).get((i,target)),zone_walking_graph=args.get('zone_walking_graph'),zone_approach_cache=args.get('zone_approach_cache'),cancel=args.get('cancel'))
                            else:
                                options=car_attachment_choices(profile,args['points'][slot],radii[slot],position_filter=eligibility,hint=(args.get('snap_hints') or {}).get((i,target)))
                        else:
                            if i in (args.get('strict_start_overrides') or {}):
                                options=[args['strict_start_overrides'][i]]
                            else: options,_=strict_gps_choices(profile,args['points'][slot],radii[slot],
                                comparison_radius=(args.get('strict_comparison_radii') or radii)[slot])
                        if not target and not mixed and anchor is not None and args.get('optimize_zone_target') and args.get('zone_walking_graph') is not None:
                            # Keep the actual strict GPS root for zero-drive
                            # egress. Positive traversals still need known arcs
                            # and the final witness must validate their snaps.
                            upper_args['snap_options'][i,target]=options
                        else:
                            upper_args['snap_options'][i,target]=[v for v in options if known_open(obs,profile,v[0],v[1])]
            candidate,_=solve_profiles(**upper_args,car_times=upper_costs,car_pieces=upper_pieces,
                                       traffic_sources=sources,allowed_arcs=allowed,verified_stop_edges={j for j in profile.target_edges if known_open(obs,profile,j)},
                                       verified_stop_filter=lambda j,f:known_open(obs,profile,j,f))
            upper_seconds=time.monotonic()-upper_started
            if witness(candidate,args,profile,obs,sources,require_nearest=not optimized): upper=candidate
        except SnapError:
            pass
    # In the optimized attachment model, a verified upper witness with
    # unchanged snaps and no closures can use the exact static local
    # minimum as a lower bound. Keep its original geographic proof metadata.
    # The caller supplies this reference only for a vector-only snapshot.
    # Check before constructing the relaxation or running its Dijkstra.
    if static_reference is not None and not can_speedup and optimized and upper is not None and not args.get('alternative'):
        initial,initial_bounds,tolerance=static_reference
        if (initial is not None and not any(o.closed or o.estimate==inf or o.state.startswith('raster') for o in obs.values())
                and upper.get('traffic_snap_edges')==initial.get('traffic_snap_edges')
                and upper.get('traffic_snap_positions')==initial.get('traffic_snap_positions')
                and initial['travel_seconds']-1e-8<=upper['travel_seconds']<=initial['travel_seconds']+tolerance):
            _LOG.debug('TRAFFIC proof upper_s=%.3f lower_s=0 total_s=%.3f static_shortcut=True',upper_seconds,time.monotonic()-proof_started)
            return upper,initial,initial_bounds,False
    # In the optimized fixed-radius model the attachment domain is already
    # exhaustive. Keep unambiguous, fully observed vector closures in the
    # frozen lower model. Unknown or partially matched closures stay open.
    # Legacy nearest-snap recovery still needs its separate relaxation.
    # Base time is keyed by direction (direction-specific maxspeed).
    base_times=profile.base_times
    lower_costs={k:max(base_times[k],o.lo) for k,o in obs.items() if isfinite(o.lo) and o.lo>base_times[k]}
    lower_pieces={}
    for k,v in pieces.items():
        if k not in lower_costs: continue
        if obs[k].closed:
            # Reopen only the blocked portion in the optimistic model;
            # retain the actual finite piecewise costs, never their average.
            lower_pieces[k]=tuple((lo,hi,base_times[k] if rate==inf else rate) for lo,hi,rate in v)
        elif costs.get(k)==lower_costs[k]: lower_pieces[k]=v
    if optimized:
        for k,o in obs.items():
            if o.state in ('vector','vector_fallback') and o.closed and known_arc(o) and k in pieces:
                rows=tuple((lo,hi,max(base_times[k],rate)) for lo,hi,rate in pieces[k])
                lower_costs[k]=sum((hi-lo)*rate for lo,hi,rate in rows)
                lower_pieces[k]=rows
    if can_speedup:
        faster,fast_pieces=speedup_lower_costs(profile,obs,pieces,retain_closures=optimized)
        for k in faster:lower_pieces.pop(k,None)
        lower_costs.update(faster);lower_pieces.update(fast_pieces)
    closed={j for (j,f),v in costs.items() if v==inf}
    raster=any(o.state.startswith('raster') for o in obs.values())
    snap_options={}; relaxed=False
    anchor=args['modes'].index('stationary') if 'stationary' in args['modes'] else None
    for i in sources:
        if anchor is not None and args['points'][i]==args['points'][anchor]: continue
        for target,p in [(False,args['points'][i])]+([(True,args['points'][anchor])] if anchor is not None else []):
            eligible=position_allowed(profile,costs,pieces) if closed else None
            radius=(args.get('snap_radii') or (args['max_snap'],)*len(args['points']))[anchor if target else i]
            if optimized:
                if not target and not (args.get('car_start_walk') or (True,)*len(args['points']))[i]:
                    if i in (args.get('strict_start_overrides') or {}):snap_options[i,target]=[args['strict_start_overrides'][i]]
                    else:snap_options[i,target],_=strict_gps_choices(profile,p,radius,
                        comparison_radius=(args.get('strict_comparison_radii') or (radius,)*len(args['points']))[i])
                    continue
                # An optimistic superset of the same modeled attachment domain.
                # Preserve closure boundaries even when reopening the road.
                options=dict(position_filter=position_allowed(profile,lower_costs,lower_pieces) if lower_pieces else None,
                    extra_fractions=getattr(eligible,'boundaries',None),hint=(args.get('snap_hints') or {}).get((i,target)))
                if target:
                    snap_options[i,target]=target_attachment_choices(profile,p,radius,**options,zone_walking_graph=args.get('zone_walking_graph'),zone_approach_cache=args.get('zone_approach_cache'),cancel=args.get('cancel'))
                else:
                    snap_options[i,target]=car_attachment_choices(profile,p,radius,**options)
                continue
            try: current=choices(profile,p,radius,target=target,position_filter=eligible,endpoint_edges=closed)
            except ValueError: current=[]
            # A verified nearest path guarantees that unknown later closures
            # cannot trigger disconnected-snap recovery in this fixed graph.
            if upper is not None and current and known_open(obs,profile,current[0][0],current[0][1]) and not args.get('alternative'):
                # The lower model retains the same known closures below,
                # hence the normal nearest policy selects this same snap.
                continue
            relaxed=True
            snap_options[i,target]=choices(profile,p,args['max_snap'],True,target=target,endpoint_edges=profile.by_edge,extra_fractions=getattr(eligible,"boundaries",None))
    if upper is not None and not relaxed and not optimized:
        # The known open nearest snaps have a feasible verified route; known
        # closures may therefore constrain the lower traversal domain too.
        lower_costs.update({k:inf for k,v in costs.items() if v==inf})
        for k,v in pieces.items():
            if costs.get(k)==inf:
                # If ambiguity lowered all finite costs to base, keep that
                # lower estimate while retaining the confirmed closed range.
                lower_pieces[k]=tuple((lo,hi,inf if rate==inf else min(rate,base_times[k])) for lo,hi,rate in v)
    if optimized and upper is None:
        relaxed=True
    if not can_speedup and not optimized and not relaxed and not closed and not raster and nominal is not None and not args.get('alternative'):
        low,low_bounds=nominal,nominal_bounds
    else:
        if upper is None: base_args['alternative']=True
        try:
            lower_started=time.monotonic()
            low,low_bounds=solve_profiles(**{**base_args,'optimistic_boundary':True,'capture_route':False},
                                          car_times=lower_costs,car_pieces=lower_pieces,traffic_sources=sources,snap_options=snap_options)
            lower_seconds=time.monotonic()-lower_started
        except SnapError:
            low,low_bounds=None,{'skip_reason':'traffic_relaxed_snap_failed'}
    # The frozen matching certificate can become weaker after an OSM
    # expansion (e.g. a newly discovered parallel road makes a match
    # ambiguous). When ALL snaps were relaxed, divide the conditional
    # lower bound by the largest optimistic/base piece-rate ratio. This
    # is also a lower bound for the static relaxation, without another
    # Dijkstra; hence it survives arbitrary decreases to static costs.
    # Never use this scaling with a restricted snap domain or closures.
    if not can_speedup and upper is None and low is not None and 'source_bounds' in low_bounds and not any(v==inf for v in lower_costs.values()):
        factor=max(1.,max((rate/base_times[k] for k,v in lower_pieces.items() for _,_,rate in v),default=1.),
                   max((v/base_times[k] for k,v in lower_costs.items() if k not in lower_pieces),default=1.))
        low_bounds={**low_bounds,'rematch_static_scale':factor}
    _LOG.debug('TRAFFIC proof upper_s=%.3f lower_s=%.3f total_s=%.3f reused_nominal=False',upper_seconds,lower_seconds,time.monotonic()-proof_started)
    return upper,low,low_bounds,relaxed
