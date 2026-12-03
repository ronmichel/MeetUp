from ..cancellation import check_cancelled
"""Bounded path-directed traffic loading; no provider calls inside the solver."""
from dataclasses import dataclass, field
from math import inf,cos,radians
from collections import defaultdict
import logging,time
from functools import partial
from ..driving import solve_profiles, CostOverlay, open_gps_recovery_choice, position_allowed, blocks_departure_to_endpoint
from ..routing import SnapError
from ..bounds import geometric_lower_seconds
from ..tile_grid import xyz_bbox
from .optimization import (bounds_and_incumbent, stop_support, witness, known_arc, known_open,
                           known_departure_open, traversal_coverage, missing_cost_advantage,
                           interval_estimate_costs, uses_bounded_interval)

from ..logutil import DetailLogger, run_debug
_LOG=logging.getLogger(__name__)
_DETAIL=DetailLogger(__name__)

@dataclass
class Run:
    deadline: float
    requests: int=0
    iterations: int=0
    max_requests: int=20
    max_iterations: int=6
    max_snapshot_bytes: int=128*1024*1024
    snapshot: dict=field(default_factory=dict)
    initialized: bool=False
    used_expiries: tuple=()
    remaining: float | None=None
    attempted_tiles: set=field(default_factory=set)
    # Frozen once the first network batch is authorized, not per graph generation.
    hybrid_primary_tiles: frozenset | None=None
    traffic_started: bool=False
    witness_items: tuple=()
    witness_errors: dict=field(default_factory=dict)

    @classmethod
    def start(cls,clock=None): return cls(inf if clock is None else clock()+15.)

    def pin(self,client,settings):
        if self.initialized: return
        client.purge()
        now=client.clock()
        self.snapshot={k:v.limited(settings.get('traffic_ttl',300)) for k,v in client.cache.items()}
        self.snapshot={k:v for k,v in self.snapshot.items() if v.expires>now}
        self.initialized=True

    @classmethod
    def for_refresh(cls,client,settings):
        # Snapshot traffic before the first awaited map operation. The traffic
        # work budget itself starts only once the traffic solver is invoked.
        run=cls(inf);run.pin(client,settings);return run


def needed(profile,matcher,result,sources,obs=None):
    """Both used road portions and full snap edges (closure eligibility)."""
    tiles=set(); keys=set()
    if result:
        for i in sources:
            for j,forward,start,end in result['route_paths'][i]:
                if start!=end:
                    keys.add((j,forward));tiles.update(matcher.edge_tiles(j))
            for j in result.get('traffic_snap_edges',[[]]*len(result['route_paths']))[i]:
                tiles.update(matcher.edge_tiles(j))
                keys.update((a.edge,a.forward) for a in profile.by_edge[j])
        if obs is not None and result.get('meeting_candidate_model')=='shared_local_road_segments':
            stop=stop_support(profile,result,obs)
            if stop is not None:
                tiles.update(matcher.edge_tiles(stop))
                keys.update((a.edge,a.forward) for a in profile.by_edge[stop])
    return tiles,keys


async def prefetch_witness(client,settings,run,items,allow_network):
    """Refresh only former certified evidence, before the first model use.

    Missing tiles take priority. Near-expiry replacements are optional and
    keep the old *fresh at pin* version on failure. All requests use the
    same account, quota, deadline and snapshot byte limits as lazy loading.
    """
    if not items or not allow_network() or client.disabled or run.remaining<=0.:
        return 0,0.
    now=client.clock()
    ttl=min(float(settings.get('traffic_ttl',300)),float(getattr(client,'lifetimes',{}).get('vector',settings.get('traffic_ttl',300))))
    window=min(20.,max(0.,ttl*.35))
    cutoff=now+window
    missing=[k for k in items if k not in run.snapshot]
    # Only coalesce when something actually expired/disappeared. Do not
    # continually renew still-fresh evidence on movement-only calculations.
    if not missing: return 0,0.
    early=[k for k in items if k in run.snapshot and run.snapshot[k].expires<=cutoff
           and (run.snapshot[k].received is None or now-run.snapshot[k].received>=window)]
    pending=list(dict.fromkeys(missing+early))
    pending=[k for k in pending if k not in run.attempted_tiles]
    capacity=max(0,run.max_requests-run.requests)
    # Former evidence is only a hint. Reserve some of the request budget
    # for newly relevant routes, and bound optional early renewals.
    reserve=min(4,capacity//4)
    mandatory=[k for k in pending if k in missing][:capacity-reserve]
    optional=[k for k in pending if k not in missing][:min(8,max(0,capacity-reserve-len(mandatory)))]
    pending=mandatory+optional
    if not pending or run.iterations>=run.max_iterations: return 0,0.
    run.iterations+=1
    count=0;spent_total=0.
    terminal={'auth_disabled','http_401','http_403','ledger_error','time_limit'}
    nonrequests={'cache_hit','budget_exhausted','auth_disabled','backoff','time_limit','ledger_error','cache_only'}
    missing_count=sum(k in missing for k in pending)
    groups=[pending[i:min(i+3,missing_count)] for i in range(0,missing_count,3)]
    groups.extend(pending[i:i+3] for i in range(missing_count,len(pending),3))
    for group in groups:
        if run.remaining<=0. or client.disabled or not allow_network(): break
        optional_group=all(k not in missing for k in group)
        # Leave a little network time for new paths discovered by the solver.
        if optional_group and run.remaining<=3.: break
        available=run.remaining-(3. if optional_group else 0.)
        batched=hasattr(client,'fetch_batch') and len(group)>1 and available>=6.
        if batched:
            rows=await client.fetch_batch(group,settings,remaining=available,
                                          allow_network=allow_network,refresh_before=cutoff)
        else:
            rows=[]
            for kind,tile in group:
                available=run.remaining-(3. if optional_group else 0.)
                if available<=0. or not allow_network(): break
                metrics={};started=client.clock()
                entry,status=await client.fetch(kind,tile,settings,deadline=started+available,
                                                metrics=metrics,refresh_before=cutoff,allow_network=allow_network)
                spent=metrics.get('network_seconds',max(0.,client.clock()-started))
                rows.append((kind,tile,entry,status,spent))
                # Account sequential time immediately for following requests.
                run.remaining=max(0.,run.remaining-spent)
                if status in terminal: break
        stop=False
        for kind,tile,entry,status,spent in rows:
            key=(kind,tile);old=run.snapshot.get(key)
            run.attempted_tiles.add(key)
            if batched: run.remaining=max(0.,run.remaining-spent)
            spent_total+=spent
            if status not in nonrequests: run.requests+=1
            if status in terminal: stop=True
            if status=='time_limit' and not optional_group: run.remaining=0.
            if entry is None:
                if key in missing or status in terminal-{'time_limit'}:
                    run.witness_errors.setdefault(key,status)
                continue
            if old is not None and entry.expires<=old.expires: continue
            size=sum(v.size_bytes for v in run.snapshot.values())-(old.size_bytes if old else 0)+entry.size_bytes
            if size>run.max_snapshot_bytes: continue
            run.snapshot[key]=entry;count+=1
        if stop: break
    return count,spent_total


async def route(client,settings,run,matcher,execute,solve_kwargs,initial,initial_bounds,sources,*,cache_only=False,full_snap_coverage=False,allow_network=lambda:True,before_fetch=None,prefer_missing_nominal=False,previous_witness=(),gps_accuracy=None,zone_recovery_radius=None):
    """Return nominal snapshot and separate model-coverage diagnostics.

    No live-world certificate: geometric map matching, absent probe coverage,
    raster ambiguity and asynchronous tile snapshots cannot justify one.
    Unmonitored roads and absent fractions of fully fetched vector edges
    use OSM fallback in both nominal and bounded models.
    """
    cancel=solve_kwargs.get('cancel')
    check_cancelled(cancel)
    profile=matcher.profile;result=initial;bounds=initial_bounds
    strategy=settings.get('traffic_strategy','hybrid');green_intervals=strategy in ('hybrid','raster_first');blocked=None
    _DETAIL.debug('TRAFFIC strategy=%s optimized_car_snaps=%s',strategy,bool(solve_kwargs.get('optimize_car_snaps')))
    obs={};pieces={};counts={};features=0;used_tiles=set();expiry=None
    # Bounds of the actual graph, including ways overhanging map tiles.
    box=await execute(lambda:profile.graph.bbox)
    if box is not None:
        south,west,north,east=box
        margin=max(.0005,4*360/((1<<matcher.zoom)*256),35/(111195*max(.01,cos(radians(max(abs(south),abs(north))))))) if green_intervals else .0005
        def relevant(tile):
            if tile[0]!=matcher.zoom or not (0<=tile[1]<(1<<tile[0]) and 0<=tile[2]<(1<<tile[0])): return False
            s,w,n,e=xyz_bbox(*tile)
            return s<=north+margin and n>=south-margin and w<=east+margin and e>=west-margin
    else:
        def relevant(tile): return False
    vector_tiles={};raster_tiles={}; last_signature=None; overlay_memo={}
    previous_overlay=None
    can_speedup=await execute(lambda:bool(profile.speedup_floor_times))
    active_kwargs=solve_kwargs
    blocked_start=None;blocked_confirmed=False;blocked_target_m=None
    attempted=run.attempted_tiles; snap_changed=False; lower=None
    incumbent=optimistic=None; optimistic_bounds={}; relaxed=True; local_gap=None
    tolerance=settings.get('optimization_tolerance',10)
    initial_progress=dict(solve_kwargs.get('fixed_progress') or {})
    def restore_progress():
        if solve_kwargs.get('fixed_progress') is not None:
            solve_kwargs['fixed_progress'].clear();solve_kwargs['fixed_progress'].update(initial_progress)
    # Record per-tile route relevance for the optional raster allocation.
    # Never treat raster estimates as certified speed/closure observations.
    # Pin a consistent set of tile versions for this HA refresh. An expired
    # version is never replaced mid-calculation, even across OSM expansions.
    # A new Run starts with only fresh tiles; the shared cache can purge normally.
    run.pin(client,settings)
    if run.remaining is None:
        run.remaining=15. if run.deadline==inf else max(0.,run.deadline-client.clock())
    run.deadline=client.clock()+run.remaining
    proof_pending=False
    proof_deferred=0
    matching_s=nominal_s=proof_s=0.
    network_s=0.
    prefetched=0
    needed_for_failure=set()
    if not run.traffic_started:
        run.traffic_started=True
        if not cache_only and full_snap_coverage and strategy!='raster':
            prefetched,network_s=await prefetch_witness(client,settings,run,
                tuple(k for k in previous_witness if k[0]=='vector' and relevant(k[1])),allow_network)
            if prefetched:
                run_debug(_LOG,'TRAFFIC witness prefetch refreshed=%d network_budget_s=%.3f',prefetched,network_s)
    async def prove():
        nonlocal incumbent,optimistic,optimistic_bounds,relaxed,local_gap,proof_pending,proof_s
        started=time.monotonic()
        if blocked_confirmed and result is None:
            # The exact start has no finite car departure and no admissible
            # terminal foot leg in the tested domain. Both frozen bounds
            # retain this confirmed closure; avoid redundant target solves.
            incumbent=optimistic=None;optimistic_bounds={'skip_reason':'traffic_strict_start_blocked'}
            relaxed=True;local_gap=None;proof_pending=False
            return
        if obs or can_speedup:
            incumbent,optimistic,optimistic_bounds,relaxed=await execute(bounds_and_incumbent,active_kwargs,profile,obs,costs,pieces,sources,result,bounds,
                (initial,initial_bounds,tolerance) if not raster_tiles and active_kwargs is solve_kwargs else None)
            if active_kwargs is not solve_kwargs: relaxed=True
            if (not can_speedup and active_kwargs is solve_kwargs and incumbent is not None and initial is not None and not solve_kwargs.get('alternative')
                    and (not solve_kwargs.get('optimize_car_snaps') or not any(o.closed or o.estimate==inf for o in obs.values()))
                    and incumbent.get('traffic_snap_edges')==initial.get('traffic_snap_edges')
                    and incumbent.get('traffic_snap_positions')==initial.get('traffic_snap_positions')
                    and incumbent['travel_seconds']<=initial['travel_seconds']+tolerance
                    and incumbent['travel_seconds']>=initial['travel_seconds']-1e-8
                    and not relaxed and not raster_tiles):
                optimistic,optimistic_bounds,relaxed=initial,initial_bounds,False
                _DETAIL.debug('TRAFFIC static shortcut: verified incumbent reaches static lower bound within tolerance')
            local_gap=(max(0.,incumbent['travel_seconds']-optimistic['travel_seconds']) if incumbent is not None and optimistic is not None and optimistic['travel_seconds']<=incumbent['travel_seconds']+1e-8 else None)
        else:
            incumbent=optimistic=None;optimistic_bounds={};relaxed=True;local_gap=None
        proof_s+=time.monotonic()-started
        proof_pending=False

    while True:
        check_cancelled(cancel)
        gate_preapproved=False
        fresh=run.snapshot
        vector_tiles={tile:v for (kind,tile),v in fresh.items() if kind=='vector' and strategy!='raster' and relevant(tile)}
        raster_tiles={tile:v for (kind,tile),v in fresh.items() if kind=='raster' and strategy!='vector' and (green_intervals or tile not in vector_tiles) and relevant(tile)}
        signature=tuple(sorted((k,t,v.expires,v.token) for k,ts in [('vector',vector_tiles),('raster',raster_tiles)] for t,v in ts.items()))
        if signature!=last_signature:
            matched_at=time.monotonic()
            obs,pieces,counts,features=await execute(partial(matcher.observations,memo=overlay_memo,green_only=green_intervals,cancel=cancel),vector_tiles,raster_tiles)
            last_signature=signature
            costs,pieces=await execute(matcher.cost_overlay,obs,pieces)
            matching_s+=time.monotonic()-matched_at
            solve_started=time.monotonic()
            same_overlay=(previous_overlay is not None and
                          previous_overlay.times==costs and previous_overlay.pieces==pieces)
            if same_overlay:
                # A new tile can change the proof without changing any nominal
                # traversal or snap cost. Keep the exact nominal solution and
                # its progress, but revalidate both bounds below.
                _DETAIL.debug('TRAFFIC reuse unchanged nominal cost model')
            elif costs:
                active_kwargs=solve_kwargs
                blocked_start=None;blocked_confirmed=False;blocked_target_m=None
                try:
                    if solve_kwargs.get('fixed_progress') is not None: solve_kwargs['fixed_progress'].clear()
                    overlay=await execute(CostOverlay,profile,costs,pieces)
                    previous_overlay=overlay
                    result,bounds=await execute(partial(solve_profiles,**solve_kwargs,overlay=overlay,traffic_sources=sources))
                    # Only a fully observed blocked strict start can motivate
                    # an alternate GPS hypothesis. Prefer the actual start's
                    # pedestrian egress (already attempted in solve_profiles).
                    blocked_start=bounds.get('traffic_blocked_start')
                    blocked_target_m=bounds.get('traffic_blocked_start_target_m')
                    if result is None and blocked_start is not None:
                        i,j,f,d=blocked_start
                        departures=bounds.get('traffic_blocked_start_departures',())
                        blocked_confirmed=bool(departures) and all((o:=obs.get((edge,forward))) is not None and known_arc(o)
                            and o.state in ('vector','vector_fallback') and any(blocks_departure_to_endpoint(lo,hi,t,forward) for lo,hi in o.closed)
                            for edge,forward,t in departures)
                        # Before hypothesizing a different vehicle location,
                        # try the existing projection as a walking terminal
                        # in the configured extended zone domain. The blocked
                        # solver branch does not enumerate other target snaps.
                        if blocked_confirmed and solve_kwargs.get('optimize_zone_target') and zone_recovery_radius is not None:
                            anchor=solve_kwargs['modes'].index('stationary')
                            rr=list(solve_kwargs.get('snap_radii') or (solve_kwargs['max_snap'],)*len(solve_kwargs['points']))
                            coverage=solve_kwargs.get('coverage')
                            if rr[anchor]<zone_recovery_radius and bounds.get('traffic_blocked_start_egress_lower_m',blocked_target_m)<=zone_recovery_radius and (
                                    coverage is None or coverage.clearance(solve_kwargs['points'][anchor])>zone_recovery_radius+2.):
                                rr[anchor]=zone_recovery_radius
                                candidate_args={**solve_kwargs,'snap_radii':tuple(rr)}
                                try:
                                    candidate,cb=await execute(partial(solve_profiles,**candidate_args,overlay=overlay,traffic_sources=sources))
                                except SnapError:
                                    candidate=None
                                if candidate is not None:
                                    active_kwargs=candidate_args;result,bounds=candidate,cb
                        if result is None and blocked_confirmed and full_snap_coverage and gps_accuracy is not None:
                            acc=gps_accuracy[i]
                            radii=list(solve_kwargs.get('snap_radii') or (solve_kwargs['max_snap'],)*len(gps_accuracy))
                            # Never move a reported vehicle further than its
                            # reported uncertainty. Normal snap remains fixed.
                            radius=min(float(settings.get('car_gps_recovery_m',500)),float(acc or 0.))
                            coverage=solve_kwargs.get('coverage')
                            if coverage is not None:
                                radius=min(radius,max(0.,coverage.clearance(solve_kwargs['points'][i])-2.01))
                            if radius>d:
                                pf=position_allowed(profile,costs,pieces)
                                alternate=await execute(open_gps_recovery_choice,profile,solve_kwargs['points'][i],radius,pf,
                                                        lambda e,t:known_open(obs,profile,e,t),lambda a,t:known_departure_open(obs,a,t))
                                if alternate is not None:
                                    radii[i]=max(radii[i],radius)
                                    candidate_args={**solve_kwargs,'snap_radii':tuple(radii),'strict_start_overrides':{i:alternate}}
                                    try:
                                        candidate,cb=await execute(partial(solve_profiles,**candidate_args,overlay=overlay,traffic_sources=sources))
                                    except SnapError:
                                        candidate=None
                                    if candidate is not None:
                                        active_kwargs=candidate_args;result,bounds=candidate,cb
                                        _DETAIL.debug('TRAFFIC GPS recovery source=%d original_m=%.1f alternative_m=%.1f accuracy_m=%.1f (conditional hypothesis)',i+1,d,alternate[2],acc)
                    if result is None and full_snap_coverage and not solve_kwargs.get('optimize_car_snaps'):
                        # Legacy nearest-snap model only. The optimized car
                        # model already compares its legal attachments; this
                        # retry would silently enable pedestrian multi-snaps.
                        result,bounds=await execute(partial(solve_profiles,**{**solve_kwargs,'alternative':True},overlay=overlay,traffic_sources=sources))
                except SnapError:
                    result=None;bounds={'skip_reason':'traffic_snap_failed'}
            else:
                previous_overlay=None
                active_kwargs=solve_kwargs;blocked_start=None;blocked_confirmed=False;blocked_target_m=None
                result,bounds=initial,initial_bounds;restore_progress()
            nominal_elapsed=time.monotonic()-solve_started
            proof_started=time.monotonic()
            nominal_s+=nominal_elapsed
            # This is a scheduling shortcut, not a proof. On a warm refresh
            # with a known previous route, request missing nominal-path
            # tiles first. Never skip the final proof for the pinned data.
            defer=False
            if (vector_tiles and not raster_tiles and obs and result is not None
                    and not cache_only
                    and allow_network() and not client.disabled and run.requests<run.max_requests
                    and run.iterations<run.max_iterations and run.remaining>0.):
                nominal_tiles,_=await execute(needed,profile,matcher,result,sources,obs)
                missing_nominal=nominal_tiles-set(vector_tiles)
                defer=bool(missing_nominal) and all(relevant(t) and ('vector',t) not in attempted for t in missing_nominal)
                # Do not prioritize downloads over map expansion. If the
                # nominal gate rejects, fall back to the regular proof.
                if defer and before_fetch is not None:
                    defer=await before_fetch(result,{**bounds,'traffic_gate_speculative':True,
                        'traffic_gate_recovery':active_kwargs is not solve_kwargs},obs,raster_tiles)
                    gate_preapproved=defer
            if defer:
                incumbent=optimistic=None;optimistic_bounds={};relaxed=True;local_gap=None
                proof_pending=True;proof_deferred+=1
                _DETAIL.debug('TRAFFIC proof deferred: missing nominal tiles=%d',len(missing_nominal))
            else:
                await prove()
            elapsed=time.monotonic()-solve_started
            if elapsed>=2.:
                run_debug(_LOG,"TRAFFIC solve elapsed=%.3fs nominal_s=%.3f proof_s=%.3f costs=%d",elapsed,nominal_elapsed,time.monotonic()-proof_started,len(costs))
            else:
                _DETAIL.debug("TRAFFIC solve elapsed=%.3fs costs=%d",elapsed,len(costs))
        # A pinned tile stays valid for this search, irrespective of wall-clock TTL.
        # The shared HTTP cache still purges it; the next Run cannot pin it.
        if result is None and incumbent is None and optimistic is None:
            blocked='traffic_no_route';break
        if local_gap is not None and local_gap<=tolerance+1e-8:
            _DETAIL.debug('TRAFFIC model stop incumbent=%.3f lower=%.3f gap=%.3f',incumbent['travel_seconds'],optimistic['travel_seconds'],local_gap)
            break
        # The lower witness directs further information acquisition. Keep
        # the independently verified upper witness for publication.
        query_result=optimistic if optimistic is not None and (can_speedup or incumbent is not None or result is None) else result or incumbent
        tiles,keys=await execute(needed,profile,matcher,query_result,sources,obs)
        used_tiles=tiles
        needed_for_failure=set(tiles)
        available=set(vector_tiles)|set(raster_tiles)
        # Both interval modes batch mandatory unknowns and refine green
        # uncertainty one tile at a time. Hybrid gives primary tiles priority.
        importance=defaultdict(float);raster_width=defaultdict(float)
        for i in sources:
            for j,forward,start,end in query_result['route_paths'][i]:
                o=obs.get((j,forward));relative=o.relative_interval if o else None
                for tile in matcher.edge_tiles(j):
                    importance[tile]=max(importance[tile],query_result['individual_seconds'][i])
                    # Legacy raster spread is scheduling-only; green_intervals
                    # supplies conditional finite upper costs separately.
                    if relative and start!=end: raster_width[tile]+=(relative[1]-relative[0])*abs(end-start)
        missing=sorted(tiles-available,key=lambda t:(-importance[t],t))
        halo_fetch=set()
        if green_intervals and not missing:
            # Mandatory unknowns may be batched. Green-only refinement is
            # incremental; a noncritical green arc need not be refined at all.
            candidates_to_refine=tiles&set(raster_tiles)-set(vector_tiles)
            if incumbent is not None:
                upper_tiles,_=await execute(needed,profile,matcher,incumbent,sources,obs)
                candidates_to_refine|=upper_tiles&set(raster_tiles)-set(vector_tiles)
                # Prioritize interval uncertainty on the upper witness too.
                for i in sources:
                    for j,f,a,b in incumbent['route_paths'][i]:
                        o=obs.get((j,f))
                        if o is None or o.state!='raster_green' or a==b: continue
                        for t in matcher.edge_tiles(j)&set(raster_tiles):
                            importance[t]=max(importance[t],incumbent['individual_seconds'][i])
                            raster_width[t]+=(o.hi-o.lo)*abs(b-a)
            # Unknown/non-green raster along a candidate may prevent an upper
            # witness; do not use its colour as a penalty or closure.
            unknown_tiles=set();halo_tiles=set()
            for j,f in keys:
                o=obs.get((j,f))
                if o is None or o.state in ('raster_needs_vector','raster_unknown','ambiguous','partial_vector'):
                    # A green corridor truncated solely by absent neighbour
                    # pixels can be completed with raster evidence first.
                    halo=set(o.raster_halo) if o else set()
                    pending={t for t in halo if ('raster',t) not in attempted and relevant(t)}
                    if halo and pending==halo:
                        halo_tiles.update(pending)
                        for t in pending: importance[t]=max(importance[t],max((importance[v] for v in matcher.edge_tiles(j)),default=0.))
                    else:
                        unknown_tiles.update(matcher.edge_tiles(j)&candidates_to_refine)
            order=lambda t:(-importance[t],-raster_width[t],t)
            mandatory=sorted((t for t in unknown_tiles if ('vector',t) not in attempted),key=order)
            if mandatory:
                # All unknown/non-green candidate tiles are obligatory for a
                # finite witness on this path. Respect the usual global caps.
                missing=mandatory
            elif halo_tiles:
                halo_fetch=halo_tiles
                missing=sorted(halo_fetch,key=order)
            else:
                # Green interval uncertainty alone: one tile, then re-solve.
                missing=sorted((t for t in candidates_to_refine if ('vector',t) not in attempted),key=order)[:1]
            if missing:
                _DETAIL.debug('TRAFFIC green refinement tiles=%s gap=%s unknown=%d halo=%d',missing,local_gap,len(mandatory),len(halo_fetch))
        if not missing:
            _DETAIL.debug('TRAFFIC refinement stopped: no additional usable tiles/formats; local_gap=%s uncertain_states=%s',
                       local_gap,sorted({obs[k].state if k in obs else 'unknown' for k in keys if k not in obs or not known_arc(obs[k])}))
            break
        # An earlier graph generation may already have attempted these tiles.
        missing=[t for t in missing if any((k,t) not in attempted for k in (('raster',) if t in halo_fetch else ('vector',) if strategy=='vector' or t in raster_tiles else ('raster',) if strategy=='raster' else ('vector','raster')))]
        if not missing: break
        terminal_witness=next((status for status in run.witness_errors.values()
                              if status in ('auth_disabled','http_401','http_403','ledger_error')),None)
        if terminal_witness:
            blocked=terminal_witness;break
        if cache_only or not allow_network(): blocked='cache_only';break
        gate_candidate=optimistic if optimistic is not None else query_result
        gate_bounds=({**optimistic_bounds,'traffic_optimistic_model':not relaxed or optimistic_bounds.get('optimistic_boundary',False),
                      'traffic_relaxed_snap_domain':relaxed} if gate_candidate is optimistic else bounds)
        gate_bounds={**gate_bounds,'traffic_gate_recovery':active_kwargs is not solve_kwargs}
        if before_fetch is not None and not gate_preapproved and not await before_fetch(gate_candidate,gate_bounds,obs,raster_tiles):
            blocked='osm_first';break
        if run.requests>=run.max_requests or run.iterations>=run.max_iterations or run.remaining<=0.:
            blocked='refresh_limit';break
        deferred_nonprimary=False
        if strategy=='hybrid':
            if run.hybrid_primary_tiles is None:
                # Use the static minimax solution, not the changing nominal
                # or lower witness, to define the first-stage vector domain.
                # Ties (within the configured tolerance) count as critical.
                critical={i for i in sources if initial is not None and
                          initial['individual_seconds'][i]>=initial['travel_seconds']-tolerance}
                primary,_=await execute(needed,profile,matcher,initial,critical) if critical else (set(),set())
                run.hybrid_primary_tiles=frozenset(primary)
                _DETAIL.debug('TRAFFIC hybrid primary sources=%s tiles=%s',sorted(critical),sorted(primary))
            # Fetch the still relevant primary vector tiles first. If cache
            # evidence has already made a tile irrelevant, never fetch it
            # merely because it belonged to the original static route.
            primary_missing=[t for t in missing if t in run.hybrid_primary_tiles and
                             t not in raster_tiles and t not in halo_fetch and
                             ('vector',t) not in attempted]
            if primary_missing:
                deferred_nonprimary=len(primary_missing)<len(missing)
                missing=primary_missing
        run.iterations+=1
        fetched=0
        terminal_failure=False
        terminal_statuses=('auth_disabled','http_401','http_403','ledger_error','time_limit')
        nonrequests=('cache_hit','budget_exhausted','auth_disabled','backoff','time_limit','ledger_error','cache_only')
        def formats(tile):
            primary=(strategy=='hybrid' and tile in run.hybrid_primary_tiles)
            return ('raster',) if tile in halo_fetch else ('vector',) if tile in raster_tiles else ('raster',) if strategy=='raster' else ('vector',) if strategy=='vector' else ('vector','raster') if primary else ('raster','vector')
        def consume(kind,tile,entry,status,spent):
            nonlocal fetched,blocked,terminal_failure,network_s
            network_s+=spent
            attempted.add((kind,tile))
            run.remaining=max(0.,run.remaining-spent)
            if status not in nonrequests: run.requests+=1
            if entry is not None:
                if (kind,tile) not in run.snapshot and sum(t.size_bytes for t in run.snapshot.values())+entry.size_bytes>run.max_snapshot_bytes:
                    blocked='refresh_limit';run.remaining=0.;return False
                run.snapshot.setdefault((kind,tile),entry);fetched+=1
                return True
            if not terminal_failure: blocked=status
            if status=='time_limit': run.remaining=0.
            if status in terminal_statuses: terminal_failure=True
            return False
        for offset in range(0,len(missing),3):
            if run.requests>=run.max_requests or run.remaining<=0. or not allow_network(): break
            group=missing[offset:offset+3]
            completed=set()
            # Only pipeline already-authorized first choices, never speculative
            # formats or refinements. Preserve the sequential fallback path.
            firsts=[(kind,tile) for tile in group if (kind:=next((k for k in formats(tile) if (k,tile) not in attempted),None)) is not None]
            firsts=firsts[:run.max_requests-run.requests]
            if len(firsts)>1 and run.remaining>=6. and hasattr(client,'fetch_batch'):
                batch_started=time.monotonic()
                for kind,tile,entry,status,spent in await client.fetch_batch(firsts,settings,remaining=run.remaining,allow_network=allow_network):
                    if consume(kind,tile,entry,status,spent): completed.add(tile)
                _DETAIL.debug('TRAFFIC pipeline first_choices=%d completed=%d elapsed=%.3fs remaining_network_s=%.3f',len(firsts),len(completed),time.monotonic()-batch_started,run.remaining)
            if terminal_failure or client.disabled or run.remaining<=0.: break
            for tile in group:
                if tile in completed: continue
                if run.requests>=run.max_requests or run.remaining<=0. or not allow_network(): break
                vector_limit=settings.get('traffic_vector_limit',190000);raster_limit=settings.get('traffic_raster_limit',190000)
                vector_fraction=client.used.get('vector',0)/max(1,vector_limit)
                raster_fraction=client.used.get('raster',0)/max(1,raster_limit)
                slack=query_result['travel_seconds']-importance[tile]
                lifetimes=getattr(client,'lifetimes',{})
                vt=lifetimes.get('vector',300.);rt=lifetimes.get('raster',vt)
                kinds=formats(tile)
                _DETAIL.debug('TRAFFIC allocation tile=%s order=%s vector_fraction=%.3f raster_fraction=%.3f vector_ttl_s=%.1f raster_ttl_s=%.1f slack_s=%.1f',tile,kinds,vector_fraction,raster_fraction,vt,rt,slack)
                for kind in kinds:
                    if (kind,tile) in attempted: continue
                    if run.requests>=run.max_requests or run.remaining<=0. or not allow_network(): break
                    started=client.clock()
                    run.deadline=started+run.remaining
                    metrics={}
                    entry,status=await client.fetch(kind,tile,settings,deadline=run.deadline,metrics=metrics,allow_network=allow_network)
                    spent=metrics.get("network_seconds",max(0.,client.clock()-started))
                    if consume(kind,tile,entry,status,spent): break
                    if terminal_failure or run.remaining<=0.: break
                if terminal_failure or client.disabled or run.remaining<=0.: break
            if terminal_failure or client.disabled or run.remaining<=0.: break
        _DETAIL.debug('TRAFFIC lazy iteration=%d missing=%d fetched=%d total_requests=%d status=%s',run.iterations,len(missing),fetched,run.requests,blocked)
        if not fetched:
            if (halo_fetch or deferred_nonprimary) and not terminal_failure and run.remaining>0. and not client.disabled: continue  # try other formats/paths after failure
            break
        # Even if auth failed after some successful requests, evaluate the
        # new pinned tiles before publishing; no further HTTP if disabled.
    # A budget limit, failed download or map gate may terminate a deferred
    # iteration. Certify that exact snapshot now, never publish stale proof.
    if proof_pending:
        await prove()
    # TTL schedules the next search; it cannot invalidate this frozen model.
    entries=list(vector_tiles.values())+list(raster_tiles.values())
    expiry=min((e.expires for e in entries),default=None)
    run.used_expiries=tuple(e.expires for e in entries)
    run.witness_items=()
    expired=sum(t<=client.clock() for t in run.used_expiries)
    # The proof above used raw nominal observations and a separate
    # verified incumbent. For publication, compare on a common estimate
    # model: known bounded intervals at their conservative rate, missing
    # segments at free-flow OSM cost. Never use a relaxed lower route.
    estimate_selected=False
    display_costs,display_pieces=costs,pieces
    if result is not None and (incumbent is None or result['travel_seconds']<incumbent['travel_seconds']-1e-7):
        mixed_costs,mixed_pieces=await execute(interval_estimate_costs,profile,obs,costs,pieces)
        candidate,candidate_bounds=result,bounds
        mixed_overlay=None
        if mixed_costs!=costs or mixed_pieces!=pieces:
            mixed_overlay=await execute(CostOverlay,profile,mixed_costs,mixed_pieces)
            # If no traversed rate changes, the old nominal minimizer is
            # still optimal: all changed rates only increased. Otherwise
            # re-solve the identical attachment domain, not the relaxed
            # proof domain. No further HTTP work or GPS recovery here.
            if uses_bounded_interval(obs,(step for i in sources for step in result['route_paths'][i])):
                args={**active_kwargs,'fixed_progress':None,'preferred':None,'preference_extra_seconds':0.}
                if result.get('snap_strategy')=='alternative_local':args['alternative']=True
                try:
                    candidate,candidate_bounds=await execute(partial(solve_profiles,**args,
                        overlay=mixed_overlay,traffic_sources=sources))
                except SnapError:
                    candidate=None
        if candidate is not None and (incumbent is None or (
                candidate['travel_seconds']<incumbent['travel_seconds']-1e-7 and
                missing_cost_advantage(obs,(step for i in sources for step in candidate['route_paths'][i])))):
            result,bounds=candidate,candidate_bounds
            estimate_selected=incumbent is not None
            display_costs,display_pieces=mixed_costs,mixed_pieces
            if mixed_overlay is not None:previous_overlay=mixed_overlay
            # Hysteresis metadata from the raw nominal solve is not an
            # evaluated route on the new mixed estimate model.
            if 'preferred' in result and (estimate_selected or mixed_overlay is not None):
                result={k:v for k,v in result.items() if k!='preferred'}
    if incumbent is not None and not estimate_selected:
        result=incumbent
        bounds=optimistic_bounds
    if result:
        tiles,keys=await execute(needed,profile,matcher,result,sources,obs)
        used_tiles=tiles
        states={k:obs[k].state if k in obs else 'unknown' for k in keys}
        path_counts={state:sum(v==state for v in states.values()) for state in set(states.values())}
        # Coverage of the chosen route is independent of proving nearest
        # attachment optimality. The incumbent/lower certificate still uses
        # the strict nearest-snap witness.
        path_complete=bool(await execute(partial(witness,require_nearest=False),result,solve_kwargs,profile,obs,sources))
        # Only actual traversals and legal snap/stop support matter, not
        # unused reverse directions of attachment edges.
        complete=path_complete
        snap_changed=(result.get('traffic_snap_edges')!=initial.get('traffic_snap_edges') or result.get('traffic_snap_positions')!=initial.get('traffic_snap_positions')) if initial else True
        # For a fixed nearest-snap domain, all unknown costs are optimistic.
        # Do not claim exactness when closure can change snap/stop eligibility,
        # raster estimates enter costs, or recovery optimizes a different domain.
        closure=any(o.estimate==inf for o in obs.values())
        conditional=complete and incumbent is not None and not estimate_selected and not relaxed and local_gap is not None and local_gap<=tolerance+1e-8
        lower=geometric_lower_seconds(solve_kwargs['points'],solve_kwargs['speeds'],result)
        if raster_tiles and not green_intervals and not snap_changed and result.get('snap_strategy')=='nearest':
            # Static attachment distances are conservative for the monotone
            # traffic model, whereas raster point estimates are not bounds.
            bounds=initial_bounds
        if optimistic is not None:
            local_lower=optimistic['travel_seconds']
        elif conditional:
            # Local optimistic solver value is a lower bound only for this
            # fixed snap/OSM/heuristic traffic model, not global geographic scope.
            local_lower=result['travel_seconds']
        else: local_lower=None
    else:
        path_counts={};complete=conditional=path_complete=False
        local_lower=optimistic['travel_seconds'] if optimistic is not None else None
        closure=any(o.estimate==inf for o in obs.values())
        if blocked is None: blocked='traffic_no_route'
    if conditional and blocked!='osm_first':
        blocked=None
        if not raster_tiles:
            # All matched evidence can contribute to the lower proof, not
            # just the chosen route. Route evidence is refreshed first.
            run.witness_items=tuple(('vector',t) for t in sorted(vector_tiles,key=lambda t:(t not in used_tiles,t)))
    elif blocked is None:
        # Previous witnesses are hints, not the current route. An unrelated
        # tile's failed refresh must not masquerade as the current blocker.
        failure=next((status for (kind,tile),status in run.witness_errors.items()
                      if status in ('auth_disabled','http_401','http_403','ledger_error')
                      or tile in (needed_for_failure|used_tiles)),None)
        blocked=failure or ('optimality_unproven' if path_complete else 'unobserved_or_ambiguous_path')
    if result and not run.witness_items:
        # Partial routes are useful refresh hints, not certificates. Retain
        # only vector evidence on the actual chosen path.
        run.witness_items=tuple(('vector',t) for t in sorted(used_tiles&set(vector_tiles)))
    green_used=bool(result and path_counts.get('raster_green'))
    status=(('green_interval_model' if green_used else 'vector_model') if conditional else 'partial' if result and obs else 'unavailable')
    if cache_only and not obs: status='paused_or_cache_only'
    meta=dict(traffic_status=status,traffic_model_complete=bool(conditional),traffic_verified=False,
              traffic_estimate_selected=estimate_selected,
              traffic_data_incomplete=bool(result and traversal_coverage(obs,
                  (step for i in sources for step in result['route_paths'][i]))[0]),
              traffic_start_blocked_sources=[blocked_start[0]+1] if blocked_start is not None else [],
              traffic_start_blocked_confirmed=blocked_confirmed,
              traffic_blocked_start_target_m=blocked_target_m,
              traffic_zone_egress_radius_recovered=bool(result and active_kwargs is not solve_kwargs and not active_kwargs.get('strict_start_overrides')),
              traffic_reverse_disconnected=bool(bounds.get('traffic_reverse_disconnected')),
              traffic_reverse_checked_nodes=bounds.get('traffic_reverse_checked_nodes'),
              traffic_path_states=path_counts,traffic_path_model_complete=path_complete,traffic_match_counts=counts,traffic_features=features,
              traffic_vector_tiles_matched=len(vector_tiles),traffic_raster_tiles_matched=len(raster_tiles),
              traffic_vector_tiles_used=len(used_tiles&set(vector_tiles)),traffic_raster_tiles_used=len({t for j,f in (keys if result else ()) if obs.get((j,f)) and (obs[j,f].state.startswith('raster') or obs[j,f].raster_halo) for t in matcher.edge_tiles(j)&set(raster_tiles)}),
              traffic_vector_monthly_used=client.used.get('vector',0),traffic_raster_monthly_used=client.used.get('raster',0),
              traffic_reason=blocked,traffic_pending=blocked in ('refresh_limit','osm_first'),traffic_snapshot_expired=False,traffic_expired_tiles=0,
              traffic_refresh_due=bool(expired),traffic_tiles_past_ttl=expired,traffic_local_lower_seconds=local_lower,traffic_lower_seconds=lower,
              traffic_snap_changed=snap_changed,traffic_estimated=True,
              traffic_closure_arcs=sum(o.estimate==inf for o in obs.values()),
              traffic_partial_closure_arcs=sum(bool(o.closed) and sum(b-a for a,b in o.closed)<1.-1e-9 for o in obs.values()),
              traffic_bounded_ambiguity_arcs=sum(o.state=='ambiguous' and o.hi<inf for o in obs.values()),
              traffic_ambiguity_upper_used=bool(incumbent is not None and path_counts.get('ambiguous')),
              traffic_incumbent_seconds=incumbent['travel_seconds'] if incumbent is not None else None,
              traffic_local_gap_seconds=local_gap,traffic_snap_relaxed=relaxed if optimistic is not None else None,
              traffic_model_local_within_tolerance=bool(local_gap is not None and local_gap<=tolerance+1e-8))
    if green_intervals:
        meta['traffic_raster_freeflow_model']='osm_assumed_equal'
        meta['traffic_green_tiles_used']=len({t for j,f in (keys if result else ()) if obs.get((j,f)) and obs[j,f].state=='raster_green' for t in matcher.edge_tiles(j) if t in raster_tiles})
        if incumbent is not None and not estimate_selected and green_used:
            # The solver carries the pessimistic travel times until global
            # map proof/expansion is done. Publish OSM times on the *same*
            # feasible route only, not a different optimistic minimizer.
            nominal_times=list(incumbent['individual_seconds'])
            for i in sources:
                for j,f,a,b in incumbent['route_paths'][i]:
                    o=obs.get((j,f))
                    if o is not None and o.state=='raster_green':
                        if o.raster_fill:
                            base=matcher.base_times[j,f];lo,hi=sorted((a,b))
                            nominal_times[i]-=base*(1/.75-1)*sum(max(0.,min(hi,h)-max(lo,l)) for l,h in o.raster_fill)
                        else:
                            nominal_times[i]-=(o.hi-o.lo)*abs(b-a)
            meta['traffic_green_nominal_individual_seconds']=[max(0.,t) for t in nominal_times]
            meta['traffic_green_upper_individual_seconds']=list(incumbent['individual_seconds'])
            meta['traffic_green_upper_seconds']=incumbent['travel_seconds']
            _DETAIL.debug('TRAFFIC green interval nominal=%s upper=%s local_gap=%s',nominal_times,incumbent['individual_seconds'],local_gap)
    if optimistic is not None:
        # The lower witness is not the published route. Show why its costs
        # may be optimistic, without logging positions or raw provider IDs.
        lower_states=defaultdict(float);issues=[]
        for i in sorted(sources):
            for j,f,a,b in optimistic['route_paths'][i]:
                if a==b: continue
                arc=next(v for v in profile.by_edge[j] if v.forward==f)
                o=obs.get((j,f));state=o.state if o else 'unknown';fraction=abs(b-a)
                lower_states[state]+=arc.length*fraction
                if o is None or not known_arc(o) or o.state in ('raster_green','ambiguous'):
                    issues.append(dict(source=i+1,way=arc.way,edge=j,forward=f,road=arc.road,state=state,
                                       metres=round(arc.length*fraction,1),fraction=round(fraction,5),
                                       whole_arc_lower_seconds=round(o.lo if o else arc.base_time_s,3),
                                       whole_arc_upper_seconds=round(o.hi,3) if o and o.hi<inf else None))
        meta['traffic_optimistic_path_m_by_state']={k:round(v,1) for k,v in lower_states.items()}
        meta['traffic_optimistic_uncertain_arcs']=len(issues)
        meta['traffic_optimistic_effective_individual_seconds']=[round(t,3) for t in optimistic['individual_seconds']]
        meta['traffic_optimistic_issue_states']=dict((state,sum(row['state']==state for row in issues)) for state in sorted({row['state'] for row in issues}))
        if issues and local_gap is not None and local_gap>tolerance:
            _DETAIL.debug('TRAFFIC optimistic witness uncertainty count=%d states=%s details=%s',len(issues),meta['traffic_optimistic_issue_states'],sorted(issues,key=lambda row:-row['metres'])[:30])
    if optimistic is not None:
        bounds={**bounds,'traffic_lower_result':optimistic,'traffic_lower_bounds':optimistic_bounds} 
    _DETAIL.debug('TRAFFIC joint local lower=%s incumbent=%s gap=%s relaxed=%s',local_lower,meta['traffic_incumbent_seconds'],local_gap,relaxed)
    if expired:
        _DETAIL.debug('TRAFFIC pinned snapshot retained; tiles past TTL=%d; refresh on next search',expired)
    if result:
        # Measure only actually traversed fractions, not full snap edges.
        metres=defaultdict(float); seconds=defaultdict(float); observed_m=observed_s=fallback_m=raster_fill_m=0.
        for i in sources:
            for j,forward,start,end in result['route_paths'][i]:
                if start==end: continue
                arc=next(a for a in profile.by_edge[j] if a.forward==forward)
                key=(j,forward);state=obs[key].state if key in obs else 'unknown'
                lo,hi=sorted((start,end));metres[state]+=arc.length*(hi-lo)
                rates=display_pieces.get(key,((0.,1.,display_costs.get(key,arc.base_time_s)),))
                if incumbent is not None and not estimate_selected and key in obs and obs[key].state=='ambiguous' and obs[key].hi<inf:
                    rates=((0.,1.,obs[key].hi),)
                seconds[state]+=sum((min(hi,h)-max(lo,l))*rate for l,h,rate in rates if min(hi,h)>max(lo,l))
                for a,b in obs[key].raster_fill if key in obs else ():
                    raster_fill_m+=arc.length*max(0.,min(hi,b)-max(lo,a))
                for a,b in obs[key].fallback if key in obs else ():
                    fallback_m+=arc.length*max(0.,min(hi,b)-max(lo,a))
                for a,b in obs[key].covered if key in obs else ():
                    left,right=max(lo,a),min(hi,b)
                    if left>=right: continue
                    observed_m+=arc.length*(right-left)
                    observed_s+=sum((min(right,h)-max(left,l))*rate for l,h,rate in rates if min(right,h)>max(left,l))
        meta['traffic_path_m_by_state']={k:round(v,1) for k,v in metres.items()}
        meta['traffic_path_seconds_by_state']={k:round(v,1) for k,v in seconds.items()}
        meta['traffic_path_vector_observed_m']=round(observed_m,1)
        meta['traffic_path_osm_gap_fallback_m']=round(fallback_m,1)
        meta['traffic_path_raster_interval_m']=round(raster_fill_m,1)
        meta['traffic_vector_raster_mixed_arcs']=sum(bool(obs[k].covered and obs[k].raster_fill) for k in keys if k in obs)
        meta['traffic_path_vector_observed_seconds']=round(observed_s,1)
        raster_intervals=[obs[k].relative_interval for k in keys if k in obs and obs[k].relative_interval is not None]
        if raster_intervals:
            meta['traffic_raster_relative_interval_arcs']=len(raster_intervals)
            meta['traffic_raster_relative_unbounded_arcs']=sum(hi==inf for lo,hi in raster_intervals)
            _DETAIL.debug('TRAFFIC raster relative intervals (conditional OSM free-flow assumption) arcs=%d unbounded=%d',meta['traffic_raster_relative_interval_arcs'],meta['traffic_raster_relative_unbounded_arcs'])
        _DETAIL.debug('TRAFFIC path coverage metres=%s seconds=%s observed_vector_m=%.1f observed_vector_s=%.1f osm_gap_fallback_m=%.1f',meta['traffic_path_m_by_state'],meta['traffic_path_seconds_by_state'],observed_m,observed_s,fallback_m)
    run_debug(_LOG,'TRAFFIC done status=%s reason=%s vector=%d raster=%d requests=%d iterations=%d gap_s=%s complete=%s matching_s=%.3f nominal_s=%.3f proof_s=%.3f network_budget_s=%.3f deferred_proofs=%d prefetched=%d',
               status,blocked,meta['traffic_vector_tiles_used'],meta['traffic_raster_tiles_used'],run.requests,run.iterations,local_gap,conditional,matching_s,nominal_s,proof_s,network_s,proof_deferred,prefetched)
    _DETAIL.debug('TRAFFIC individual_seconds static=%s current=%s closure_arcs=%d requests=%d iterations=%d budgets=%s',initial.get('individual_seconds') if initial else None,result.get('individual_seconds') if result else None,sum(o.estimate==inf for o in obs.values()),run.requests,run.iterations,client.used)
    # Keep the immutable nominal matching model for optional GPS sensitivity.
    # This is internal solver metadata, not an entity attribute or a cache file.
    # No additional traffic requests are made by the sensitivity calculation.
    if result is not None and any(m=='car' and not enabled for m,enabled in zip(solve_kwargs['modes'],solve_kwargs.get('car_start_walk') or (True,)*len(solve_kwargs['modes']))):
        bounds={**bounds,'gps_sensitivity_model':(profile,previous_overlay,tuple(sorted(sources)))}
    return result,bounds,meta,expiry
