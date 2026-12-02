"""Path-directed traffic refinement for the layered taxi solver.

All models use the same explicit GPS attachments and finite transfer domain.
The global lower model remains static so that rematching after a map
expansion cannot invalidate a previously optimistic traffic assumption.
"""
from dataclasses import dataclass
from functools import partial
from math import inf,isfinite
from ..cancellation import check_cancelled
from ..driving import CostOverlay
from ..multimodal import Layer,Segment,Transfer
from ..multimodal_split import SplitTopology,candidate_transfers
from ..tile_grid import xyz_bbox
from .optimization import known_arc


@dataclass(frozen=True,slots=True)
class TrafficResult:
    static: object
    optimistic: object
    nominal: object
    upper: object
    overlay: object
    upper_overlay: object
    allowed: frozenset
    stops: dict
    reason: str
    used_expiries: tuple
    # Lower and upper are local to the same frozen transfer model.
    @property
    def gap(self):
        if not self.upper.routes or not self.optimistic.routes:return None
        return max(0.,self.upper.travel_seconds-self.optimistic.travel_seconds)


def needed(result,sources,matcher):
    """Only original driven edges and required board/alight/stop evidence."""
    tiles=set()
    for source,route in zip(sources,result.routes):
        if not source.traffic:continue
        edges=set()
        if source.mode=='car' or route.start.layer==Layer.DRIVE:edges.add(route.start.edge)
        if route.car_stop is not None:edges.add(route.car_stop[0])
        for step in route.steps:
            if isinstance(step,Transfer):edges.add(step.car_edge)
            elif step.layer==Layer.DRIVE and step.start!=step.end:edges.add(step.edge)
        for j in edges:tiles.update(matcher.edge_tiles(j))
    return tiles


def upper_model(profile,obs,pieces):
    """Reuse the existing conditional traffic evidence semantics.

    Unknown and incomplete arcs are excluded. Piecewise vector/green costs
    retain closures and raster fill intervals. Never substitute a mean
    rate as an upper bound on a partial traversal of a variable-rate arc.
    """
    allowed=set();times={};rates={};stops={}
    for key,o in obs.items():
        if not known_arc(o):continue
        base=profile.base_times[key]
        if o.state=='ambiguous':
            if not isfinite(o.hi):continue
            rows=((0.,1.,max(base,o.hi)),)
        elif o.state=='raster_green':
            if o.raster_fill:
                v=pieces.get(key,((0.,1.,base),))
                cuts=sorted({0.,1.,*(x for l,r,_ in v for x in (l,r)),
                             *(x for l,r in o.raster_fill for x in (l,r))})
                rows=tuple((l,r,base/.75 if any(a<=(l+r)/2<=b for a,b in o.raster_fill)
                            else next(rate for a,b,rate in v if a<=(l+r)/2<=b))
                           for l,r in zip(cuts,cuts[1:]))
            elif isfinite(o.hi):rows=((0.,1.,max(base,o.hi)),)
            else:continue
        else:
            rows=pieces.get(key,((0.,1.,o.hi),))
            if o.closed and key not in pieces:continue
        total=sum((r-l)*v for l,r,v in rows)
        if any(v<base*(1.-1e-10) for _,_,v in rows):continue
        allowed.add(key);times[key]=total;rates[key]=rows
        j,_=key
        if profile.target_edges is None or j in profile.target_edges:
            stops.setdefault(j,[]).extend((l,r) for l,r,v in rows if isfinite(v))
    # Merge interval unions, including touching open intervals.
    for j,rows in stops.items():
        merged=[]
        for l,r in sorted(rows):
            if merged and l<=merged[-1][1]:merged[-1]=(merged[-1][0],max(r,merged[-1][1]))
            else:merged.append((l,r))
        stops[j]=tuple(merged)
    return CostOverlay(profile,times,rates),frozenset(allowed),stops


def lower_model(profile,obs,pieces):
    """Known exact vector rates, optimistic green rates, static elsewhere."""
    times={};rates={}
    for key,o in obs.items():
        base=profile.base_times[key]
        if o.state in ('vector','vector_fallback','unmonitored') and known_arc(o):
            rows=pieces.get(key,((0.,1.,o.lo),))
            # The lower model is on the SAME fixed attachment domain.
            # Known closures are retained only with a complete observation.
            if o.closed and key not in pieces:continue
        elif o.state=='raster_green' and known_arc(o):
            rows=pieces.get(key,((0.,1.,max(base,o.lo)),))
        else:continue
        rows=tuple((l,r,max(base,v)) for l,r,v in rows)
        total=sum((r-l)*v for l,r,v in rows)
        if total!=base:times[key]=total;rates[key]=rows
    return CostOverlay(profile,times,rates)


def evaluate(problem,profiles,matcher,vector,raster,*,memo=None,green=False,cancel=None):
    """CPU-only complete iteration on one pinned provider snapshot."""
    check_cancelled(cancel)
    obs,pieces,_,_=matcher.observations(vector,raster,memo=memo,green_only=green,cancel=cancel)
    costs,nominal_pieces=matcher.cost_overlay(obs,pieces)
    nominal_overlay=CostOverlay(profiles['car'],costs,nominal_pieces)
    upper,allowed,stops=upper_model(profiles['car'],obs,pieces)
    lower=lower_model(profiles['car'],obs,pieces)
    candidates=candidate_transfers(profiles,problem.sources,target_attachments=problem.target_attachments,
                                  overlays=(nominal_overlay,lower,upper),stop_ranges=(stops,),cancel=cancel)
    topology=SplitTopology(profiles,candidates,cancel=cancel)
    kwargs=dict(target_point=problem.target_point,target_attachments=problem.target_attachments,
                geometric=getattr(problem,'geometric',False),cancel=cancel)
    static=topology.solve(problem.sources,**kwargs)
    if static.routes and all(not source.traffic or (source.mode!='car' and
            not any(isinstance(v,Transfer) or v.layer==Layer.DRIVE for v in route.steps))
            for source,route in zip(problem.sources,static.routes)):
        return static,static,static,static,nominal_overlay,upper,allowed,stops
    optimistic=topology.solve(problem.sources,overlay=lower,**kwargs) if lower.times else static
    nominal=(optimistic if nominal_overlay.times==lower.times and nominal_overlay.pieces==lower.pieces
             else topology.solve(problem.sources,overlay=nominal_overlay,**kwargs)) if costs else static
    verified=topology.solve(problem.sources,overlay=upper,allowed_arcs=allowed,stop_ranges=stops,**kwargs)
    if verified.routes and (not optimistic.routes or verified.travel_seconds+1e-7<optimistic.travel_seconds):
        raise ValueError('Inconsistent layered traffic bounds')
    return static,optimistic,nominal,verified,nominal_overlay,upper,allowed,stops


async def refine(client,settings,run,matcher,execute,problem,profiles,*,cache_only=False,
                 allow_network=lambda:True,cancel=None):
    """Bounded lazy loading, with no expiry replacement within a pinned run."""
    run.pin(client,settings)
    if run.remaining is None:run.remaining=15. if run.deadline==inf else max(0.,run.deadline-client.clock())
    strategy=settings.get('traffic_strategy','hybrid')
    if strategy not in ('hybrid','raster_first','vector','raster'):raise ValueError('Invalid traffic strategy')
    green=strategy in ('hybrid','raster_first')
    memo={};reason='optimality_unproven'
    tolerance=settings.get('optimization_tolerance',10.)
    graph=profiles['car'].graph
    if graph.nodes:
        south=min(p[0] for p in graph.nodes.values());north=max(p[0] for p in graph.nodes.values())
        west=min(p[1] for p in graph.nodes.values());east=max(p[1] for p in graph.nodes.values())
        # Include adjacent raster halo and buffered vector tiles.
        margin=max(.001,360/(1<<matcher.zoom))
        def relevant(tile):
            if tile[0]!=matcher.zoom:return False
            s,w,n,e=xyz_bbox(*tile)
            return s<=north+margin and n>=south-margin and w<=east+margin and e>=west-margin
    else:
        def relevant(tile):return False
    while True:
        check_cancelled(cancel)
        vector={t:v for (k,t),v in run.snapshot.items() if k=='vector' and strategy!='raster' and relevant(t)}
        raster={t:v for (k,t),v in run.snapshot.items() if k=='raster' and strategy!='vector' and relevant(t)}
        static,optimistic,nominal,upper,overlay,upper_overlay,allowed,stops=await execute(partial(
            evaluate,problem,profiles,matcher,vector,raster,memo=memo,green=green,cancel=cancel))
        if upper.routes and optimistic.routes and upper.travel_seconds-optimistic.travel_seconds<=tolerance+1e-8:
            reason='local_within_tolerance';break
        wanted=await execute(needed,optimistic,problem.sources,matcher)
        wanted.update(await execute(needed,nominal,problem.sources,matcher))
        wanted.update(await execute(needed,upper,problem.sources,matcher))
        if not wanted:reason='no_relevant_car_evidence';break
        if cache_only or not allow_network():reason='cache_only';break
        if client.disabled:reason='auth_disabled';break
        if run.requests>=run.max_requests or run.iterations>=run.max_iterations or run.remaining<=0.:
            reason='refresh_limit';break
        formats=('vector',) if strategy=='vector' else ('raster',) if strategy=='raster' else (
            ('raster','vector') if strategy=='raster_first' else ('vector','raster'))
        # At most one new format per tile in each iteration. Refine the
        # optimistic witness first, then the nominal and upper witnesses.
        pending=[]
        for tile in sorted(wanted):
            for kind in formats:
                item=(kind,tile)
                if item not in run.snapshot and item not in run.attempted_tiles:
                    pending.append(item);break
        if not pending:break
        pending=pending[:min(3,run.max_requests-run.requests)]
        run.iterations+=1
        fetched=0;terminal=False
        if hasattr(client,'fetch_batch') and len(pending)>1:
            rows=await client.fetch_batch(pending,settings,remaining=run.remaining,allow_network=allow_network)
        else:
            rows=[]
            for kind,tile in pending[:1]:
                metrics={};started=client.clock()
                entry,status=await client.fetch(kind,tile,settings,deadline=started+run.remaining,
                                                metrics=metrics,allow_network=allow_network)
                rows.append((kind,tile,entry,status,metrics.get('network_seconds',max(0.,client.clock()-started))))
        for kind,tile,entry,status,spent in rows:
            key=(kind,tile);run.attempted_tiles.add(key)
            run.remaining=max(0.,run.remaining-spent)
            if status not in ('cache_hit','budget_exhausted','auth_disabled','backoff','time_limit','ledger_error','cache_only'):
                run.requests+=1
            if entry is not None and key not in run.snapshot:
                if sum(v.size_bytes for v in run.snapshot.values())+entry.size_bytes>run.max_snapshot_bytes:
                    reason='refresh_limit';terminal=True;continue
                run.snapshot[key]=entry;fetched+=1
            if status in ('auth_disabled','http_401','http_403','ledger_error','time_limit','budget_exhausted','backoff'):
                reason=status;terminal=True
        if terminal or not fetched:
            # Successful tiles from a partly failed batch must still be used.
            if fetched:
                cache_only=True
                continue
            if not terminal:reason='unobserved_or_ambiguous_path'
            break
    # Even a purely pedestrian upper route can depend on measured traffic:
    # congestion may have made the previously faster car alternative slower.
    # Only an optimal STATIC witness without traffic-dependent legs makes
    # every observation irrelevant to the local objective.
    used=needed(static,problem.sources,matcher)
    expiries=tuple(v.expires for v in (*vector.values(),*raster.values())) if used else ()
    run.used_expiries=expiries
    return TrafficResult(static,optimistic,nominal,upper,overlay,upper_overlay,allowed,stops,reason,expiries)
