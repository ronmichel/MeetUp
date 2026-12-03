"""Path-directed traffic refinement for the layered taxi solver.

All models use the same explicit GPS attachments and finite transfer domain.
Global lower bounds use physical speed caps, not static reference costs.
The local optimistic model includes potential faster unobserved rates.
"""
from dataclasses import dataclass,field
from collections import defaultdict,Counter,OrderedDict
import time
from ..logutil import DetailLogger
from .lazy import prefetch_witness
from functools import partial
from math import inf,isfinite
from ..cancellation import check_cancelled
from ..driving import CostOverlay
from ..multimodal import Layer,Segment,Transfer,LocalResult
from ..multimodal_split import SplitTopology,candidate_transfers
from ..tile_grid import xyz_bbox
from .optimization import known_arc,traversal_coverage,missing_cost_advantage,interval_estimate_costs,speedup_lower_costs

_LOG=DetailLogger(__name__)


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
    observations: dict = field(default_factory=dict)
    pieces: dict = field(default_factory=dict)
    counts: dict = field(default_factory=dict)
    features: int = 0
    vector_tiles: frozenset = frozenset()
    raster_tiles: frozenset = frozenset()
    problem: object = None
    # Lower and upper are local to the same frozen transfer model.
    @property
    def gap(self):
        if not self.upper.routes or not self.optimistic.routes:return None
        return max(0.,self.upper.travel_seconds-self.optimistic.travel_seconds)


def needed(result,sources,matcher):
    """Only original driven edges and required board/alight/stop evidence."""
    tiles=set()
    if result is None:return tiles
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
        if any(v<profile.arc_by_key[key].traffic_floor_s*(1.-1e-10) for _,_,v in rows):continue
        allowed.add(key)
        if total!=base or any(v!=base for _,_,v in rows):times[key]=total;rates[key]=rows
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
        if total!=base or any(v!=base for _,_,v in rows):times[key]=total;rates[key]=rows
    faster,fast_pieces=speedup_lower_costs(profile,obs,pieces)
    for key in faster:rates.pop(key,None)
    times.update(faster);rates.update(fast_pieces)
    times={k:v for k,v in times.items() if v!=profile.base_times[k] or k in rates}
    return CostOverlay(profile,times,rates)


def path_evidence(result,sources,profile):
    """Actual directed traversals and legal attachment support, per source."""
    if result is None:return ()
    out=[]
    for source,route in zip(sources,result.routes):
        keys=set();segments=[]
        if source.traffic:
            for step in route.steps:
                if isinstance(step,Segment) and step.layer==Layer.DRIVE and step.start!=step.end:
                    keys.add((step.edge,step.forward));segments.append(step)
            # Zero-drive taxi egress uses an existing GPS position, not
            # a hypothetical traversal of a currently closed street.
            if segments or source.mode=='car' or route.car_stop is not None:
                edges={step.car_edge for step in route.steps if isinstance(step,Transfer)}
                if route.car_stop is not None:edges.add(route.car_stop[0])
                if source.mode=='car' or route.start.layer==Layer.DRIVE:edges.add(route.start.edge)
                for j in edges:keys.update((a.edge,a.forward) for a in profile.by_edge[j])
        out.append((keys,segments))
    return tuple(out)


def nominal_uses_missing_traffic(result,problem,profile,obs):
    return missing_cost_advantage(obs,((s.edge,s.forward,s.start,s.end)
        for _,segments in path_evidence(result,problem.sources,profile) for s in segments))


def path_metadata(result,problem,profiles,traffic,matcher):
    rows=path_evidence(result,problem.sources,profiles['car'])
    keys=set().union(*(row[0] for row in rows)) if rows else set()
    obs=traffic.observations
    states=dict(Counter(obs[k].state if k in obs else 'unknown' for k in keys))
    used={t for j,_ in keys for t in matcher.edge_tiles(j)}
    raster={t for j,f in keys if (o:=obs.get((j,f))) is not None and
            (o.state.startswith('raster') or o.raster_halo) for t in matcher.edge_tiles(j)}
    data=dict(traffic_path_states=states,traffic_match_counts=traffic.counts,
              traffic_features=traffic.features,traffic_vector_tiles_used=len(used&traffic.vector_tiles),
              traffic_raster_tiles_used=len(raster&traffic.raster_tiles),
              traffic_vector_tiles_matched=len(traffic.vector_tiles),traffic_raster_tiles_matched=len(traffic.raster_tiles),
              traffic_closure_arcs=sum(o.estimate==inf for o in obs.values()),
              traffic_partial_closure_arcs=sum(bool(o.closed) and sum(r-l for l,r in o.closed)<1.-1e-9 for o in obs.values()))
    # Report missing coverage on actual traversed fractions, including
    # gaps within an otherwise successfully matched vector observation.
    fallback_m=0.
    for _,segments in rows:
        for step in segments:
            o=obs.get((step.edge,step.forward))
            lo,hi=sorted((step.start,step.end))
            if o is not None:
                fallback_m+=profiles['car'].graph.edges[step.edge].length*sum(
                    max(0.,min(hi,b)-max(lo,a)) for a,b in o.fallback)
    data['traffic_path_osm_gap_fallback_m']=fallback_m
    data['traffic_data_incomplete']=traversal_coverage(obs,((s.edge,s.forward,s.start,s.end)
        for _,segments in rows for s in segments))[0]
    if result is traffic.upper and states.get('raster_green'):
        times=list(result.individual_seconds)
        for i,(_,segments) in enumerate(rows):
            for step in segments:
                key=step.edge,step.forward;o=obs.get(key)
                if o is None or o.state!='raster_green':continue
                l,r=sorted((step.start,step.end))
                if o.raster_fill:
                    base=profiles['car'].base_times[key]
                    times[i]-=base*(1/.75-1)*sum(max(0.,min(r,b)-max(l,a)) for a,b in o.raster_fill)
                else:times[i]-=(o.hi-o.lo)*(r-l)
        data.update(traffic_raster_freeflow_model='osm_assumed_equal',
                    traffic_green_nominal_individual_seconds=[max(0.,t) for t in times],
                    traffic_green_upper_individual_seconds=list(result.individual_seconds))
    return data


@dataclass(frozen=True,slots=True)
class TrafficCosts:
    observations: object
    pieces: object
    counts: object
    features: int
    nominal: CostOverlay
    lower: CostOverlay
    upper: CostOverlay
    allowed: frozenset
    stops: object


def build_traffic_costs(profile,matcher,vector,raster,*,memo=None,green=False,cancel=None):
    """Graph-wide read-only costs, independent of GPS and branch topology."""
    check_cancelled(cancel)
    obs,pieces,counts,features=matcher.observations(vector,raster,memo=memo,green_only=green,cancel=cancel)
    costs,nominal_pieces=matcher.cost_overlay(obs,pieces)
    # "nominal" is the feasible point-estimate search role. Its unknown
    # arcs retain OSM costs; observed finite intervals use their bounded
    # rates. The independently optimistic model still uses raw pieces.
    costs,nominal_pieces=interval_estimate_costs(profile,obs,costs,nominal_pieces)
    nominal=CostOverlay(profile,costs,nominal_pieces)
    upper,allowed,stops=upper_model(profile,obs,pieces)
    lower=lower_model(profile,obs,pieces)
    check_cancelled(cancel)
    return TrafficCosts(obs,pieces,counts,features,nominal,lower,upper,allowed,stops)


class SharedTrafficCosts:
    """One graph-wide model per joint comparison's current pinned evidence.

    Calls are serialized by refine_joint_domains. Keep only the latest
    entry and matching memo; no routes, topology or GPS-dependent state.
    Compare tile objects by identity, not Tile equality (which deliberately
    excludes the token). A snapshot change rebuilds the cost model, while
    previous rows keep their old, unmodified model until the final pass.
    The cache is never carried across refreshes or stored on a graph.
    """
    def __init__(self):
        self.profile=None
        self.matcher=None
        self.green=None
        self.vector={}
        self.raster={}
        self.memo={}
        self.model=None

    @staticmethod
    def _same(old,new):
        return len(old)==len(new) and all(old.get(k) is v for k,v in new.items())

    def read(self,profile,matcher,vector,raster,*,green=False,cancel=None):
        check_cancelled(cancel)
        same=self.profile is profile and self.matcher is matcher and self.green==green
        if same and self.model is not None and self._same(self.vector,vector) and self._same(self.raster,raster):
            return self.model
        if not same:self.memo.clear()
        model=build_traffic_costs(profile,matcher,vector,raster,memo=self.memo,green=green,cancel=cancel)
        self.profile=profile;self.matcher=matcher;self.green=green
        self.vector=dict(vector);self.raster=dict(raster);self.model=model
        return model


class SharedTrafficSolves:
    """Bounded exact topology/result reuse within a single comparison.

    Only identical profile identities and transfer cuts share topology.
    Results additionally require the complete ordered source/target domain,
    geometric policy, open index, model generation and cost role. No
    scheduling state, branch identity or proof metadata is cached.
    """
    def __init__(self):
        self.profiles=None
        self.model=None
        self.topologies=OrderedDict()
        self.results=OrderedDict()
        self.hits=0
        self.solves=0
        self.topology_hits=0

    def topology(self,profiles,candidates,model,*,cancel=None):
        check_cancelled(cancel)
        if self.profiles is not profiles:
            self.topologies.clear();self.results.clear()
            self.profiles=profiles
        if self.model is not model:
            self.results.clear()
            self.model=model
        key=tuple(sorted(candidates.items()))
        if key in self.topologies:
            self.topology_hits+=1
            self.topologies.move_to_end(key)
            return self.topologies[key]
        topology=SplitTopology(profiles,candidates,cancel=cancel)
        self.topologies[key]=topology
        if len(self.topologies)>3:
            _,old=self.topologies.popitem(last=False)
            for k in tuple(self.results):
                if k[0] is old:del self.results[k]
        return topology

    def solve(self,topology,problem,role,*,open_nodes=(),cancel=None):
        check_cancelled(cancel)
        model=self.model
        if model is None:raise ValueError('Missing shared traffic model')
        if role=='static':overlay=arcs=ranges=None
        elif role=='upper':overlay,arcs,ranges=model.upper,model.allowed,model.stops
        elif role=='lower':overlay,arcs,ranges=model.lower,None,None
        elif role=='nominal':overlay,arcs,ranges=model.nominal,None,None
        else:raise ValueError('Invalid traffic solve role')
        open_nodes=tuple(open_nodes)
        # Compare the ordered open index exactly, but do not hash a large
        # regional index on every lookup. Scope changes invalidate results.
        if getattr(self,'open_nodes',None)!=open_nodes:
            self.results.clear();self.open_nodes=open_nodes
        key=(topology,problem.sources,problem.target_point,problem.target_attachments,
             problem.geometric,role)
        if key in self.results:
            self.hits+=1;self.results.move_to_end(key)
            return self.results[key]
        result=topology.solve(problem.sources,target_point=problem.target_point,
            target_attachments=problem.target_attachments,geometric=problem.geometric,
            open_nodes=open_nodes,overlay=overlay,allowed_arcs=arcs,stop_ranges=ranges,cancel=cancel)
        self.solves+=1
        check_cancelled(cancel)
        if len(result.boundary)<=4096:
            self.results[key]=result
            if len(self.results)>8:self.results.popitem(last=False)
        return result


def evaluate(problem,profiles,matcher,vector,raster,*,memo=None,state=None,green=False,
             static_base=None,open_nodes=(),tolerance=10.,cancel=None,shared_costs=None,shared_solves=None):
    """One frozen observation model; reuse topology/static results safely."""
    check_cancelled(cancel)
    if state is None:state={}
    started=time.monotonic()
    model=(build_traffic_costs(profiles['car'],matcher,vector,raster,memo=memo,green=green,cancel=cancel)
           if shared_costs is None else shared_costs.read(profiles['car'],matcher,vector,raster,green=green,cancel=cancel))
    obs=model.observations
    state.update(obs=obs,pieces=model.pieces,counts=model.counts,features=model.features)
    nominal_overlay,lower,upper,allowed,stops=model.nominal,model.lower,model.upper,model.allowed,model.stops
    costs=nominal_overlay.times
    matched_s=time.monotonic()-started
    base_problem=problem
    problem=problem.with_traffic_targets((nominal_overlay,lower,upper),stops,cancel=cancel)
    domain=(problem.sources,problem.target_attachments)
    if state.get('target_domain')!=domain:
        state.pop('static',None);state.pop('models',None)
        state['target_domain']=domain
    state['problem']=problem
    candidates=candidate_transfers(profiles,problem.sources,target_attachments=problem.target_attachments,
                                  overlays=(nominal_overlay,lower,upper),stop_ranges=(stops,),cancel=cancel)
    if 'base_cuts' not in state:
        state['base_cuts']=candidate_transfers(profiles,base_problem.sources,target_attachments=base_problem.target_attachments,cancel=cancel)
    topology_s=0.;static_s=0.;lower_s=0.;nominal_s=0.;upper_s=0.
    if state.get('cuts')!=candidates or 'topology' not in state:
        state['cuts']=candidates;state.pop('static',None);state.pop('models',None)
        state.pop('topology',None)
    tick=time.monotonic()
    if shared_solves is not None:
        state['topology']=shared_solves.topology(profiles,candidates,model,cancel=cancel)
    elif 'topology' not in state:
        state['topology']=SplitTopology(profiles,candidates,cancel=cancel)
    topology_s=time.monotonic()-tick
    topology=state['topology']
    kwargs=dict(target_point=problem.target_point,target_attachments=problem.target_attachments,
                geometric=getattr(problem,'geometric',False),open_nodes=open_nodes,cancel=cancel)
    def solve(role,overlay=None,arcs=None,ranges=None):
        if shared_solves is not None:
            return shared_solves.solve(topology,problem,role,open_nodes=open_nodes,cancel=cancel)
        return topology.solve(problem.sources,overlay=overlay,allowed_arcs=arcs,stop_ranges=ranges,**kwargs)
    static=state.get('static')
    if static is None:
        tick=time.monotonic()
        static=static_base if static_base is not None and problem is base_problem and candidates==state['base_cuts'] else solve('static')
        state['static']=static;static_s=time.monotonic()-tick
    can_speedup=bool(profiles['car'].speedup_floor_times)
    if not can_speedup and static.routes and all(not source.traffic or (source.mode!='car' and
            route.car_stop is None and not any(isinstance(v,Transfer) or v.layer==Layer.DRIVE for v in route.steps))
            for source,route in zip(problem.sources,static.routes)):
        return static,static,static,static,nominal_overlay,upper,allowed,stops
    # Until any evidence is loaded, use the static witness to request data.
    # Do not flood the entire walking network to find a pessimistic detour
    # that merely avoids every unobserved driving arc.
    if not obs and not can_speedup:
        return static,static,static,LocalResult(None,(),0,()),nominal_overlay,upper,allowed,stops
    models=state.setdefault('models',{})
    def solved(name,model,*,arcs=None,ranges=None):
        old=models.get(name)
        key=(model.times,model.pieces,arcs,ranges)
        if old is not None and old[0]==key:return old[1]
        r=solve(name,model,arcs,ranges)
        models[name]=(key,r)
        return r
    tick=time.monotonic();verified=solved('upper',upper,arcs=allowed,ranges=stops);upper_s=time.monotonic()-tick
    tick=time.monotonic()
    shortcut=(not can_speedup and verified.routes and static.routes and not raster and not any(o.closed for o in obs.values())
              and static.travel_seconds-1e-7<=verified.travel_seconds<=static.travel_seconds+tolerance+1e-8)
    optimistic=static if shortcut or not lower.times else solved('lower',lower)
    lower_s=time.monotonic()-tick
    tick=time.monotonic()
    # Do not misrepresent the upper witness as a nominal optimum.
    if nominal_overlay.times==lower.times and nominal_overlay.pieces==lower.pieces and not shortcut:
        nominal=optimistic
    elif not costs:nominal=static
    else:
        # A verified-only subgraph may require a slower route. The
        # requested ETA model admits unobserved segments at free-flow
        # cost; compute its minimizer even when a verified upper exists.
        nominal=solved('nominal',nominal_overlay)
    nominal_s=time.monotonic()-tick
    if verified.routes and (not optimistic.routes or verified.travel_seconds+1e-7<optimistic.travel_seconds):
        raise ValueError('Inconsistent layered traffic bounds')
    _LOG.debug('TAXI PERF matching_s=%.3f topology_s=%.3f static_s=%.3f lower_s=%.3f nominal_s=%.3f upper_s=%.3f static_shortcut=%s',
               matched_s,topology_s,static_s,lower_s,nominal_s,upper_s,bool(shortcut))
    _LOG.debug('TAXI LOCAL static_s=%.3f optimistic_s=%.3f nominal_s=%s upper_s=%.3f',
               static.travel_seconds,optimistic.travel_seconds,None if nominal is None else nominal.travel_seconds,verified.travel_seconds)
    return static,optimistic,nominal,verified,nominal_overlay,upper,allowed,stops


async def refine(client,settings,run,matcher,execute,problem,profiles,*,cache_only=False,
                 allow_network=lambda:True,cancel=None,static_base=None,open_nodes=(),
                 before_fetch=None,previous_witness=(),shared_costs=None,shared_solves=None):
    """Bounded path-directed loading. One iteration may fetch a whole corridor."""
    run.pin(client,settings)
    if run.remaining is None:run.remaining=15. if run.deadline==inf else max(0.,run.deadline-client.clock())
    strategy=settings.get('traffic_strategy','hybrid')
    if strategy not in ('hybrid','raster_first','vector','raster'):raise ValueError('Invalid traffic strategy')
    green=strategy in ('hybrid','raster_first')
    memo={};state={};reason='optimality_unproven';terminal_reason=None
    if shared_costs is None:shared_costs=SharedTrafficCosts()
    tolerance=settings.get('optimization_tolerance',10.)
    graph=profiles['car'].graph
    box=await execute(lambda:graph.bbox)
    if box is not None:
        south,west,north,east=box
        margin=max(.001,360/(1<<matcher.zoom))
        def relevant(tile):
            if tile[0]!=matcher.zoom or not (0<=tile[1]<(1<<tile[0]) and 0<=tile[2]<(1<<tile[0])):return False
            s,w,n,e=xyz_bbox(*tile)
            return s<=north+margin and n>=south-margin and w<=east+margin and e>=west-margin
    else:
        def relevant(tile):return False
    if not run.traffic_started and not cache_only and strategy!='raster' and previous_witness:
        allowed_prefetch=before_fetch is None or await before_fetch(static_base)
        if allowed_prefetch:
            run.traffic_started=True
            await prefetch_witness(client,settings,run,tuple(k for k in previous_witness if k[0]=='vector' and relevant(k[1])),allow_network)
    while True:
        check_cancelled(cancel)
        vector={t:v for (k,t),v in run.snapshot.items() if k=='vector' and strategy!='raster' and relevant(t)}
        raster={t:v for (k,t),v in run.snapshot.items() if k=='raster' and strategy!='vector' and relevant(t)}
        static,optimistic,nominal,upper,overlay,upper_overlay,allowed,stops=await execute(partial(
            evaluate,problem,profiles,matcher,vector,raster,memo=memo,state=state,green=green,
            static_base=static_base,open_nodes=open_nodes,tolerance=tolerance,cancel=cancel,
            shared_costs=shared_costs,shared_solves=shared_solves))
        if upper.routes and optimistic.routes and upper.travel_seconds-optimistic.travel_seconds<=tolerance+1e-8:
            reason='local_within_tolerance';break
        if terminal_reason is not None:reason=terminal_reason;break
        obs=state['obs']
        importance=defaultdict(float);width=defaultdict(float);keys=set();wanted=set()
        for result in (optimistic,nominal,upper):
            if result is None or not result.routes:continue
            for i,(arc_keys,segments) in enumerate(path_evidence(result,problem.sources,profiles['car'])):
                keys.update(arc_keys)
                for j,d in arc_keys:
                    for tile in matcher.edge_tiles(j):
                        wanted.add(tile);importance[tile]=max(importance[tile],result.routes[i].seconds)
                for seg in segments:
                    o=obs.get((seg.edge,seg.forward))
                    if o is not None and o.state=='raster_green':
                        for tile in matcher.edge_tiles(seg.edge):width[tile]+=(o.hi-o.lo)*abs(seg.end-seg.start)
        if not wanted:reason='no_relevant_car_evidence';break
        if cache_only or not allow_network():reason='cache_only';break
        if client.disabled:reason='auth_disabled';break
        if run.requests>=run.max_requests or run.iterations>=run.max_iterations or run.remaining<=0.:
            reason='refresh_limit';break
        if strategy=='hybrid' and run.hybrid_primary_tiles is None:
            critical=[i for i,s in enumerate(problem.sources) if s.traffic and static.routes and
                      static.routes[i].seconds>=static.travel_seconds-tolerance]
            run.hybrid_primary_tiles=frozenset(t for i,(ks,_) in enumerate(path_evidence(static,problem.sources,profiles['car']))
                                              if i in critical for j,_ in ks for t in matcher.edge_tiles(j))
        order=lambda t:(-importance[t],-width[t],t)
        pending=[]
        if strategy=='vector':
            pending=[('vector',t) for t in sorted(wanted-set(vector),key=order)]
        elif strategy=='raster':
            pending=[('raster',t) for t in sorted(wanted-set(raster),key=order)]
        else:
            missing=wanted-set(vector)-set(raster)
            primary_tiles=run.hybrid_primary_tiles or frozenset()
            for t in sorted(missing,key=order):
                formats=('vector','raster') if strategy=='hybrid' and t in primary_tiles else ('raster','vector')
                kind=next((k for k in formats if (k,t) not in run.attempted_tiles),None)
                if kind is not None:pending.append((kind,t))
            # A failed primary format may use the alternate. Exhausted
            # primary tiles must not starve other relevant corridors.
            primary=[item for item in pending if item[1] in primary_tiles]
            if strategy=='hybrid' and primary:pending=primary
            if not pending:
                mandatory=set();halo=set()
                for j,d in keys:
                    o=obs.get((j,d))
                    if o is None or not known_arc(o):
                        h=set(o.raster_halo) if o is not None else set()
                        fresh_h={t for t in h if relevant(t) and t not in raster and ('raster',t) not in run.attempted_tiles}
                        if h and fresh_h==h:halo.update(h)
                        else:mandatory.update(matcher.edge_tiles(j)-set(vector))
                pending=[('vector',t) for t in sorted(mandatory,key=order) if ('vector',t) not in run.attempted_tiles]
                if not pending:pending=[('raster',t) for t in sorted(halo,key=order)]
                if not pending:
                    uncertain=sorted((t for t in wanted&set(raster)-set(vector) if ('vector',t) not in run.attempted_tiles),key=order)
                    pending=[('vector',t) for t in uncertain[:1]]
        pending=[item for item in pending if item not in run.snapshot and item not in run.attempted_tiles and relevant(item[1])]
        if not pending:reason='optimality_unproven' if upper.routes else 'unobserved_or_ambiguous_path';break
        if before_fetch is not None and not await before_fetch(optimistic if optimistic.routes else static):
            reason='osm_first';break
        run.traffic_started=True
        pending=pending[:run.max_requests-run.requests]
        run.iterations+=1
        fetched=0;terminal=False;network_s=0.
        def consume(kind,tile,entry,status,spent):
            nonlocal fetched,terminal,terminal_reason,network_s
            key=(kind,tile);run.attempted_tiles.add(key)
            network_s+=spent;run.remaining=max(0.,run.remaining-spent)
            if status not in ('cache_hit','budget_exhausted','auth_disabled','backoff','time_limit','ledger_error','cache_only'):
                run.requests+=1
            if entry is not None and key not in run.snapshot:
                if sum(v.size_bytes for v in run.snapshot.values())+entry.size_bytes>run.max_snapshot_bytes:
                    terminal_reason='refresh_limit';terminal=True;return
                run.snapshot[key]=entry;fetched+=1
            if status in ('auth_disabled','http_401','http_403','ledger_error','time_limit','budget_exhausted','backoff'):
                terminal_reason=status;terminal=True
        for offset in range(0,len(pending),3):
            check_cancelled(cancel)
            if run.remaining<=0. or run.requests>=run.max_requests or not allow_network():break
            group=pending[offset:offset+min(3,run.max_requests-run.requests)]
            if hasattr(client,'fetch_batch') and len(group)>1:
                for row in await client.fetch_batch(group,settings,remaining=run.remaining,allow_network=allow_network):consume(*row)
            else:
                for kind,tile in group:
                    if run.remaining<=0. or not allow_network() or run.requests>=run.max_requests:break
                    metrics={};started=client.clock()
                    entry,status=await client.fetch(kind,tile,settings,deadline=started+run.remaining,
                                                    metrics=metrics,allow_network=allow_network)
                    consume(kind,tile,entry,status,metrics.get('network_seconds',max(0.,client.clock()-started)))
                    if terminal:break
            if terminal or client.disabled:break
        _LOG.debug('TAXI SCHEDULER iteration=%d authorized=%d fetched=%d vector=%d raster=%d network_s=%.3f total_requests=%d',
                   run.iterations,len(pending),fetched,sum(k=='vector' for k,_ in pending),
                   sum(k=='raster' for k,_ in pending),network_s,run.requests)
        if not fetched:
            if terminal_reason is not None:reason=terminal_reason;break
            if run.remaining<=0. or run.requests>=run.max_requests or run.iterations>=run.max_iterations:
                reason='refresh_limit';break
            # A nonterminal format failure is not proof of missing road
            # evidence. Try the other permitted format on the same tile.
            if strategy in ('hybrid','raster_first') and any(
                    ('raster' if k=='vector' else 'vector',t) not in run.attempted_tiles
                    and t not in vector and t not in raster for k,t in pending):
                continue
            reason='unobserved_or_ambiguous_path';break
        # Always evaluate successful tiles even if another request failed.
    used=needed(static,problem.sources,matcher)
    expiries=tuple(v.expires for v in (*vector.values(),*raster.values())) if used else ()
    run.used_expiries=expiries
    chosen=upper if upper.routes else nominal
    used_tiles=needed(chosen,problem.sources,matcher)
    run.witness_items=tuple(('vector',t) for t in sorted(set(vector),key=lambda t:(t not in used_tiles,t))
                            if t in used_tiles or reason=='local_within_tolerance')
    return TrafficResult(static,optimistic,nominal,upper,overlay,upper_overlay,allowed,stops,reason,expiries,
                         state['obs'],state['pieces'],state['counts'],state['features'],frozenset(vector),frozenset(raster),state['problem'])
