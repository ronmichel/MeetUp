"""AP13.3a: continuous bounds across the full recovery envelope.

Separate three scopes: unrestricted physical geometry, all routes on
the loaded graph, and additive map extensions with known source edges.
A full-way tile query does not prove that no unseen way overhangs a
covered GPS ball. Never promote the third scope to an unconditional
global certificate based on tile clearance alone.
"""
from dataclasses import dataclass
from heapq import heappop, heappush
from math import inf, isfinite, nextafter

from .bounds import joint_geometric_lower_seconds
from .cancellation import check_cancelled
from .driving import CAR_CAP_KMH
from .multimodal_graph_relaxation import _distances, _index
from .routing import distance, interpolate, radius_snaps
from .search import SAFETY_M


@dataclass(frozen=True, slots=True)
class ContinuousBounds:
    global_seconds: float
    loaded_seconds: float
    graph_seconds: float
    conditional_seconds: float
    outside_seconds: float
    road_cap_mps: float
    settled: int
    graph_reason: str
    outside_reason: str


def _air(points,caps,free):
    return max(0.,joint_geometric_lower_seconds(points,caps,free)-.01/min(v for v in caps if v))


def _road_cap(car,limit,cancel,*,traffic=False):
    """Upper bound on every static arc speed; no index construction.

    Traffic-enabled bounds use each arc's modeled speed ceiling instead
    of the static baseline. Large profiles retain the physical cap.
    """
    cap=CAR_CAP_KMH/3.6*(1.+1e-9)
    if len(car.arcs)>limit:return cap
    cache_key='_joint_traffic_speed_cap' if traffic else '_joint_static_speed_cap'
    cached=vars(car).get(cache_key)
    if cached is not None:return cached
    speed=0.
    for i,a in enumerate(car.arcs):
        if i&1023==0:check_cancelled(cancel)
        if not isfinite(a.length) or a.length<0 or a.base_time_s<=0 or not isfinite(a.base_time_s):
            return cap
        speed=max(speed,a.length/(a.traffic_floor_s if traffic else a.base_time_s))
    # No rounding down, even for an exactly integral speed limit.
    speed=nextafter(speed*(1.+1e-9),inf)
    if speed>cap: return speed
    car.__dict__[cache_key]=speed
    return speed


def _hypotheses(plan):
    """Collect strict GPS choices from all examined static attempts.

    Normal strict roots are immutable even if a later attempt enlarges
    the walking/target domain. An absent record is not an empty result.
    """
    rows={}
    for b in plan.branches:
        domain=b.reference.domain
        if domain is None:continue
        for h in domain.strict_hypotheses:
            # Car compares its wider configured GPS domain while native
            # Taxi freezes the normal domain. Their normal-radius results
            # need not agree even on the same immutable graph.
            key=h.source_index,b.reference_modes[h.source_index],h.radius
            previous=rows.get(key)
            if previous is not None and previous.projections!=h.projections:
                # The same immutable profile/radius should be deterministic.
                raise ValueError('Inconsistent strict GPS hypotheses')
            rows[key]=h
    return rows


def _actual_free(h,radius):
    if h is None:return radius
    return min(radius,max((d+SAFETY_M for _,_,d in h.projections),default=0.))


def _loaded_geometry(plan,points,modes,foot,normal,car_expanded,target,road_cap):
    caps=tuple(v if m=='walking' else max(v,road_cap) for m,v in zip(modes,foot))
    full_points=points+(() if target is None else (target,))
    full_caps=caps+(() if target is None else (0.,))
    roots=_hypotheses(plan);bounds=[]
    for row in plan.configurations:
        free=[]
        for i,m in enumerate(row):
            h=roots.get((i,m,normal[i]))
            if m=='walking':r=0.
            elif m=='taxi':r=_actual_free(h,normal[i])
            elif h is not None and h.projections:r=_actual_free(h,normal[i])
            else:r=_actual_free(roots.get((i,m,car_expanded[i])),car_expanded[i])
            free.append(r)
        if target is not None:free.append(0.)
        bounds.append(_air(full_points,full_caps,tuple(free)))
    return min(bounds,default=0.),caps


def _loaded_source_domains(plan,modes,normal,expanded,car_expanded):
    """Union of all conditional start domains on THIS frozen graph.

    A recorded nonempty normal Car choice cannot be replaced by wider
    recovery. Missing hypotheses (including compacted/deferred rows)
    retain the whole permitted radius, never the winner's attachments.
    Native Taxi has a distinct, frozen normal vehicle hypothesis.
    Walking alternatives retain their full physical access radius.
    """
    known=_hypotheses(plan)
    rows=[]
    for i,mode in enumerate(modes):
        domains=[]
        if mode in ('walking','taxi'):
            domains.append(('walking',expanded[i],None))
        if mode in ('car','taxi'):
            wide=max(expanded[i] if mode=='car' else normal[i],car_expanded[i])
            h=known.get((i,'car',normal[i]))
            if h is not None and h.projections:
                domains.append(('car',normal[i],h.projections))
            elif h is not None and wide==normal[i]:
                domains.append(('car',wide,h.projections))
            else:
                # A wider Car attempt can establish a missing root.
                # Without the normal record do not infer its absence.
                wider=known.get((i,'car',wide)) if h is not None else None
                domains.append(('car',wide,wider.projections if wider is not None else None))
        if mode=='taxi':
            h=known.get((i,'taxi',normal[i]))
            domains.append(('car',normal[i],h.projections if h is not None else None))
        rows.append(tuple(domains))
    return tuple(rows)


def _time_index(profile,*,walking_speed=None,traffic=False):
    """Undirected time relaxation on existing indices, no graph copy.

    All participants may use the fastest walking speed and every road,
    even in the wrong direction. Parallel modes on the same physical
    segment may switch anywhere; the cheapest full-edge rate represents
    every such fractional traversal. Missing arc rows relax to zero.
    """
    graph=profile.graph
    incidence=vars(graph).get('incidence')
    by_edge=vars(profile).get('by_edge')
    if incidence is None or by_edge is None:return None
    def neighbors(u):
        for j in incidence.get(u,()):
            e=graph.edges[j]
            if walking_speed is not None:
                seconds=e.length/walking_speed
            else:
                seconds=min((a.base_time_s for a in by_edge.get(j,())),default=0.)
                if traffic:
                    # CostOverlay accepts any physical-cap-compliant rate,
                    # not only the more restrictive modeled TomTom floor.
                    seconds=min(seconds,e.length/(CAR_CAP_KMH/3.6))
            yield (e.v if e.u==u else e.u),max(0.,seconds*(1.-1e-9))
    return neighbors


def _weighted_floor(indices,groups,end,budget,cancel):
    """Pairwise metric times <= 2*T; fixed-target metric times <= T."""
    if end is not None:
        ds,used,done=_distances(indices,end,tuple(g.__contains__ for g in groups),budget,cancel)
        return max(ds),used,done
    lower=0.;used=0;complete=True
    for i,group in enumerate(groups[:-1]):
        allocation=(budget-used+len(groups)-i-2)//(len(groups)-i-1)
        ds,n,done=_distances(indices,group,tuple(g.__contains__ for g in groups[i+1:]),allocation,cancel)
        used+=n;complete&=done
        lower=max(lower,*(max(0.,nextafter(d*.5,-inf)) if isfinite(d) else inf for d in ds))
    return lower,used,complete


def _union_graph(profiles,points,radii,target,target_radius,caps,*,budget,max_roots,cancel,
                 weighted_budget=0,foot=None,traffic=False,source_domains=None):
    """Drop all connector costs and restrictions, not entire route choices.

    Include both endpoints of EVERY edge within an outward-expanded GPS
    ball in BOTH profiles, not just the selected or feasible branch's
    attachments. Thus a change of recovery stage, an unexamined branch,
    or a new continuous transfer inside the loaded graph cannot invalidate
    this bound. A fixed target relaxes to all potential parking/walk edges.
    """
    if not budget:return 0.,0,'work_limit'
    ps=tuple(profiles[k] for k in ('walking','car'))
    indices=tuple(_index(p,False) for p in ps)
    if any(i is None for i in indices) or any('spatial_index' not in vars(p.graph) for p in ps):
        return 0.,0,'index_unavailable'
    def roots(point,radius,domains=None):
        result=set()
        if domains is None:domains=(('walking',radius,None),('car',radius,None))
        for name,r,projections in domains:
            check_cancelled(cancel)
            p=profiles[name]
            choices=(radius_snaps(p.graph,point,r+SAFETY_M,physical_connector=False)
                     if projections is None else projections)
            for j,_,_ in choices:
                e=p.graph.edges[j];result.update((e.u,e.v))
                if len(result)>max_roots:return None
        return result
    groups=tuple(roots(p,r,None if source_domains is None else source_domains[i])
                 for i,(p,r) in enumerate(zip(points,radii)))
    if any(not g for g in groups):return 0.,0,'root_domain_unavailable'
    end=None
    if target is not None:
        end=roots(target,target_radius)
        if not end:return 0.,0,'target_domain_unavailable'
        # The relaxation is undirected. One reverse search from the
        # complete target endpoint set simultaneously bounds every source.
        ds,used,complete=_distances(indices,end,tuple(g.__contains__ for g in groups),budget,cancel)
        lower=max(max(0.,nextafter(d/v,-inf)) if isfinite(d) else inf for d,v in zip(ds,caps))
    else:
        used=0;lower=0.;complete=True
        for i,group in enumerate(groups[:-1]):
            targets=tuple(g.__contains__ for g in groups[i+1:])
            speeds=tuple(caps[i]+v for v in caps[i+1:])
            allocation=(budget-used+len(groups)-i-2)//(len(groups)-i-1)
            ds,n,done=_distances(indices,group,targets,allocation,cancel)
            used+=n;complete&=done
            lower=max(lower,*(max(0.,nextafter(d/v,-inf)) if isfinite(d) else inf for d,v in zip(ds,speeds)))
    # Keep the heterogeneous distance/cap bound intact. A second,
    # independently bounded time metric uses exactly the SAME root sets.
    # No extra radius scans or persistent regional index.
    if weighted_budget and foot and isfinite(lower):
        weighted=(_time_index(ps[0],walking_speed=max(foot)),_time_index(ps[1],traffic=traffic))
        if all(i is not None for i in weighted):
            value,n,done=_weighted_floor(weighted,groups,end,weighted_budget,cancel)
            lower=max(lower,value);used+=n;complete&=done
    return lower,used,'complete' if complete else 'work_limit'


def _via(points,caps,free,target,mid,radius):
    ds=tuple(max(0.,distance(p,mid)-r-radius-SAFETY_M) for p,r in zip(points,free))
    if target is not None:
        rest=max(0.,distance(target,mid)-radius-SAFETY_M)
        return min((d+rest)/v for d,v in zip(ds,caps))
    return min(max(d/v,*((d+ds[j])/(v+caps[j]) for j in range(len(ds)) if j!=i))
               for i,(d,v) in enumerate(zip(ds,caps)))


def _segment_via(points,caps,free,target,a,b,*,ceiling=inf,max_splits=4,cancel=None):
    """Cover the full arc with smaller spherical balls, best bound first.

    Each child is itself a lower bound over its entire subarc. Retain the
    parent floor in both children. At any stop the minimum leaf floor is
    valid over the full original arc, even with no subdivision budget.
    This is geometry only: no new routable point or snap is introduced.
    """
    def leaf(lo,hi,left,right,parent=0.):
        length=distance(left,right)
        mid=interpolate(left,right,.5)
        bound=max(parent,_via(points,caps,free,target,mid,length*.5+SAFETY_M))
        return bound,lo,hi,left,right,mid,length
    heap=[leaf(0.,1.,a,b)]
    used=0
    while used<max_splits and heap[0][0]<ceiling and heap[0][-1]>100.:
        check_cancelled(cancel)
        lower,lo,hi,left,right,mid,_=heappop(heap)
        cut=(lo+hi)*.5
        heappush(heap,leaf(lo,cut,left,mid,lower))
        heappush(heap,leaf(cut,hi,mid,right,lower))
        used+=1
    return heap[0][0],used


def _outside(profiles,points,caps,free,target,open_nodes,*,clean,max_open,max_edges,cancel,
             max_splits=1024):
    """Geometric first-new-incidence bound, WITHOUT finite prefix labels.

    Under the full-way additive premise, a new way can attach at an
    open known node or in a physical segment with two open endpoints.
    Enclose each entire spherical arc in a midpoint ball. Do not use
    a boundary-crossing bound alone: full ways may overhang query boxes.
    This covers known-source-edge paths only; unseen GPS roots remain
    separately unresolved. On incomplete work return zero, never inf.
    """
    if not clean or open_nodes is None:return 0.,'unsealed_map'
    if len(open_nodes)>max_open:return 0.,'open_node_budget'
    opens=set(open_nodes);value=inf
    if not opens:return inf,'complete'
    graphs=tuple(profiles[k].graph for k in ('walking','car'))
    # Only use a complete, already materialized edge-incidence index.
    # Directed arc adjacency can omit a physical edge without legal arcs.
    # Small unindexed profiles keep the old exhaustive fallback.
    indices=tuple(vars(g).get('incidence') for g in graphs)
    fallback=sum(len(g.edges) for g,idx in zip(graphs,indices) if idx is None)
    if fallback>max_edges:return 0.,'open_edge_budget'
    for i,(_,p) in enumerate(open_nodes):
        if i&127==0:check_cancelled(cancel)
        value=min(value,_via(points,caps,free,target,p,0.))
        if not value:return 0.,'complete'
    # The budget counts actual edge visits, including the cheap checks
    # of incident edges leading back inside the map. A partial minimum
    # is NOT a lower bound over the complete unknown-attachment domain.
    used=0
    def incident_edges(g,idx):
        if idx is None:
            yield from g.edges
        else:
            for i,(u,p) in enumerate(open_nodes):
                if i&127==0:check_cancelled(cancel)
                if g.nodes.get(u)!=p:continue
                for j in idx.get(u,()):
                    yield g.edges[j]
    # Avoid counting the same geometric segment twice in the expensive
    # spherical calculations; budget all visits even when deduplicated.
    seen=set();splits_left=max_splits
    for g,idx in zip(graphs,indices):
        for e in incident_edges(g,idx):
            if used>=max_edges:return 0.,'open_edge_budget'
            if used&255==0:check_cancelled(cancel)
            used+=1
            a,b=g.nodes[e.u],g.nodes[e.v]
            if (e.u,a) not in opens or (e.v,b) not in opens:continue
            key=frozenset((a,b))
            if key in seen:continue
            seen.add(key)
            bound,n=_segment_via(points,caps,free,target,a,b,ceiling=value,
                                 max_splits=min(4,splits_left),cancel=cancel)
            splits_left-=n
            value=min(value,bound)
            if not value:return 0.,'complete'
    return value,'complete'


def continuous_domain_bounds(profiles,plan,points,modes,foot,normal,expanded,car_expanded,*,
                             target_point=None,clean=False,open_nodes=None,physical_geometry=False,
                             max_arcs=200000,max_settled=8192,max_roots=8192,max_open=8192,
                             max_edges=100000,max_weighted_settled=4096,max_outside_splits=1024,
                             max_gps_settled=4096,
                             cancel=None,traffic=False):
    """Bounds for all stages, continuous transfers and deferred branches.

    global_seconds remains remapping-safe physical geometry. loaded_seconds
    applies to the actual loaded OSM profile and all its conditional
    recovery choices. conditional_seconds also permits new incidence
    with known source edges, any full-radius GPS root on those edges,
    unchanged existing lengths/cost floors and a complete open index.
    It does NOT assume that the current strict root persists on expansion.
    These scopes are not interchangeable.
    """
    if any(type(n) is not int or n<0 for n in (max_arcs,max_settled,max_roots,max_open,max_edges,max_weighted_settled,max_outside_splits,max_gps_settled)):
        raise ValueError('Invalid continuous bound budget')
    points=tuple(map(tuple,points));modes=tuple(modes);foot=tuple(foot)
    normal=tuple(normal);expanded=tuple(expanded);car_expanded=tuple(car_expanded)
    target=None if target_point is None else tuple(target_point)
    n=len(points);size=n+int(target is not None)
    if not 1<=n<=4 or (target is None and n<2) or len(modes)!=n or len(foot)!=n or len(normal)!=size or len(expanded)!=size or len(car_expanded)!=n:
        raise ValueError('Invalid continuous bound dimension')
    if not physical_geometry:
        return ContinuousBounds(0.,0.,0.,0.,0.,CAR_CAP_KMH/3.6,0,'nonmetric_model','nonmetric_model')
    check_cancelled(cancel)
    global_floor=plan.global_lower_seconds
    physical_caps=tuple(v if m=='walking' else max(v,CAR_CAP_KMH/3.6*(1.+1e-9)) for m,v in zip(modes,foot))
    road_cap=_road_cap(profiles['car'],max_arcs,cancel,traffic=traffic)
    actual_air,caps=_loaded_geometry(plan,points,modes,foot,normal,car_expanded,target,road_cap)
    radii=tuple(max(expanded[i],car_expanded[i]) for i in range(n))
    free=tuple(r if m in ('car','taxi') else 0. for m,r in zip(modes,radii))
    # This search consumes existing spatial/adjacency indices only and
    # has its own settled/root limits. The separate edge-visit limit
    # below is for the outside-incidence proof.
    graph,settled,reason=_union_graph(profiles,points,radii,target,expanded[-1] if target is not None else None,
                                   caps,budget=max_settled,max_roots=max_roots,cancel=cancel,
                                   weighted_budget=max_weighted_settled,foot=foot,traffic=traffic)
    # Strict/current root selection is not stable under map expansion.
    # Preserve the full-envelope bound for the known-source extension
    # scope. Tighten only the loaded scope, on a separate small budget.
    extension_graph=graph
    if max_settled and max_gps_settled and isfinite(graph) and reason not in (
            'index_unavailable','root_domain_unavailable','target_domain_unavailable'):
        domains=_loaded_source_domains(plan,modes,normal,expanded,car_expanded)
        tight,n,tight_reason=_union_graph(profiles,points,radii,target,
                 expanded[-1] if target is not None else None,caps,
                 budget=(max_gps_settled+1)//2,weighted_budget=max_gps_settled//2,
                 foot=foot,traffic=traffic,max_roots=max_roots,cancel=cancel,
                 source_domains=domains)
        settled+=n
        if tight>graph:
            graph=tight;reason='gps_domain_'+tight_reason
    best=plan.best
    if best is not None:
        upper=best.lifted.result.travel_seconds
        # A diagnostic must fail closed if a relaxed graph or a speed
        # premise disagrees with a known real witness. Never publish an
        # infinite local bound against a finite route.
        if graph>upper+1e-6:
            graph=0.;extension_graph=0.;reason='inconsistent_with_witness'
        if actual_air>upper+1e-6:
            actual_air=global_floor;caps=physical_caps
            graph=0.;extension_graph=0.;reason='inconsistent_speed_or_gps_model'
    full_points=points+(() if target is None else (target,))
    full_caps=caps+(() if target is None else (0.,))
    full_free=free+(() if target is None else (0.,))
    # Future strict roots may differ even on known edges. Do not reuse
    # actual_air for the additive-extension scope.
    full_loaded=max(extension_graph,_air(full_points,full_caps,full_free))
    outside,outside_reason=_outside(profiles,points,physical_caps,free,target,open_nodes,
                                  clean=clean,max_open=max_open,max_edges=max_edges,cancel=cancel,
                                  max_splits=max_outside_splits)
    return ContinuousBounds(global_floor,max(global_floor,actual_air,graph),graph,
                            max(global_floor,min(full_loaded,outside)),outside,road_cap,
                            settled,reason,outside_reason)
