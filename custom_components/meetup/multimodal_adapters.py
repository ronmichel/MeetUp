"""Experimental adapters: local route display and conditional model bounds.

These functions are deliberately not connected to the production coordinator.
Their premises must be established by the map/traffic provider adapters.
"""
from dataclasses import dataclass,field,replace
from math import inf,isfinite
from .cancellation import check_cancelled
from .driving import CostOverlay,choices,strict_gps_choices,car_attachment_choices
from .multimodal import Attachment,Source,Layer,Segment,Transfer,solve_local
from .routing import distance,interpolate,SnapError
from .route_geometry import line


def _projection(profile,attachment):
    e=profile.graph.edges[attachment.edge]
    return interpolate(profile.graph.nodes[e.u],profile.graph.nodes[e.v],attachment.fraction)


def route_features(profiles,source,route,origin,destination,*,zone_approach=None,cancel=None):
    """Render the actual layer witness; GPS connectors remain separate."""
    car_start=source.mode=='car' or route.start.layer==Layer.DRIVE
    initial=profiles['car' if car_start else 'walking']
    start=_projection(initial,route.start)
    out=[]
    def add(points,mode,**kw):
        feature=line(points,mode,**kw)
        if feature is not None:out.append(feature)
    add((origin,start),'snap',charged=not car_start,purpose='gps_correction' if car_start else 'walking_access')
    points=[start]
    active=Layer.DRIVE if car_start else Layer.WALK_ACCESS
    def flush():
        add(points,'car' if active==Layer.DRIVE else 'foot',
            purpose='driving' if active==Layer.DRIVE else 'walking_access' if active==Layer.WALK_ACCESS else 'walking_egress')
    for n,step in enumerate(route.steps):
        if n&255==0:check_cancelled(cancel)
        if isinstance(step,Transfer):
            if step.before!=active:raise ValueError('Invalid layer witness')
            flush()
            active=step.after
            points=[points[-1]]
            continue
        if not isinstance(step,Segment) or step.layer!=active:raise ValueError('Invalid segment witness')
        p=profiles['car' if active==Layer.DRIVE else 'walking']
        e=p.graph.edges[step.edge]
        a,b=p.graph.nodes[e.u],p.graph.nodes[e.v]
        first,last=interpolate(a,b,step.start),interpolate(a,b,step.end)
        if distance(points[-1],first)>1e-4:raise ValueError('Disconnected segment witness')
        if last!=points[-1]:points.append(last)
    flush()
    if route.target is not None:
        car_target=source.mode=='car' or route.target.layer==Layer.DRIVE
        target=_projection(profiles['car' if car_target else 'walking'],route.target)
        if distance(points[-1],target)>1e-4:raise ValueError('Disconnected target witness')
        if zone_approach is not None and car_target:
            geometry=zone_approach.geometry(route.target.edge,route.target.fraction)
            if geometry is None:raise ValueError('Missing mapped zone egress')
            out.extend(geometry)
        else:add((target,destination),'snap',purpose='walking_egress')
    elif distance(points[-1],destination)>1e-4:raise ValueError('Disconnected meeting witness')
    return out


def first_attachment_lower(result, origins, speed_caps, *, free_start_m=None, fixed_target=None,
                           sealed=False,scores=None):
    """Lower bound on *routes using new roads*, conditional on sealed snaps.

    Caller must independently establish clean, monotonically additive OSM
    topology, complete frontier nodes (including possible new transfers),
    admissible speed caps and sealed start/target attachment choices.
    A first new arc or transfer must attach at a supplied open node.
    No certification is returned for unsealed or inconsistent domains.
    """
    if not sealed:return None
    origins=tuple(origins);caps=tuple(speed_caps)
    free=tuple(0. for _ in origins) if free_start_m is None else tuple(free_start_m)
    if len(origins)!=len(caps) or len(free)!=len(caps) or any(not isfinite(v) or v<=0 for v in caps) or any(not isfinite(v) or v<0 for v in free):
        raise ValueError('Invalid geographic bound metadata')
    if fixed_target is None and len(origins)<2:raise ValueError('Missing mobile sources')
    values=[inf]*len(origins)
    from .graph_bounds import OpenNodeIndex
    for _,p,labels in result.boundary:
        if len(labels)!=len(origins):raise ValueError('Boundary dimension mismatch')
        air=[max(0.,distance(p,q)-d) for q,d in zip(origins,free)]
        for i,t in enumerate(labels):
            if not isfinite(t):continue
            if fixed_target is not None:
                bound=t+distance(p,fixed_target)/caps[i]
            else:
                bound=max(t,*( (caps[i]*t+air[j])/(caps[i]+caps[j])
                               for j in range(len(origins)) if j!=i))
            values[i]=min(values[i],bound)
            for row in OpenNodeIndex.rank_targets(p,scores):row[i]=min(row[i],bound)
    return tuple(values)


@dataclass(frozen=True,slots=True)
class FrozenPair:
    lower: object
    upper: object

    @property
    def local_gap(self):
        if not (self.lower.routes and self.upper.routes):return None
        return max(0.,self.upper.travel_seconds-self.lower.travel_seconds)


def frozen_pair(profiles,sources,*,lower_overlay=None,upper_overlay=None,upper_allowed_arcs,
                upper_stop_ranges=None,interior_transfers=False,cancel=None,**kwargs):
    """Conditional local lower/upper pair on the same explicit attachments.

    The provider must supply proven lower/upper piece rates and an exhaustive
    lower transfer domain, and verify all upper allowed arcs/stop intervals.
    This checks pointwise ordering on retained arcs, never interprets nominal
    traffic observations as certified. Does not certify unobserved map tiles.
    """
    sources=tuple(sources)
    car=profiles['car']
    lower=CostOverlay(car) if lower_overlay is None else lower_overlay
    upper=CostOverlay(car) if upper_overlay is None else upper_overlay
    if lower.profile is not car or upper.profile is not car:raise ValueError('Overlay profile mismatch')
    allowed=frozenset(upper_allowed_arcs)
    if not allowed<=car.arc_by_key.keys():raise ValueError('Unknown allowed arc')
    # Unknown arcs are removed only in the upper model. Compare all changed
    # piecewise rates at the common partition, not just whole-edge averages.
    changed=set(lower.times)|set(upper.times)
    for n,key in enumerate(changed & allowed):
        if n&255==0:check_cancelled(cancel)
        base=car.base_times[key]
        lo=lower.pieces.get(key,((0.,1.,lower.times.get(key,base)),))
        hi=upper.pieces.get(key,((0.,1.,upper.times.get(key,base)),))
        if any(a_rate>b_rate for a_l,a_r,a_rate in lo for b_l,b_r,b_rate in hi
               if min(a_r,b_r)>max(a_l,b_l)):
            raise ValueError('Lower costs exceed upper costs')
    # The lower and upper must share the exact same finite transfer domain.
    if interior_transfers:
        from .multimodal_split import SplitTopology,candidate_transfers
        candidates=candidate_transfers(profiles,sources,target_attachments=kwargs.get('target_attachments'),
                                      overlays=(lower,upper),stop_ranges=(upper_stop_ranges,),cancel=cancel)
        topology=SplitTopology(profiles,candidates,cancel=cancel)
        run=topology.solve
    else:
        def run(sources,**kw):return solve_local(profiles,sources,**kw)
    low=run(sources,overlay=lower,cancel=cancel,**kwargs)
    if low.routes and all(not source.traffic or (source.mode!='car' and
            not any(isinstance(v,Transfer) or v.layer==Layer.DRIVE for v in route.steps))
            for source,route in zip(sources,low.routes)):
        # Traffic only changes car costs and eligibility. A lower optimum
        # requiring no traffic-controlled car arc or transfer is already
        # a feasible upper witness; no second search is needed.
        return FrozenPair(low,low)
    high=run(sources,overlay=upper,allowed_arcs=allowed,
             stop_ranges=upper_stop_ranges,cancel=cancel,**kwargs)
    if high.routes and (not low.routes or low.travel_seconds>high.travel_seconds+1e-7):
        raise ValueError('Inconsistent local bound pair')
    return FrozenPair(low,high)


@dataclass(frozen=True,slots=True)
class LocalProblem:
    """Immutable GPS projection model, prior to map/snap recovery proof."""
    sources: tuple
    origins: tuple
    target_point: tuple | None
    target_attachments: tuple | None
    competing_components: tuple
    geometric: bool = False
    target_approaches: tuple = ()

    def with_traffic_targets(self,overlays=(),stop_ranges=None,*,cancel=None):
        """Unite mapped zone egress candidates across all compared models.

        Provider cut positions are not free straight-line connectors. A
        cut contributes only when ZoneApproach supplies a real pedestrian
        witness inside the existing target domain. No radius is changed.
        """
        if self.target_point is None or not any(self.target_approaches):return self
        cuts={}
        for overlay in overlays:
            if overlay is None:continue
            for n,((j,_),rows) in enumerate(overlay.pieces.items()):
                if n&255==0:check_cancelled(cancel)
                cuts.setdefault(j,set()).update(f for lo,hi,_ in rows for f in (lo,hi) if 0.<f<1.)
        for n,(j,rows) in enumerate((stop_ranges or {}).items()):
            if n&255==0:check_cancelled(cancel)
            cuts.setdefault(j,set()).update(f for lo,hi in rows for f in (lo,hi) if 0.<f<1.)
        if not any(cuts.values()):return self
        sources=list(self.sources);targets=list(self.target_attachments);changed=False
        for i,(source,approach) in enumerate(zip(sources,self.target_approaches)):
            if approach is None or not source.traffic or not any(cuts.get(j) for j in approach.road_edges):continue
            choices=approach.choices(extra_fractions=lambda j:cuts.get(j,()),cancel=cancel)
            original=targets[i] if source.mode=='car' else source.car_targets
            by_position={(a.edge,a.fraction):a for a in original}
            for j,f,d in choices:
                if (j,f) not in by_position:
                    by_position[j,f]=Attachment(j,f,d/source.walking_mps,Layer.DRIVE if source.mode=='taxi' else None,True)
                    changed=True
            rows=tuple(by_position.values())
            if source.mode=='car':targets[i]=rows
            else:sources[i]=replace(source,car_targets=rows)
        return replace(self,sources=tuple(sources),target_attachments=tuple(targets)) if changed else self

    def solve(self,profiles,*,overlay=None,interior_transfers=True,cancel=None,**kwargs):
        kwargs.setdefault('geometric',self.geometric)
        if interior_transfers and any(s.mode=='taxi' for s in self.sources):
            from .multimodal_split import SplitTopology,candidate_transfers
            candidates=candidate_transfers(profiles,self.sources,target_attachments=self.target_attachments,
                                           overlays=(overlay,),stop_ranges=(kwargs.get('stop_ranges'),),cancel=cancel)
            return SplitTopology(profiles,candidates,cancel=cancel).solve(
                self.sources,target_point=self.target_point,target_attachments=self.target_attachments,
                overlay=overlay,cancel=cancel,**kwargs)
        return solve_local(profiles,self.sources,target_point=self.target_point,target_attachments=self.target_attachments,
                           overlay=overlay,cancel=cancel,**kwargs)


def prepare_local_problem(profiles,points,modes,walking_mps,snap_radii,*,traffic_sources=(),
                          target_point=None,target_radius=None,alternative_walk=False,
                          strict_starts=None,zone_cache=None,cancel=None):
    """Use existing obstacle-safe snap helpers, not a new snap heuristic.

    Fixed target is external to the mobile sources. Pure Car retains the
    nearest public main-network correction without a charged start walk.
    Taxi starts on the walking network, then has no walking distance cap.
    The returned model does NOT certify snap/coverage or perform recovery.
    """
    points=tuple(map(tuple,points));modes=tuple(modes);walking_mps=tuple(walking_mps);radii=tuple(snap_radii)
    if not len(points)==len(modes)==len(walking_mps)==len(radii) or any(
            not isfinite(v) or v<=0 for v in walking_mps) or any(not isfinite(r) or r<0 for r in radii):
        raise ValueError('Invalid attachment parameters')
    if target_point is not None:
        target_point=tuple(target_point)
        if target_radius is None or not isfinite(target_radius) or target_radius<0:raise ValueError('Invalid target radius')
    sources=[];targets=[];competing=[];approaches=[]
    if zone_cache is None:zone_cache={}
    traffic=frozenset(traffic_sources)
    strict_starts=strict_starts or {}
    for i,(p,mode,v,radius) in enumerate(zip(points,modes,walking_mps,radii)):
        check_cancelled(cancel)
        if mode not in ('walking','car','taxi'):raise ValueError('Invalid source mode')
        profile=profiles['car' if mode=='car' else 'walking']
        car_starts=()
        if mode=='taxi':
            direct,car_components=(strict_starts[i] if i in strict_starts else strict_gps_choices(profiles['car'],p,radius))
            car_starts=tuple(Attachment(j,f,0.,Layer.DRIVE) for j,f,_ in direct)
        try:
            if mode=='car':
                found,components=(strict_starts[i] if i in strict_starts else strict_gps_choices(profile,p,radius))
            else:
                alternatives=alternative_walk if isinstance(alternative_walk,bool) else i in alternative_walk
                found=choices(profile,p,radius,all_snaps=alternatives,
                              endpoint_edges=profile.by_edge if alternatives else ())
                components=car_components if mode=='taxi' else ()
        except ValueError as exc:
            if not car_starts:raise SnapError(i,str(exc)) from exc
            found=();components=car_components
        if not found and not car_starts:raise SnapError(i,'No admissible starting projection')
        starts=tuple(Attachment(j,f,0. if mode=='car' else d/v) for j,f,d in found)
        sources.append(Source(mode,v,starts,i in traffic,car_starts=car_starts))
        competing.append(frozenset(components))
        if target_point is not None:
            approach=None;car_found=();found=()
            if mode in ('car','taxi') and 'walking' in profiles:
                from .zone_approach import get_approach
                approach=get_approach(profiles['car'],profiles['walking'].graph,target_point,target_radius,zone_cache,cancel=cancel)
                gps_rows=car_starts if mode=='taxi' else starts
                gps_cuts={}
                for a in gps_rows:gps_cuts.setdefault(a.edge,set()).add(a.fraction)
                car_found=approach.choices(extra_fractions=lambda j:gps_cuts.get(j,()),cancel=cancel)
            try:
                if mode=='car':
                    found=car_found if approach is not None else car_attachment_choices(profile,target_point,target_radius,target=True)
                else:
                    found=choices(profile,target_point,target_radius,all_snaps=True,endpoint_edges=profile.by_edge)
            except ValueError as exc:
                if mode!='taxi' or not car_found:raise SnapError(len(points),str(exc)) from exc
            if mode=='taxi' and car_found:
                sources[-1]=replace(sources[-1],car_targets=tuple(Attachment(j,f,d/v,Layer.DRIVE,True) for j,f,d in car_found))
            if not found and not (mode=='taxi' and car_found):raise SnapError(len(points),'No admissible target projection')
            targets.append(tuple(Attachment(j,f,d/v,None,mode=='car' and approach is not None) for j,f,d in found))
            approaches.append(approach)
    return LocalProblem(tuple(sources),points,target_point,tuple(targets) if target_point is not None else None,
                        tuple(competing),True,tuple(approaches))


def layered_attachment_lower(profiles,result,origins,speed_caps,*,taxi_indices,
                             free_start_m=None,fixed_target=None,sealed=False,cancel=None):
    """First-attachment bound including potentially new interior transfers.

    An additive OSM snapshot can introduce a parallel way with the same
    endpoint IDs, making a formerly walking-only/car-only physical segment
    a transfer segment. First attachment need not then be at a node.
    If at least one endpoint was strictly covered, the incident way would
    already be known under the full-way query premise. Otherwise enclose
    the ENTIRE old segment and lower-bound every possible interior entry.

    Only applicable when the caller has independently established all
    assumptions of first_attachment_lower, *including* complete original
    open-node index and strictly-covered incident-way completeness. The
    old known arcs/rules and relaxed cost model must remain valid lower
    bounds as coverage expands. No proof on conflicting or unsealed data.
    """
    if not sealed:return None
    origins=tuple(origins);caps=tuple(speed_caps)
    free=tuple(0. for _ in origins) if free_start_m is None else tuple(free_start_m)
    values=list(first_attachment_lower(result,origins,caps,free_start_m=free,
                                       fixed_target=fixed_target,sealed=True))
    taxis=frozenset(taxi_indices)
    if any(type(i) is not int or not 0<=i<len(origins) for i in taxis):
        raise ValueError('Invalid taxi indices')
    if not taxis:return tuple(values)
    from .routing import unit_vector
    from .graph_bounds import _arc_box,_box_distance
    opens={(node,p) for node,p,_ in result.boundary if node>=0}
    vectors=tuple(unit_vector(p) for p in origins)
    target=unit_vector(fixed_target) if fixed_target is not None else None
    seen=set()
    for profile in profiles.values():
        graph=profile.graph
        for n,e in enumerate(graph.edges):
            if n&255==0:check_cancelled(cancel)
            if e.u<0 or e.v<0:continue
            u,v=sorted((e.u,e.v))
            a,b=graph.nodes[u],graph.nodes[v]
            if (u,a) not in opens or (v,b) not in opens:continue
            key=(u,v,a,b)
            if key in seen:continue
            seen.add(key)
            box=_arc_box(unit_vector(a),unit_vector(b))
            air=tuple(max(0.,_box_distance(vector,box)-d) for vector,d in zip(vectors,free))
            for i in taxis:
                prefix=air[i]/caps[i]
                if target is not None:
                    bound=prefix+_box_distance(target,box)/caps[i]
                else:
                    bound=max(prefix,*((caps[i]*prefix+air[j])/(caps[i]+caps[j])
                                      for j in range(len(origins)) if j!=i))
                values[i]=min(values[i],bound)
    return tuple(values)



@dataclass(frozen=True,slots=True)
class GeographicProof:
    """Conservative bounds in the stated local transfer/OSM model."""
    lower_seconds: float
    outside_seconds: float
    snap_covered: bool
    frontier_pending: bool
    reason: str
    frontier: tuple = ()
    frontier_scores: dict = field(default_factory=dict)


def geographic_proof(profiles,problem,static,coverage,candidates,speed_caps,snap_radii,
                     *,clean,upper_seconds=inf,open_nodes=None,cancel=None):
    """Combine static local and geographic bounds; never certify nominal traffic.

    All radii are full modeled domains, including the fixed target if present.
    The existing tile bounds use full geometric speed caps and an explicit
    uncharged correction radius for strict Car. Interior first attachments
    on overhanging ways can bypass a tile boundary: include them separately,
    even for a newly eligible meeting edge of a non-taxi participant.
    """
    from .bounds import geometric_lower_seconds
    from .search import SAFETY_M,strictly_covered
    check_cancelled(cancel)
    sources=problem.sources
    speed_caps=tuple(speed_caps)
    points=problem.origins+(() if problem.target_point is None else (problem.target_point,))
    speeds=tuple(speed_caps)+(() if problem.target_point is None else (0.,))
    radii=tuple(snap_radii)
    if len(radii)!=len(points) or len(speeds)!=len(points):
        raise ValueError('Invalid proof dimension')
    if any(not isfinite(r) or r<0 for r in radii) or any(not isfinite(v) or v<=0 for v in speed_caps):
        raise ValueError('Invalid proof domain')
    free=tuple(r if s.mode=='car' or (s.mode=='taxi' and problem.geometric) else 0. for s,r in zip(sources,radii))
    free_full=free+(() if problem.target_point is None else (0.,))
    free_seconds=tuple(r/v for r,v in zip(free,speed_caps))
    air=geometric_lower_seconds(points,speeds,{'gps_free_snap_m':free_full})
    clearance=tuple(min((c.clearance_m[i] for c in candidates),default=inf)
                    if coverage.contains(p) else 0. for i,p in enumerate(points))
    sealed=clean and all(d>r+SAFETY_M for d,r in zip(clearance,radii))
    boxes={}
    from .graph_bounds import OpenNodeIndex
    if open_nodes is None:
        open_nodes=tuple({(n,p) for profile in profiles.values() for n,p in profile.graph.nodes.items()
                          if not strictly_covered(p,coverage.keys,boxes)})
    opens=set(open_nodes)
    car=profiles.get('car')
    pending=False;frontier=set()
    if car is not None and any(s.mode in ('car','taxi') for s in sources):
        # A competing LOCAL snap component can gain length or join the
        # main component as the clean snapshot expands. A closed smaller
        # competitor cannot grow; an unrelated new remote component without
        # a snap in the sealed radius cannot improve a feasible local route.
        wanted=set().union(*problem.competing_components)
        if wanted:
            from .graph_bounds import OpenNodeIndex
            components,_=car.gps_components
            cells={c.key:c.key for c in candidates if c.key is not None}
            for n,(node,p) in enumerate(open_nodes):
                if n&255==0:check_cancelled(cancel)
                if components.get(node) in wanted and car.graph.nodes.get(node)==p:
                    pending=True
                    frontier.update(OpenNodeIndex.rank_targets(car.graph.nodes[node],cells))
    if not sealed or pending:
        return GeographicProof(min(upper_seconds,air),0.,False,pending,'snap_or_map_unsealed',tuple(sorted(frontier)))
    for source,approach in zip(sources,problem.target_approaches):
        if approach is not None and not approach.complete(coverage,walk_horizon=(upper_seconds if isfinite(upper_seconds) else static.travel_seconds)*source.walking_mps,cancel=cancel):
            return GeographicProof(min(upper_seconds,air),0.,False,False,'zone_walking_domain_incomplete')
    safety=SAFETY_M/min(speed_caps)
    if problem.target_point is None:
        escape=max(0.,min((c.lower_cost for c in candidates),default=inf)-max(free_seconds,default=0.)-safety)
        outside=[escape]*len(sources)
    else:
        if any(len(c.source_lower_seconds)!=len(points) for c in candidates):
            return GeographicProof(min(upper_seconds,air),0.,True,False,'missing_fixed_frontier')
        outside=[max(0.,min((c.source_lower_seconds[i] for c in candidates),default=inf)-free_seconds[i]-safety)
                 for i in range(len(sources))]
    # Prefix labels from the static search strengthen first-new-arc
    # attachment bounds. The index must describe the full original open
    # node set; if no labels were requested, use geometry only.
    scores={c.key:[inf]*len(sources) for c in candidates if c.key is not None}
    if static.boundary:
        node_bounds=first_attachment_lower(static,problem.origins,speed_caps,
                    free_start_m=free,fixed_target=problem.target_point,sealed=True,scores=scores)
        outside=[max(b,max(0.,v-safety)) for b,v in zip(outside,node_bounds)]
    # A new parallel incidence can attach at an old edge INTERIOR.
    # An endpoint-only proof is not sufficient: the suffix may be
    # shorter in the interior than at either endpoint. Enumerate only
    # old segments incident to two open nodes (the full-way premise).
    # If the first novel transfer is in such a segment, its old prefix
    # must enter at an endpoint OR start on that physical segment.
    from .routing import unit_vector
    from .graph_bounds import _arc_box,_box_distance
    vectors=tuple(unit_vector(p) for p in problem.origins)
    target=unit_vector(problem.target_point) if problem.target_point is not None else None
    labels={(n,p):row for n,p,row in static.boundary}
    starts=[]
    for source in sources:
        profile=profiles['car' if source.mode=='car' else 'walking']
        starts.append({tuple(sorted((profile.graph.edges[a.edge].u,profile.graph.edges[a.edge].v)))
                       for a in source.starts}|{tuple(sorted((profiles['car'].graph.edges[a.edge].u,profiles['car'].graph.edges[a.edge].v)))
                                               for a in source.car_starts})
    seen=set()
    for profile in profiles.values():
        g=profile.graph
        for n,(node,p) in enumerate(open_nodes):
            if n&255==0:check_cancelled(cancel)
            if g.nodes.get(node)!=p:continue
            for arc in (*profile.adjacency.get(node,()),*profile.incoming.get(node,())):
                e=g.edges[arc.edge]
                u,v=sorted((e.u,e.v));a,b=g.nodes[u],g.nodes[v]
                if (u,a) not in opens or (v,b) not in opens:continue
                key=(u,v,a,b)
                if key in seen:continue
                seen.add(key)
                box=_arc_box(unit_vector(a),unit_vector(b))
                ds=tuple(max(0.,_box_distance(vv,box)-r) for vv,r in zip(vectors,free))
                aa=labels.get((u,a));bb=labels.get((v,b))
                for i,cap in enumerate(speed_caps):
                    prefix=ds[i]/cap
                    if aa is not None and bb is not None and (u,v) not in starts[i]:
                        prefix=max(prefix,min(aa[i],bb[i]))
                    bound=(prefix+_box_distance(target,box)/cap if target is not None else
                           max(prefix,*((cap*prefix+ds[j])/(cap+speed_caps[j])
                                       for j in range(len(ds)) if j!=i)))
                    outside[i]=min(outside[i],max(0.,bound-safety))
    # No-route local cases cannot establish a finite incumbent; outside
    # estimates are still useful but never infer global infeasibility here.
    if not static.routes:
        return GeographicProof(min(upper_seconds,air),min(outside,default=0.),True,False,'no_local_witness')
    local=static.individual_seconds
    if problem.target_point is not None:
        lower=max(min(t,b) for t,b in zip(local,outside))
    else:
        lower=min(static.travel_seconds,min(outside))
    return GeographicProof(min(upper_seconds,max(air,lower)),min(outside),True,False,
                           'conditional_static_transfer_model',frontier_scores=scores)
