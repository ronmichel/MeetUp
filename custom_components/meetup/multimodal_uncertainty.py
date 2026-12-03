"""Deterministic layered GPS sensitivity on a frozen graph and cost model."""
from dataclasses import replace
from math import ceil,isfinite
from time import monotonic
from .cancellation import check_cancelled,SearchSuperseded
from .driving import choices
from .multimodal import Attachment,Layer
from .multimodal_recovery import recover
from .multimodal_split import candidate_transfers
from .routing import distance
from .search import SAFETY_M
from .uncertainty import empty_estimate,scenarios,scenario_count,SCENARIO_WORK_BUDGET


def exact_targets(profiles,modes,point,*,require_unique=False):
    """Common real terminal identity, including legal taxi-only car stops."""
    rows=[]
    for mode in modes:
        names=('walking','car') if mode=='taxi' else ('car',) if mode=='car' else ('walking',)
        by_key={}
        for name in names:
            profile=profiles[name]
            try:found=choices(profile,point,.01,all_snaps=True,target=name=='car')
            except ValueError:continue
            for j,f,d in found:
                if d>.001:continue
                e=profile.graph.edges[j]
                if f<=1e-8 or f>=1.-1e-8:
                    node=e.u if f<=1e-8 else e.v
                    if node not in profile.stops:continue
                    key=('node',node,profile.graph.nodes[node])
                else:
                    u,v=sorted((e.u,e.v));segment=(u,v)
                    if j not in profile.meeting_segments.get(segment,()):continue
                    key=('segment',u,v,profile.graph.nodes[u],profile.graph.nodes[v])
                layer=Layer.DRIVE if name=='car' and mode=='taxi' else None
                by_key.setdefault(key,[]).append(Attachment(j,f,0.,layer))
        rows.append(by_key)
    common=set.intersection(*(set(row) for row in rows)) if rows else set()
    if not common or (require_unique and len(common)!=1):return tuple(() for _ in rows)
    # A single common OSM identity AND geometry across all participants.
    # No free connection between unrelated coincident paths.
    key=min(common)
    return tuple(tuple(row[key]) for row in rows)


def at_exact_point(problem,point,targets):
    """Partition explicitly tagged vehicle targets into their own namespace."""
    sources=tuple(replace(s,car_targets=tuple(a for a in aa if a.layer==Layer.DRIVE))
                  if s.mode=='taxi' else s for s,aa in zip(problem.sources,targets))
    walk=tuple(tuple(a for a in aa if a.layer!=Layer.DRIVE) if s.mode=='taxi' else aa
               for s,aa in zip(sources,targets))
    return replace(problem,sources=sources,target_point=tuple(point),target_attachments=walk,target_approaches=())


class SensitivityBudgetExceeded(Exception):
    """Optional sensitivity work exceeded its cooperative deadline."""


def estimate(*args,time_budget=0.5,clock=monotonic,cancel=None,**kwargs):
    deadline=clock()+max(0.,time_budget)
    def budget_cancel():
        check_cancelled(cancel)
        if clock()>=deadline:raise SensitivityBudgetExceeded()
        return False
    try:
        result=_estimate(*args,cancel=budget_cancel,**kwargs)
        budget_cancel()
        return result
    except SensitivityBudgetExceeded:
        accuracy=args[5] if len(args)>5 else kwargs['accuracy']
        fixed=kwargs.get('target_point') is not None
        result=empty_estimate(accuracy,fixed=fixed)
        result['uncertainty_method']='gps_layered_pinned_scenarios' if kwargs.get('overlay') is not None else 'gps_layered_static_scenarios'
        result['uncertainty_status']='time_limit'
        return result


def prepare_fixed_batches(profiles,points,modes,walking_mps,normal_radii,cases,traffic_sources,
                          *,overlay=None,allowed_arcs=None,stop_ranges=None,cancel=None,
                          work_limit=40000):
    """Reuse exact reverse labels only for equal normal-stage domains.

    Unresolved positions and work-limited batches retain the original
    forward/recovery fallback. The caller's deadline covers preparation,
    snapping, the shared reverse search and every fallback.
    """
    from .multimodal_adapters import prepare_local_problem
    from .multimodal_reverse import solve_fixed_batch
    from .routing import SnapError
    cache={};prepared={};solved={};groups={}
    target=points[-1]
    for i,mode in enumerate(modes):
        positions=dict.fromkeys([tuple(points[i]),*(tuple(q[i]) for q in cases)])
        for p in positions:
            check_cancelled(cancel)
            try:
                part=prepare_local_problem(profiles,(p,),(mode,),(walking_mps[i],),(normal_radii[i],),
                      traffic_sources={0} if i in traffic_sources else (),target_point=target,
                      target_radius=normal_radii[-1],zone_cache=cache,cancel=cancel)
            except SnapError:continue
            part=part.with_traffic_targets((overlay,),stop_ranges,cancel=cancel)
            cuts=candidate_transfers(profiles,part.sources,target_attachments=part.target_attachments,
                                     overlays=(overlay,),stop_ranges=(stop_ranges,),cancel=cancel)
            key=i,p;prepared[key]=(part,cuts)
            source=part.sources[0]
            domain=(mode,source.walking_mps,source.traffic,source.boarding_seconds,source.car_targets,
                    part.target_attachments,tuple(sorted(cuts.items())))
            groups.setdefault(domain,[]).append(key)
    remaining=work_limit
    for keys in sorted(groups.values(),key=len,reverse=True):
        check_cancelled(cancel)
        if len(keys)<3 or remaining<=0:break
        parts=tuple(prepared[key][0] for key in keys)
        values,work=solve_fixed_batch(profiles,parts,overlay=overlay,allowed_arcs=allowed_arcs,
                     stop_ranges=stop_ranges,cancel=cancel,work_limit=remaining)
        remaining-=work
        if values is None:continue
        for key,value in zip(keys,values):
            part,domain=prepared[key]
            solved[key]=(value,part,domain) if isfinite(value) else None
    return prepared,solved


def _estimate(profiles,coverage,points,modes,walking_mps,accuracy,selected_point,selected_seconds,
             normal_radii,expanded_radii,*,target_point=None,traffic_sources=(),overlay=None,
             allowed_arcs=None,stop_ranges=None,clean=True,candidates=(),cancel=None):
    """Sample GPS offsets with the same staged snap and layered routing.

    A fixed anchor is included as the last coordinate. For a moving
    meeting, independently evaluate both the reoptimized rendezvous and
    the currently selected exact network point. Do not mix provider cost
    uncertainty with GPS uncertainty. A failed scenario leaves time
    uncertainty unknown, rather than reporting an underestimated range.
    """
    check_cancelled(cancel)
    points=tuple(map(tuple,points));modes=tuple(modes);accuracy=tuple(accuracy)
    fixed=target_point is not None
    all_points=points+(() if not fixed else (tuple(target_point),))
    base=empty_estimate(accuracy,fixed=fixed)
    base['uncertainty_method']='gps_layered_pinned_scenarios' if overlay is not None else 'gps_layered_static_scenarios'
    if len(accuracy)!=len(all_points):raise ValueError('Scenario dimension mismatch')
    if any(a is None for a in accuracy):base['uncertainty_status']='missing_gps_accuracy';return base
    if any(not isfinite(a) or a<0 or a>=100000 for a in accuracy):
        base['uncertainty_status']='gps_accuracy_too_large';return base
    if fixed:base['meeting_accuracy_m']=ceil(accuracy[-1])
    edges=len(profiles['walking'].graph.edges)*2+len(profiles['car'].graph.edges)
    independent=fixed and accuracy[-1]==0
    work=edges*(sum(1 if a==0 else 9 for a in accuracy[:-1]) if independent else
                len(points)*scenario_count(len(all_points))*(1 if fixed else 2))
    if work>SCENARIO_WORK_BUDGET:
        base['uncertainty_status']='graph_too_large';return base
    cases=list(scenarios(all_points,accuracy))
    base['uncertainty_scenarios_planned']=len(cases)
    # No new OSM/traffic fetching while sampling. Each actual selected
    # recovery radius must fit the current complete map, not just its start.
    if not clean:
        base['uncertainty_status']='incomplete_scenarios';return base
    invalid=set();checked=set()
    for q in cases:
        check_cancelled(cancel)
        for i,p in enumerate(q):
            key=(i,tuple(p))
            if key in checked:continue
            checked.add(key)
            if not coverage.contains(p) or coverage.clearance(p)<=normal_radii[i]+SAFETY_M:
                invalid.add(key)
    if invalid:
        base.update(uncertainty_status='incomplete_scenarios',
                    uncertainty_failed_scenarios=sum(any((i,tuple(p)) in invalid for i,p in enumerate(q)) for q in cases))
        return base
    targets=None if fixed else exact_targets(profiles,modes,selected_point)
    single={};prepared={}
    if independent and edges>=1000:
        prepared,single=prepare_fixed_batches(profiles,all_points,modes,walking_mps,normal_radii,cases,
                    traffic_sources,overlay=overlay,allowed_arcs=allowed_arcs,stop_ranges=stop_ranges,cancel=cancel)
    def sample(q):
        check_cancelled(cancel)
        if independent:
            costs=[];parts=[];cuts=[]
            for i,p in enumerate(q[:-1]):
                key=(i,tuple(p))
                if key not in single and key in prepared:
                    part,domain=prepared[key]
                    result=part.solve(profiles,overlay=overlay,allowed_arcs=allowed_arcs,stop_ranges=stop_ranges,cancel=cancel)
                    single[key]=(result.travel_seconds,part,domain) if result.routes else None
                if key not in single:
                    # Only combine stage-1 routes: a joint recovery can change
                    # the attachment domain of otherwise feasible sources.
                    radii=(normal_radii[i],normal_radii[-1])
                    local_candidates=tuple(replace(c,clearance_m=(c.clearance_m[i],c.clearance_m[-1])) for c in candidates)
                    r=recover(profiles,coverage,(p,),(modes[i],),(walking_mps[i],),radii,radii,
                              target_point=q[-1],traffic_sources={0} if i in traffic_sources else (),
                              candidates=local_candidates,clean=False,overlay=overlay,
                              allowed_arcs=allowed_arcs,stop_ranges=stop_ranges,cancel=cancel)
                    if r.feasible and r.stage==1 and not r.pending:
                        part=r.problem
                        domain=candidate_transfers(profiles,part.sources,target_attachments=part.target_attachments,
                                                   overlays=(overlay,),stop_ranges=(stop_ranges,),cancel=cancel)
                        single[key]=(r.result.travel_seconds,part,domain)
                    else:single[key]=None
                item=single[key]
                if item is None:break
                cost,part,domain=item
                costs.append(cost);parts.append(part);cuts.append(domain)
            if len(costs)==len(points):
                # Other sources can add legal interior boarding/alighting cuts.
                # Separate solves are equivalent only on the same joint domain.
                joint=candidate_transfers(profiles,tuple(p.sources[0] for p in parts),
                            target_attachments=tuple(p.target_attachments[0] for p in parts),
                            overlays=(overlay,),stop_ranges=(stop_ranges,),cancel=cancel)
                if all(domain==joint for domain in cuts):
                    cost=max(costs,default=0.)
                    return cost,cost,tuple(q[-1]),False
            # Preserve the original joint recovery policy in exceptional cases.
            # The cooperative deadline also applies to this fallback.
        target=q[-1] if fixed else None
        mobile=q[:-1] if fixed else q
        r=recover(profiles,coverage,mobile,modes,walking_mps,normal_radii,expanded_radii,
                  target_point=target,traffic_sources=traffic_sources,candidates=candidates,clean=clean,
                  overlay=overlay,allowed_arcs=allowed_arcs,stop_ranges=stop_ranges,cancel=cancel)
        if not r.feasible or r.pending or any(not coverage.contains(p) or coverage.clearance(p)<=radius+SAFETY_M
                                                for p,radius in zip(q,r.radii)):
            return None
        if fixed:return r.result.travel_seconds,r.result.travel_seconds,r.result.point,r.stage>1
        if not all(targets):return None
        # The same recovered GPS starts are used for both optimal and
        # selected-point costs; no independently optimized resnap.
        local=at_exact_point(r.problem,selected_point,targets)
        at_selected=local.solve(profiles,overlay=overlay,allowed_arcs=allowed_arcs,
                                stop_ranges=stop_ranges,cancel=cancel)
        if not at_selected.routes:return None
        return at_selected.travel_seconds,r.result.travel_seconds,r.result.point,r.stage>1
    try:center=sample(all_points)
    except SearchSuperseded:raise
    except ValueError:center=None
    if center is None:
        base.update(uncertainty_status='incomplete_scenarios',uncertainty_failed_scenarios=1);return base
    center_selected,center_opt,center_point,_=center
    spatial=0. if fixed else distance(selected_point,center_point)
    temporal=optimal_temporal=0.;lo=hi=selected_seconds
    seen={all_points:center}
    for q in cases:
        check_cancelled(cancel)
        key=tuple(map(tuple,q))
        if key not in seen:
            try:seen[key]=sample(key)
            except SearchSuperseded:raise
            except ValueError:seen[key]=None
        result=seen[key]
        if result is None:
            base.update(uncertainty_status='incomplete_scenarios',uncertainty_failed_scenarios=1)
            return base
        cost,opt,p,recovered=result
        delta=cost-center_selected
        temporal=max(temporal,abs(delta));optimal_temporal=max(optimal_temporal,abs(opt-center_opt))
        if not fixed:spatial=max(spatial,distance(selected_point,p))
        adjusted=max(0.,selected_seconds+delta)
        lo=min(lo,adjusted);hi=max(hi,adjusted)
        base['uncertainty_scenarios']+=1
        base['uncertainty_recovered_scenarios']+=int(recovered)
    base.update(uncertainty_status='estimated',meeting_accuracy_m=base['meeting_accuracy_m'] if fixed else ceil(spatial),
                time_uncertainty_seconds=ceil(temporal),optimal_time_uncertainty_seconds=ceil(optimal_temporal),
                sampled_earliest_seconds=round(lo,2),sampled_latest_seconds=round(hi,2))
    return base
