#!/usr/bin/env python3
"""Measure multi-batch static recovery retention on identical physical grids.

Run compact and full-retention variants in separate processes. The traffic
baseline deliberately uses traffic flags (no dynamic costs) to prevent
static incumbent pruning and exercise all conditional branches. Timings
exclude graph construction; RSS is process high-water, including graph
and solver temporaries, not the size of the ledger alone.
"""
import argparse
import gc
import json
import resource
import statistics
import time

from benchmark_multimodal import grid,walking_profile,driving_profile,from_osm
from meetup_bench.search import TileCoverage,point_tile
from meetup_bench.multimodal_global import (plan_joint_domains,restore_traffic_window,
    StaticBranchRecord)
from meetup_bench.multimodal_runtime import compact_traffic_baseline,static_resume_batch,retain_traffic_baseline
from meetup_bench.multimodal_domain_bounds import continuous_domain_bounds


def retained(plan):
    results={}
    for b in plan.branches:
        for o in (b.reference,b.lifted):
            if o is not None and o.result is not None:
                results[id(o.result)]=o.result
    return dict(full_rows=sum(b.lifted is not None for b in plan.branches),
                unique_results=len(results),
                boundary_rows=sum(len(r.boundary) for r in results.values()),
                route_steps=sum(len(route.steps) for r in results.values() for route in r.routes))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side',type=int,default=13)
    parser.add_argument('--batches',type=int,default=81,help='Maximum number of batches')
    parser.add_argument('--retain-all',action='store_true')
    parser.add_argument('--output',required=True)
    opt=parser.parse_args()
    if opt.side<5 or opt.side%4!=1 or opt.batches<1:
        parser.error('Side must be 4k+1 (road-connected corners); batches must be positive')
    raw,nodes=grid(opt.side)
    begin=time.perf_counter()
    pp={'walking':walking_profile(from_osm(raw)),'car':driving_profile(raw)}
    build=time.perf_counter()-begin
    corners=tuple((nodes[i]['lat'],nodes[i]['lon']) for i in (0,opt.side-1,-1,-opt.side))
    del raw,nodes
    gc.collect()
    # Stress retained boundary labels with an explicit conservative open
    # index. Treating extra nodes as open weakens proof, never strengthens it.
    opens=tuple(sorted(pp['walking'].graph.nodes.items()))
    coverage=TileCoverage(frozenset((y+dy,x+dx) for y,x in map(point_tile,corners)
                                   for dy in (-1,0,1) for dx in (-1,0,1)))
    modes=('taxi',)*4;foot=(1.4,)*4
    radii=(5.,)*4;expanded=(50.,)*4;wide=(505.,)*4
    args=(pp,coverage,corners,modes,foot,radii,expanded)
    token=object();plan=None;rows=[]
    edges=sum(len(p.graph.edges) for p in pp.values())
    batch=static_resume_batch(pp)
    begin=time.perf_counter()
    for i in range(opt.batches):
        budget=5 if plan is None else batch
        before=0 if plan is None else len(plan.branches)
        old_upper=float('inf') if plan is None else plan.best.lifted.result.travel_seconds
        tick=time.perf_counter()
        plan=plan_joint_domains(*args,car_expanded_radii=wide,physical_geometry=True,
            traffic_sources=(0,1,2,3),tolerance=0.,max_branches=budget,
            previous=plan,resume_token=token,open_nodes=opens)
        solve_s=time.perf_counter()-tick
        if plan.best is None:raise RuntimeError('No feasible route on grid')
        tick=time.perf_counter()
        bounds=continuous_domain_bounds(pp,plan,corners,modes,foot,radii,expanded,wide,
            physical_geometry=True,clean=True,open_nodes=opens)
        bounds_s=time.perf_counter()-tick
        tick=time.perf_counter()
        if not opt.retain_all:plan=compact_traffic_baseline(plan,modes)
        compact_s=time.perf_counter()-tick
        upper=plan.best.lifted.result.travel_seconds
        counts=retained(plan)
        assert before<len(plan.branches)<=before+budget
        assert len(plan.branches)+len(plan.deferred)==81 and not plan.pruned
        assert upper<=old_upper+1e-7
        assert bounds.global_seconds<=bounds.loaded_seconds+1e-7<=upper+2e-7
        if not opt.retain_all:assert counts['full_rows']<=5
        rows.append(dict(batch=i+1,new_branches=len(plan.branches)-before,
            evaluated=len(plan.branches),deferred=len(plan.deferred),solves=plan.solves,
            cache_hits=plan.cache_hits,solve_s=solve_s,bounds_s=bounds_s,compact_s=compact_s,
            batch_s=solve_s+bounds_s+compact_s,meeting_seconds=upper,
            loaded_lower_seconds=bounds.loaded_seconds,global_lower_seconds=bounds.global_seconds,**counts))
        if not plan.deferred:break
    total=time.perf_counter()-begin
    # Linux reports KiB; macOS reports bytes. CI uses Linux.
    import sys
    rss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    rss_mib=rss/(1024**2 if sys.platform=='darwin' else 1024)
    replay_s=None;retained_replay_s=None
    archived=next((b for b in plan.branches if isinstance(b,StaticBranchRecord) and b.feasible),None)
    if archived is not None:
        tick=time.perf_counter()
        temp=restore_traffic_window(plan,pp,(archived.reference_modes,),resume_token=token,open_nodes=opens)
        replay_s=time.perf_counter()-tick
        restored=next(b for b in temp.branches if b.reference_modes==archived.reference_modes)
        assert abs(restored.lifted.result.travel_seconds-archived.finite_seconds)<=1e-6
        promoted=retain_traffic_baseline(plan,temp,modes,archived.reference_modes)
        assert retained(promoted)['full_rows']<=5
        tick=time.perf_counter()
        reused=restore_traffic_window(promoted,pp,(archived.reference_modes,),resume_token=token,open_nodes=opens)
        retained_replay_s=time.perf_counter()-tick
        assert next(b for b in reused.branches if b.reference_modes==archived.reference_modes) is next(
            b for b in promoted.branches if b.reference_modes==archived.reference_modes)
        del temp,restored,promoted,reused
    report=dict(side=opt.side,retain_all=opt.retain_all,graph_build_s=build,
        edges=edges,old_edge_work_proxy=81*edges,open_nodes=len(opens),continuation_batch= batch,
        total_s=total,median_batch_s=statistics.median(r['batch_s'] for r in rows),
        max_batch_s=max(r['batch_s'] for r in rows),peak_process_rss_mib=rss_mib,
        replay_one_archived_s=replay_s,retained_winner_replay_s=retained_replay_s,
        completed=not plan.deferred,rows=rows)
    with open(opt.output,'w',encoding='utf-8') as f:json.dump(report,f,indent=2)
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
