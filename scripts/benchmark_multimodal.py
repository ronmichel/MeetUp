#!/usr/bin/env python3
"""Offline synthetic multimodal benchmark; no HA or production profiling hooks."""
import argparse
import json
import statistics
import sys
import time
import types
from pathlib import Path

pkg=types.ModuleType('meetup_bench')
pkg.__path__=[str(Path(__file__).resolve().parents[1]/'custom_components'/'meetup')]
sys.modules[pkg.__name__]=pkg
from meetup_bench.routing import from_osm
from meetup_bench.driving import walking_profile,driving_profile
from meetup_bench.multimodal_adapters import prepare_local_problem
from meetup_bench.multimodal_global import plan_joint_domains
from meetup_bench.multimodal_joint_recovery import reference_configurations
from meetup_bench.multimodal_domain_bounds import continuous_domain_bounds
from meetup_bench.search import TileCoverage,point_tile


def grid(side):
    nodes=[dict(type='node',id=y*side+x+1,lat=48.+y*.0003,lon=11.+x*.0004)
           for y in range(side) for x in range(side)]
    ways=[]
    for y in range(side):
        for x in range(side):
            n=y*side+x+1
            for other,major in ((n+1,y%4==0) if x+1<side else (None,False),
                                (n+side,x%4==0) if y+1<side else (None,False)):
                if other is None:continue
                ways.append(dict(type='way',id=100000+len(ways),nodes=[n,other],
                                 tags={'highway':'residential' if major else 'footway'}))
    return {'elements':nodes+ways},nodes


def benchmark_joint(profiles,corners,repeat):
    """Time the recovery ledger and bounds, not only one native solve."""
    coverage=TileCoverage(frozenset((y+dy,x+dx) for y,x in map(point_tile,corners)
                                   for dy in (-1,0,1) for dx in (-1,0,1)))
    report={}
    for count,fixed in ((2,False),(3,True),(4,False)):
        starts=tuple(corners[:count-1] if fixed else corners[:count])
        target=corners[count-1] if fixed else None
        n=len(starts);modes=('taxi',)*n;foot=(1.4,)*n
        radii=(5.,)*(n+int(fixed));expanded=(50.,)*n+((5.,) if fixed else ())
        wide=(505.,)*n
        args=(profiles,coverage,starts,modes,foot,radii,expanded)
        kw=dict(car_expanded_radii=wide,target_point=target,physical_geometry=True)
        durations=[];bound_times=[]
        for _ in range(repeat):
            begin=time.perf_counter()
            plan=plan_joint_domains(*args,**kw,tolerance=10.,max_branches=5)
            durations.append(time.perf_counter()-begin)
            if plan.best is None:raise RuntimeError('No joint route on connected grid')
            begin=time.perf_counter()
            bounds=continuous_domain_bounds(profiles,plan,starts,modes,foot,radii,expanded,wide,
                    target_point=target,physical_geometry=True,clean=True,open_nodes=())
            bound_times.append(time.perf_counter()-begin)
        upper=plan.best.lifted.result.travel_seconds
        # The two-source ledger permits a practical exhaustive check.
        exhaustive=None;exhaustive_s=None
        if n==2:
            begin=time.perf_counter()
            full=plan_joint_domains(*args,**kw,tolerance=0.,max_branches=len(reference_configurations(modes)))
            exhaustive_s=time.perf_counter()-begin
            exhaustive=full.best.lifted.result.travel_seconds
            if full.deferred or exhaustive>upper+1e-6 or bounds.loaded_seconds>exhaustive+1e-6:
                raise RuntimeError('Inconsistent bounded/exhaustive joint ledger')
        if bounds.loaded_seconds>upper+1e-6 or len(plan.branches)>5:
            raise RuntimeError('Invalid joint bound or work budget')
        report[f'{count}_participants_'+('fixed' if fixed else 'moving')]=dict(
            first_s=durations[0],median_s=statistics.median(durations),
            bounds_median_s=statistics.median(bound_times),meeting_seconds=upper,
            loaded_lower_seconds=bounds.loaded_seconds,physical_lower_seconds=bounds.global_seconds,
            configurations=len(plan.configurations),evaluated=len(plan.branches),deferred=len(plan.deferred),
            pruned=len(plan.pruned),solves=plan.solves,cache_hits=plan.cache_hits,
            exhaustive_finite_seconds=exhaustive,exhaustive_s=exhaustive_s)
    return report


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--side',type=int,default=40)
    parser.add_argument('--repeat',type=int,default=3)
    parser.add_argument('--fixed-only',action='store_true',help='Compare fixed-target reverse A* on the same host')
    parser.add_argument('--joint',action='store_true',help='Measure bounded joint recovery and loaded bounds')
    args=parser.parse_args()
    if args.side<4 or args.repeat<1:parser.error('Invalid dimensions')
    raw,nodes=grid(args.side)
    begin=time.perf_counter()
    profiles={'walking':walking_profile(from_osm(raw)),'car':driving_profile(raw)}
    build=time.perf_counter()-begin
    corners=[(nodes[i]['lat'],nodes[i]['lon']) for i in (0,args.side-1,-1,-args.side)]
    report={'side':args.side,'graph_build_s':build,'walking_edges':len(profiles['walking'].graph.edges),
            'car_edges':len(profiles['car'].graph.edges),'scenarios':{}}
    if args.joint:
        report['joint_scenarios']=benchmark_joint(profiles,corners,args.repeat)
        print(json.dumps(report,indent=2));return
    if args.fixed_only:
        target=corners[2]
        for modes in (('taxi',),('taxi','walking'),('taxi','taxi','taxi')):
            count=len(modes);starts=(corners[0],corners[1],corners[3])[:count]
            begin=time.perf_counter()
            p=prepare_local_problem(profiles,starts,modes,(1.4,)*count,(5.,)*count,target_point=target,target_radius=5.)
            prepare_s=time.perf_counter()-begin
            results={}
            # Both modes solve identical legal attachments and a fixed target.
            for name,enabled in (('reference',False),('reverse',True)):
                times=[]
                for _ in range(args.repeat):
                    begin=time.perf_counter();r=p.solve(profiles,reverse_potential=enabled)
                    times.append(time.perf_counter()-begin)
                    if not r.routes:raise RuntimeError('No local fixed route')
                results[name]={'first_s':times[0],'median_s':statistics.median(times),
                               'settled':r.settled,'meeting_seconds':r.travel_seconds}
            if abs(results['reference']['meeting_seconds']-results['reverse']['meeting_seconds'])>1e-6:
                raise RuntimeError('Reverse heuristic changed the exact fixed-target optimum')
            report['scenarios']['+'.join(modes)]={'prepare_s':prepare_s,**results}
        print(json.dumps(report,indent=2));return
    for modes in (('taxi','taxi'),('walking','taxi'),('taxi',)*4,('walking',)*4):
        count=len(modes)
        p=prepare_local_problem(profiles,corners[:count],modes,(1.4,)*count,(5.,)*count)
        times=[]
        for _ in range(args.repeat):
            begin=time.perf_counter()
            result=p.solve(profiles)
            times.append(time.perf_counter()-begin)
            if not result.routes:raise RuntimeError('No local route')
        report['scenarios']['+'.join(modes)]={'first_s':times[0],'median_s':statistics.median(times),
                                               'settled':result.settled,'meeting_seconds':result.travel_seconds}
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
