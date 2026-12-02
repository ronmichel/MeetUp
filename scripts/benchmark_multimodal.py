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


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--side',type=int,default=40)
    parser.add_argument('--repeat',type=int,default=3)
    parser.add_argument('--fixed-only',action='store_true',help='Compare fixed-target reverse A* on the same host')
    args=parser.parse_args()
    if args.side<4 or args.repeat<1:parser.error('Invalid dimensions')
    raw,nodes=grid(args.side)
    begin=time.perf_counter()
    profiles={'walking':walking_profile(from_osm(raw)),'car':driving_profile(raw)}
    build=time.perf_counter()-begin
    corners=[(nodes[i]['lat'],nodes[i]['lon']) for i in (0,args.side-1,-1,-args.side)]
    report={'side':args.side,'graph_build_s':build,'walking_edges':len(profiles['walking'].graph.edges),
            'car_edges':len(profiles['car'].graph.edges),'scenarios':{}}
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
