#!/usr/bin/env python3
"""Measure proof-gated normal-domain factoring against the original planner.

The small grid exhausts all 81 reference configurations. The larger grid
compares first-refresh work and ETA only, not a fully enumerated optimum.
Both use immutable physical OSM graphs, traffic flags to disable floor
pruning, and no dynamic traffic observations or network calls.
"""
import argparse
import gc
import json
import time

from benchmark_multimodal import grid,walking_profile,driving_profile,from_osm
from meetup_bench.search import TileCoverage,point_tile
from meetup_bench.multimodal_global import plan_joint_domains


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side',type=int,default=13)
    parser.add_argument('--first-batch',action='store_true')
    opt=parser.parse_args()
    if opt.side<5 or opt.side%4!=1:parser.error('Side must be 4k+1')
    raw,nodes=grid(opt.side)
    pp={'walking':walking_profile(from_osm(raw)),'car':driving_profile(raw)}
    corners=tuple((nodes[i]['lat'],nodes[i]['lon']) for i in (0,opt.side-1,-1,-opt.side))
    coverage=TileCoverage(frozenset((y+dy,x+dx) for y,x in map(point_tile,corners)
                                    for dy in (-1,0,1) for dx in (-1,0,1)))
    args=(pp,coverage,corners,('taxi',)*4,(1.4,)*4,(5.,)*4,(50.,)*4)
    kw=dict(car_expanded_radii=(505.,)*4,traffic_sources=(0,1,2,3),
            tolerance=0.,physical_geometry=True)
    values=[];report=[]
    # Warm the immutable graph indexes identically for both comparisons.
    for p in pp.values():
        _=(p.graph.incidence,p.adjacency,p.incoming,p.by_edge,p.meeting_segments,p.base_times)
    _=pp['car'].gps_component_state
    for factor in (False,True):
        gc.collect()
        begin=time.perf_counter()
        plan=plan_joint_domains(*args,**kw,max_branches=5 if factor or opt.first_batch else 81,
                                factor_normal=factor)
        elapsed=time.perf_counter()-begin
        if plan.best is None:raise RuntimeError('No feasible route')
        values.append(plan.best.lifted.result.travel_seconds)
        report.append(dict(factor=factor,seconds=elapsed,eta=values[-1],
            branches=len(plan.branches),solves=plan.solves,cache_hits=plan.cache_hits,
            subsumed=len(plan.normal_subsumed),deferred=len(plan.deferred)))
        assert len(plan.branches)+len(plan.pruned)+len(plan.deferred)==81
        if not factor and not opt.first_batch:assert not plan.deferred
        del plan
    if not opt.first_batch:
        assert report[1]['subsumed']==78 and not report[1]['deferred'],report
        assert report[1]['solves']<report[0]['solves'],report
        assert abs(values[0]-values[1])<=1e-6,report
    elif report[1]['subsumed']:
        assert not report[1]['deferred'] and values[1]<=values[0]+1e-6,report
    else:
        assert abs(values[1]-values[0])<=1e-6,report
    print('NORMAL_FACTORING_COMPARISON',json.dumps(dict(
        side=opt.side,edges=sum(len(p.graph.edges) for p in pp.values()),
        first_batch=opt.first_batch,baseline=report[0],factored=report[1])))


if __name__=='__main__':main()
