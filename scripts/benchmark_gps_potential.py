#!/usr/bin/env python3
"""Same-host, same-domain comparison of fixed GPS reverse potentials.

No time deadline: both solvers must finish identical finite problems.
Exclude common OSM build, snapping and preparation. Count actual new
participant searches and settled states, not cached witnesses.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path
from statistics import median

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tests'))
from test_car_profile import profiles
from test_local_snap_recovery import xy
from benchmark_regional_refresh import fixture
from tile_test.multimodal_adapters import prepare_local_problem
from tile_test.multimodal_fixed_cache import FixedSourceCache


def measure(pp,problems,reuse):
    for profile in pp.values():
        for key in ('_gps_fixed_fields','_layered_fixed_potentials'):
            profile.__dict__.pop(key,None)
    cache=FixedSourceCache(pp,reuse_relaxed_potential=reuse)
    work=[];results=[];times=[]
    for p in problems:
        start=time.perf_counter()
        r=cache.solve(pp,p,charge=lambda **kw:None,charge_result=lambda r:work.append(r.settled))
        times.append(time.perf_counter()-start)
        assert r.routes and math.isfinite(r.travel_seconds)
        results.append(r.individual_seconds)
    return dict(total_s=sum(times),median_s=median(times),cold_s=times[0],
                subsequent_s=sum(times[1:]),solves=len(work),settled=sum(work),
                source_hits=cache.hits,potential_hits=cache.potential_hits),results


def main(side,spacing):
    data,_,starts,_,_=fixture(side,spacing,3)
    pp=profiles(data)
    # Prepare the same input sequence once. Perturb one source along
    # a shared road so that the original topology has different cuts.
    lo,hi=side//5,side-1-side//5
    h=(side-1)/2
    goal=starts[2]
    problems=[]
    for shift in (0.,2.,4.,6.,8.,10.,12.,14.):
        positions=(xy((lo-h)*spacing+shift,(lo-h)*spacing),starts[1])
        problems.append(prepare_local_problem(pp,positions,('taxi','taxi'),(1.4,1.4),
                        (20.,20.),target_point=goal,target_radius=20.))
    # Warm shared profile indices for both comparison arms. Do not warm
    # the per-target reverse fields or source result caches.
    for p in pp.values():
        _=p.adjacency,p.incoming,p.by_edge,p.arc_by_key,p.base_times,p.meeting_segments
        p.graph._split_max_node=max(p.graph.nodes,default=0)
    # Counterbalance order to reduce one-sided process/cache effects.
    for order in ((False,True),(True,False)):
        rows={};expected=None
        for reuse in order:
            stats,values=measure(pp,problems,reuse)
            if expected is None:expected=values
            else:
                for a,b in zip(values,expected):
                    assert len(a)==len(b) and all(abs(x-y)<=1e-6 for x,y in zip(a,b)),(a,b)
            rows['relaxed' if reuse else 'baseline']=stats
        assert rows['relaxed']['potential_hits']>0,rows
        print('GPS_POTENTIAL_COMPARISON',json.dumps(dict(roads=len(pp['walking'].graph.edges),
              scenarios=len(problems),order=order,**rows),sort_keys=True),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--side',type=int,default=101)
    p.add_argument('--spacing',type=float,default=80.)
    a=p.parse_args()
    main(a.side,a.spacing)
