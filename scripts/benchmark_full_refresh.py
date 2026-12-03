#!/usr/bin/env python3
"""Measure complete offline coordinator refreshes on identical synthetic roads.

Timings include graph activation, routing, uncertainty and result formatting.
No downloaded data, live traffic observations or personal coordinates.
This is a bounded one-tile workload, not a geographic completeness test.
"""
import argparse
import asyncio
import json
import math
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tests'))
from test_tiles import record,get_coordinator
from test_proximity import CoordinatorProximityTests
from test_mode_switches import init_modes
from test_car_profile import raw
from test_local_snap_recovery import KEY,xy
from tile_test.search import point_tile


def grid(side,spacing,people):
    h=(side-1)/2
    points=[xy((j-h)*spacing,(i-h)*spacing) for i in range(side) for j in range(side)]
    assert all(point_tile(p)==KEY for p in points),'Grid exceeds loaded tile'
    ways=[]
    for i in range(side):
        for j in range(side):
            k=i*side+j+1
            if j+1<side:ways.append(((k,k+1),{'maxspeed':'30'}))
            if i+1<side:ways.append(((k,k+side),{'maxspeed':'30'}))
    lo,hi=side//5,side-1-side//5
    starts=[points[i*side+j] for i,j in [(lo,lo),(hi,hi),(lo,hi),(hi,lo)][:people]]
    moved=list(starts)
    moved[0]=points[lo*side+lo+1]
    return raw(points,ways),starts,moved


async def measure(data,starts,moved,mode,fixed):
    with tempfile.TemporaryDirectory() as td:
        points=list(starts)
        n=len(points)
        c=init_modes(CoordinatorProximityTests().coordinator(td,points,[5.]*n,data),n)
        c.trackers=[f'benchmark_{i+1}' for i in range(n)]
        c.settings.update(max_area=0,max_snap=20,car_gps_recovery_m=500,
                          optimization_tolerance=0.,movement=5)
        for i,tracker in enumerate(c.trackers):
            c.settings[f'tracker_{i+1}']=tracker
            c.settings[f'speed_{i+1}']=5.
            c.set_travel_mode(i,'stationary' if fixed and i==n-1 else mode)
        c.tile_disk.write(KEY,record(KEY,data['elements'],when=time.time()))
        c.next_fetch=time.time()+3600
        async def offline(box):
            c.calls.append(box)
            raise get_coordinator().FetchDeferred('benchmark offline')
        c.download_tile=offline
        results=[]
        for phase in ('cold','unchanged','moved'):
            if phase=='moved':points[:]=moved
            start=time.perf_counter()
            result=await c._calculate()
            elapsed=time.perf_counter()-start
            assert math.isfinite(result['travel_seconds']),(mode,phase,result['status'])
            assert len(result['individual_minutes'])==n
            assert not c.calls,'Unexpected map download'
            row=dict(mode=mode,phase=phase,people=n,fixed=fixed,
                     full_refresh_s=elapsed,travel_seconds=result['travel_seconds'],
                     status=result['status'],within_tolerance=result['within_tolerance'],
                     uncertainty_status=result.get('uncertainty_status'),
                     recovery_pending=result.get('multimodal_recovery_local_pending',False),
                     refinement_pending=result.get('multimodal_refinement_local_pending',False),
                     gap_seconds=result.get('optimality_gap_seconds'),
                     map_downloads=len(c.calls),loaded_edges=len(c.graph.edges))
            results.append(row)
            print('FULL_REFRESH',json.dumps(row,sort_keys=True),flush=True)
        return results


async def run(args):
    data,starts,moved=grid(args.side,args.spacing,args.people)
    rows={mode:await measure(data,starts,moved,mode,args.fixed)
          for mode in ('walking','car','taxi')}
    for i,phase in enumerate(('cold','unchanged','moved')):
        taxi=rows['taxi'][i]['travel_seconds']
        reference=min(rows[m][i]['travel_seconds'] for m in ('walking','car'))
        assert taxi<=reference+.01,(phase,taxi,reference)
    print('FULL_REFRESH_DOMINANCE',json.dumps({'people':args.people,'fixed':args.fixed,
          'side':args.side,'spacing_m':args.spacing,'phases':3}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--side',type=int,default=13)
    p.add_argument('--spacing',type=float,default=12.)
    p.add_argument('--people',type=int,choices=(2,3,4),default=2)
    p.add_argument('--fixed',action='store_true')
    a=p.parse_args()
    if a.side<9 or a.spacing<=5:p.error('Need side >= 9 and spacing > 5 m')
    asyncio.run(run(a))
