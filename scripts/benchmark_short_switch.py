#!/usr/bin/env python3
"""Full offline HA-coordinator calculation for a short car-to-walking switch.

The old graph is activated before timing. 376 cached car cells, 211 remembered
walking cells, a dense 5940-edge local grid and 100 road segments per remote cell.
Same synthetic geometry on baseline and candidate. No network or real HA I/O.
The timed interval includes map selection, graph construction, route, proof,
GPS scenarios and result formatting, not fixture construction or old graph build.
"""
import argparse
import asyncio
import json
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--repo',type=Path,required=True)
parser.add_argument('--require-subsecond',action='store_true')
parser.add_argument('--dense-old',action='store_true',help='stress an actually activated ~615k-edge old car graph')
args=parser.parse_args()
sys.path.insert(0,str(args.repo.resolve()/'tests'))
import test_tiles as fixtures
from test_proximity import CoordinatorProximityTests
from test_mode_switches import init_modes
from tile_test.search import point_tile, TileCoverage
from tile_test.tiles import tile_bbox
from tile_test.uncertainty import offset_point
from tile_test.routing import distance

KEY=point_tile((48.,11.))
s,w,n,e=tile_bbox(KEY)
CENTER=((s+n)/2,(w+e)/2)
VERSION='synthetic-short-v1'
def xy(center,x,y):
    return offset_point(offset_point(center,x,90),y,0)
def elements(key,ordinal,side):
    s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    nodes=[];ways=[];base=(ordinal+1)*100000
    for i in range(side):
        for j in range(side):
            p=xy(center,(j-side//2)*20,(i-side//2)*20)
            k=base+i*side+j
            nodes.append({'type':'node','id':k,'lat':p[0],'lon':p[1]})
            if not (args.dense_old and ordinal):
                if j:ways.append({'type':'way','id':base+10000+len(ways),'nodes':[k-1,k],'tags':{'highway':'residential','maxspeed':'36'}})
                if i:ways.append({'type':'way','id':base+10000+len(ways),'nodes':[k-side,k],'tags':{'highway':'residential','maxspeed':'36'}})
    if args.dense_old and ordinal:
        # Full-length ways preserve all routing vertices but avoid allocating
        # hundreds of thousands of independent synthetic way dictionaries.
        for i in range(side):
            for refs in ([base+i*side+j for j in range(side)],
                         [base+j*side+i for j in range(side)]):
                ways.append({'type':'way','id':base+10000+len(ways),'nodes':refs,'tags':{'highway':'residential','maxspeed':'36'}})
    return nodes+ways
def build_records():
    keys=[KEY]+[(KEY[0]+i,KEY[1]+j) for i in range(-9,10) for j in range(-10,10) if (i,j)!=(0,0)]
    out={}
    for i,k in enumerate(keys[:376]):
        out[k]={**fixtures.record(k,elements(k,i,55 if i==0 else 29 if args.dense_old else 8),when=time.time()),
                'source':'pbf','pbf_version':VERSION}
    return out

async def run():
    records=build_records()
    points=[CENTER,xy(CENTER,23.358,0)]
    with tempfile.TemporaryDirectory() as td:
        c=CoordinatorProximityTests().coordinator(td,points,[4.,0.])
        init_modes(c,2)
        c.trackers=['person.a','zone.target']
        c.settings.update(person_count=2,max_area=4000,pbf_max_area=4000,optimization_tolerance=0)
        c.car_modes=[True,False];c.stationary_modes=[False,True];c.traffic_modes=[False,False]
        c.pbf_provider=SimpleNamespace(probe=lambda:VERSION,coverage_mask=lambda boxes:[True]*len(boxes),status='ready')
        c._pbf_ready=True;c._pbf_version=VERSION;c._pbf_source_available=True
        for k,v in records.items():c.tile_disk.write(k,v)
        await c.activate(records)
        old_edges=len(c.graph.edges)
        c._mode_windows={'walking,stationary':frozenset(list(records)[:211])}
        c._local_window_anchor=tuple(points);c._local_window_peak_span=distance(*points)
        c.last_result={'travel_modes':['car','stationary']}
        c.car_modes=[False,False]
        start=time.perf_counter()
        result=await c._calculate()
        elapsed=time.perf_counter()-start
        report={'full_refresh_s':elapsed,'active_tiles':len(c.active_records),'walking_edges':len(c.graph.edges),
                'old_car_edges':old_edges,'old_car_tiles':len(records),'old_walking_hint_tiles':211,
                'travel_seconds':result['travel_seconds'],'gap_seconds':result['optimality_gap_seconds'],
                'uncertainty_status':result.get('uncertainty_status'),'uncertainty_scenarios':result.get('uncertainty_scenarios'),
                'graph_checked':result.get('boundary_graph_checked'),'boundary_reason':result.get('boundary_graph_skip_reason'),
                'search_evaluations':c.tile_progress['search_evaluations'],'certified':result['within_tolerance'],
                'graph_build_s':c.tile_progress.get('graph_build_seconds')}
        print(json.dumps(report,indent=2),flush=True)
        assert result['within_tolerance'] and result['optimality_gap_seconds']==0
        assert not c.calls and not c.fetch_times
        if args.dense_old:
            assert old_edges>=600_000,report
        if args.require_subsecond:
            assert len(c.active_records)==1,report
            assert result.get('uncertainty_status')=='estimated',report
            assert elapsed<1.,report

asyncio.run(run())
