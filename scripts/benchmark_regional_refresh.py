#!/usr/bin/env python3
"""Actual coordinator regional multi-tile comparison, entirely offline.

A synthetic public-road network crosses real XYZ boundaries. Full-way
tile responses are generated once, then persisted using the regular
TileDisk. Cold sparse-map expansion and equal-footprint cross-mode
comparisons are separate: different active graphs are never used as
evidence of a Taxi dominance regression. No personal data or HTTP.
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
from osm_fixtures import subset_raw
from tile_test.search import point_tile,TileCoverage
from tile_test.tiles import tile_bbox


def fixture(side,spacing,people):
    h=(side-1)/2
    coords=[xy((j-h)*spacing,(i-h)*spacing) for i in range(side) for j in range(side)]
    ways=[]
    for i in range(side):
        for j in range(side):
            k=i*side+j+1
            if j+1<side:
                # Fast east-west corridors alternate with local roads.
                ways.append(((k,k+1),{'maxspeed':'80' if i%7==0 else '30'}))
            if i+1<side:
                ways.append(((k,k+side),{'maxspeed':'60' if j%7==0 else '30'}))
            if i+1<side and j+1<side and (i+j)%7==0:
                ways.append(((k,k+side+1),{'highway':'footway'}))
    data=raw(coords,ways)
    keys=frozenset(point_tile(p) for p in coords)
    assert len(keys)>1 and KEY in keys, 'Regional fixture must cross tile boundaries'
    now=time.time()
    records={k:record(k,subset_raw(data,tile_bbox(k))['elements'],when=now)
             for k in sorted(keys)}
    # These are actual intersecting full-way records, not copies of the
    # whole regional graph. Every region boundary has a real network.
    assert all(0<len(r['raw']['elements'])<len(data['elements']) for r in records.values())
    lo,hi=side//5,side-1-side//5
    starts=[coords[i*side+j] for i,j in [(lo,lo),(hi,hi),(lo,hi),(hi,lo)][:people]]
    moved=list(starts)
    moved[0]=coords[lo*side+lo+1]
    near=[coords[(side//2+di)*side+side//2+dj] for di,dj in
          [(-3,-3),(3,3),(-3,3),(3,-3)][:people]]
    assert len({point_tile(p) for p in starts})>1
    assert {point_tile(p) for p in near}=={KEY}
    return data,records,starts,moved,near


def coordinator(td,points,data,records,mode,fixed):
    n=len(points)
    c=init_modes(CoordinatorProximityTests().coordinator(td,points,[5.]*n,data),n)
    c.trackers=[f'regional_{i+1}' for i in range(n)]
    c.settings.update(max_area=TileCoverage(frozenset(records)).area,max_snap=20,
                      car_gps_recovery_m=500,optimization_tolerance=0.,movement=5)
    for i,tracker in enumerate(c.trackers):
        c.settings[f'tracker_{i+1}']=tracker
        c.settings[f'speed_{i+1}']=5.
        c.set_travel_mode(i,'stationary' if fixed and i==n-1 else mode)
    for k,r in records.items():c.tile_disk.write(k,r)
    c.next_fetch=time.time()+3600
    async def offline(box):
        c.calls.append(box)
        raise get_coordinator().FetchDeferred('regional offline')
    c.download_tile=offline
    return c


def row(c,result,elapsed,case,mode,phase,fixed):
    r=dict(case=case,mode=mode,phase=phase,fixed=fixed,people=len(c.trackers),
           full_refresh_s=elapsed,travel_seconds=result.get('travel_seconds'),
           status=result['status'],loaded_tiles=len(c.active_records),
           loaded_edges=len(c.graph.edges) if c.graph is not None else 0,
           evaluations=result.get('search_evaluations'),
           graph_activations=result.get('graph_activations'),
           preactivation_count=int(case=='equal_footprint' and phase=='cold'),
           map_budget_deferred=result.get('joint_map_budget_deferred',False),
           optional_map_deferred=result.get('multimodal_map_deferred',False),
           optional_map_defer_reason=result.get('multimodal_map_defer_reason'),
           search_pending=result.get('search_pending',False),
           search_exhausted=result.get('search_exhausted',False),
           recovery_pending=result.get('multimodal_recovery_local_pending',False),
           refinement_pending=result.get('multimodal_refinement_local_pending',False),
           uncertainty_status=result.get('uncertainty_status'),
           uncertainty_completed=result.get('uncertainty_completed_unique_scenarios',0),
           uncertainty_pending=result.get('uncertainty_local_pending',False),
           uncertainty_reference_solves=result.get('uncertainty_reference_solves'),
           uncertainty_fixed_source_cache_hits=result.get('uncertainty_fixed_source_cache_hits',0),
           uncertainty_fixed_potential_hits=result.get('uncertainty_fixed_potential_hits',0),
           uncertainty_moving_cache_hits=result.get('uncertainty_moving_cache_hits',0),
           uncertainty_work_units=result.get('uncertainty_work_units'),
           uncertainty_work_accounting=result.get('uncertainty_work_accounting'),
           global_certified=result.get('multimodal_global_within_tolerance',False),
           loaded_graph_floor=result.get('multimodal_loaded_graph_lower_seconds'),
           outside_reason=result.get('multimodal_known_start_outside_reason'),
           outside_floor=result.get('multimodal_known_start_outside_lower_seconds'),
           outside_infinite=result.get('multimodal_known_start_outside_infinite',False),
           blocked_download_attempts=len(c.calls))
    print('REGIONAL_REFRESH',json.dumps(r,sort_keys=True),flush=True)
    return r


async def equal_footprint(data,records,starts,moved,mode,fixed):
    with tempfile.TemporaryDirectory() as td:
        points=list(starts)
        c=coordinator(td,points,data,records,mode,fixed)
        results=[]
        for phase in ('cold','unchanged','moved'):
            if phase=='moved':points[:]=moved
            start=time.perf_counter()
            # Include first activation in cold timing, but require all
            # independent modes to solve exactly the same raw OSM union.
            if phase=='cold':await c.activate(records)
            result=await c._calculate()
            elapsed=time.perf_counter()-start
            assert set(c.active_records)==set(records),(mode,phase,'changed footprint')
            assert math.isfinite(result['travel_seconds']),(mode,phase,result['status'])
            assert len(result['individual_minutes'])==len(points)
            if fixed:
                assert (result['latitude'],result['longitude'])==points[-1]
            if mode=='taxi':
                assert not result.get('multimodal_global_within_tolerance')
                assert not result.get('within_tolerance')
            results.append(row(c,result,elapsed,'equal_footprint',mode,phase,fixed))
        return results


async def expand(data,records,near,fixed,refreshes):
    with tempfile.TemporaryDirectory() as td:
        points=list(near)
        c=coordinator(td,points,data,records,'taxi',fixed)
        previous=set()
        rows=[]
        for i in range(refreshes):
            start=time.perf_counter()
            result=await c._calculate()
            elapsed=time.perf_counter()-start
            active=set(c.active_records)
            assert previous<=active<=set(records),'Unexpected eviction or unseen tile'
            assert math.isfinite(result['travel_seconds']),result['status']
            assert not result.get('multimodal_global_within_tolerance')
            if result.get('joint_map_budget_deferred'):
                assert result['search_pending'] and not result['search_exhausted']
            rows.append(row(c,result,elapsed,'sparse_expand','taxi',str(i),fixed))
            previous=active
        assert len(previous)>1 or any(r['optional_map_deferred'] for r in rows), 'No expansion or explicit optional-map stop'
        return rows


async def run(args):
    data,records,starts,moved,near=fixture(args.side,args.spacing,args.people)
    roads=sum(x['type']=='way' for x in data['elements'])
    assert roads>=args.min_roads,(roads,args.min_roads)
    refs={m:await equal_footprint(data,records,starts,moved,m,args.fixed)
          for m in ('walking','car','taxi')}
    for i in range(3):
        a=refs['taxi'][i]['travel_seconds']
        b=min(refs[m][i]['travel_seconds'] for m in ('walking','car'))
        assert a<=b+.01,(i,a,b)
    expanded=await expand(data,records,near,args.fixed,args.refreshes)
    print('REGIONAL_DOMINANCE',json.dumps(dict(people=args.people,fixed=args.fixed,
          tiles=len(records),raw_ways=roads,
          equal_footprint_phases=3,expansion_refreshes=len(expanded),
          expansion_final_tiles=expanded[-1]['loaded_tiles'])),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--side',type=int,default=41)
    p.add_argument('--spacing',type=float,default=200.)
    p.add_argument('--people',type=int,choices=(2,3,4),default=4)
    p.add_argument('--fixed',action='store_true')
    p.add_argument('--refreshes',type=int,default=4)
    p.add_argument('--min-roads',type=int,default=0)
    a=p.parse_args()
    if a.side<15 or a.spacing<=5 or a.refreshes<2:p.error('Invalid regional fixture size')
    asyncio.run(run(a))
