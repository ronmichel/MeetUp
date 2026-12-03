#!/usr/bin/env python3
"""Regional free-meeting GPS sensitivity with a finite nominal reference.

Use a connected multi-tile regional graph, two mobile Taxi sources on
one fast corridor, and an unambiguous interior rendezvous. Isolate GPS
sensitivity from coordinator continuous refinement: an unrelated refined
nominal target cannot be used to validate finite-scenario replay.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tests'))
from benchmark_regional_refresh import fixture
from test_car_profile import profiles
from test_local_snap_recovery import xy
from tile_test.search import TileCoverage
from tile_test.multimodal_global import plan_joint_domains
from tile_test.multimodal_joint_uncertainty import estimate_joint
from tile_test.multimodal_uncertainty import exact_targets
from tile_test.uncertainty import SCENARIO_WORK_BUDGET,scenarios


def main(side,spacing,slices):
    data,records,_,_,_=fixture(side,spacing,2)
    pp=profiles(data);coverage=TileCoverage(frozenset(records))
    h=(side-1)/2
    row=7*round(h/7)
    y=(row-h)*spacing
    points=(xy(-3.3*spacing,y),xy(3.7*spacing,y))
    modes=('taxi','taxi');foot=(1.4,1.4);normal=(20.,20.);expanded=(20.,20.)
    car_expanded=(500.,500.);accuracy=(5.,5.)
    plan=plan_joint_domains(pp,coverage,points,modes,foot,normal,expanded,
        car_expanded_radii=car_expanded,max_branches=9,factor_normal=True,
        resume_token=object(),physical_geometry=False)
    assert plan.best is not None
    best=plan.best.lifted.result
    assert math.isfinite(best.travel_seconds)
    assert all(exact_targets(pp,modes,best.point,require_unique=True)),best.point
    unique=len(set(tuple(map(tuple,q)) for q in scenarios(points,accuracy))|{points})
    edges=2*len(pp['walking'].graph.edges)+len(pp['car'].graph.edges)
    assert edges*len(points)*unique*2>SCENARIO_WORK_BUDGET
    assert len(pp['walking'].graph.edges)>=100000
    cp=None;previous=0;rows=[]
    for i in range(slices):
        start=time.perf_counter()
        result=estimate_joint(pp,coverage,points,modes,foot,accuracy,best.point,best.travel_seconds,
            normal,expanded,car_expanded_radii=car_expanded,
            center_plan=plan,allow_checkpoint=True,checkpoint=cp,
            regional_time_budget=1.5)
        elapsed=time.perf_counter()-start
        cp=result.pop('_scenario_checkpoint',None)
        complete=result.get('uncertainty_completed_unique_scenarios',0)
        assert complete>=previous,(previous,complete)
        assert result.get('uncertainty_work_accounting')=='settled_plus_attempt_setup',result
        status=result['uncertainty_status']
        assert status in ('time_limit','estimated','graph_too_large'),result
        if status!='estimated':
            assert result['time_uncertainty_seconds'] is None
            assert result['optimal_time_uncertainty_seconds'] is None
        else:
            assert complete==unique and result['time_uncertainty_seconds'] is not None
        assert bool(cp)==bool(result.get('uncertainty_local_pending',False))
        record=dict(slice=i,elapsed_s=elapsed,status=status,completed=complete,
                    planned_unique=unique,work=result.get('uncertainty_work_units',0),
                    reference_solves=result.get('uncertainty_reference_solves',0),
                    cache_hits=result.get('uncertainty_moving_cache_hits',0),
                    retained_joint_solves=len(cp.moving_rows) if cp is not None else 0,
                    pending=cp is not None,
                    time_uncertainty_seconds=result.get('time_uncertainty_seconds'),
                    optimal_time_uncertainty_seconds=result.get('optimal_time_uncertainty_seconds'))
        print('MOVING_GPS_SLICE',json.dumps(record,sort_keys=True),flush=True)
        rows.append(record);previous=complete
        if cp is None:break
    print('MOVING_GPS_SUMMARY',json.dumps(dict(roads=len(pp['walking'].graph.edges),
        tiles=len(records),nominal_seconds=best.travel_seconds,
        slices=len(rows),completed=previous,planned_unique=unique,
        cache_hits=rows[-1]['cache_hits'],status=rows[-1]['status'],
        time_uncertainty_seconds=rows[-1]['time_uncertainty_seconds'],
        optimal_time_uncertainty_seconds=rows[-1]['optimal_time_uncertainty_seconds']),sort_keys=True),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--side',type=int,default=225)
    p.add_argument('--spacing',type=float,default=36.)
    p.add_argument('--slices',type=int,default=12)
    a=p.parse_args()
    main(a.side,a.spacing,a.slices)
