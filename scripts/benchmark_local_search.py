#!/usr/bin/env python3
"""Reproducible offline cold/warm PBF search benchmark.

python scripts/benchmark_local_search.py --fixture /tmp/meetup-bench --side 150
python scripts/benchmark_local_search.py --repo /path/to/older/release --fixture /tmp/meetup-bench --side 150

The index build is reported separately. Synthetic grid; not a real-region forecast.
"""
import argparse
import asyncio
import json
import sys
import tempfile
import time
from pathlib import Path

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--repo',type=Path,default=Path(__file__).resolve().parents[1])
parser.add_argument('--fixture',type=Path,required=True)
parser.add_argument('--side',type=int,default=150)
parser.add_argument('--car-switch',action='store_true',help='benchmark walking then static car/walking on residential grid')
parser.add_argument('--fixed-target',action='store_true',help='use stationary second source in car-switch benchmark')
args=parser.parse_args()
if not 20<=args.side<=300: parser.error('--side must be 20..300')
sys.path.insert(0,str(args.repo.resolve()/'tests'))
import test_tiles as fixtures
from test_pbf_sources import blob, text, num, pack, delta
from tile_test import pbf
from tile_test.tile_grid import point_tile
from tile_test.routing import distance


def build_fixture(path,side):
    # Dense rectangular pedestrian network, subdivided physical segments
    # (retains bends/shape points), plus a closed local snap island.
    nodes=[];ways=[]
    def node(lat,lon):
        nodes.append((len(nodes)+1,round(lat,7),round(lon,7)))
        return len(nodes)
    grid=[[node(47.93+i*.25/(side-1),56.30+j*.22/(side-1)) for j in range(side)] for i in range(side)]
    def way(a,b):
        _,x,y=nodes[a-1];_,u,v=nodes[b-1]
        refs=[a,*[node(x+(u-x)*t/4,y+(v-y)*t/4) for t in range(1,4)],b]
        ways.append((len(ways)+1000000,refs))
    for i,row in enumerate(grid):
        for j,a in enumerate(row):
            if j+1<side: way(a,row[j+1])
            if i+1<side: way(a,grid[i+1][j])
    p1=nodes[grid[round(.15*(side-1))][round(.25*(side-1))]-1][1:]
    p2base=nodes[grid[round(.86*(side-1))][round(.72*(side-1))]-1][1:]
    # Offset diagonally from a grid junction, then snap to an isolated short
    # segment; nearby main roads remain within the 100 m snap radius.
    p2=p2base if args.car_switch else (p2base[0]+.00018,p2base[1]+.00018)
    if not args.car_switch:
        a=node(*p2);b=node(p2[0]+.000025,p2[1]+.000015)
        ways.append((len(ways)+1000000,[a,b]))
    strings=b''.join(text(1,v) for v in (b'',b'highway',b'residential' if args.car_switch else b'footway'))
    dense=pack(1,delta([i for i,_,_ in nodes]))+pack(8,delta([round(a*1e7) for _,a,_ in nodes]))+pack(9,delta([round(b*1e7) for _,_,b in nodes]))+pack(10,[0]*len(nodes))
    ws=b''.join(text(3,num(1,i)+pack(2,[1])+pack(3,[2])+pack(8,delta(refs))) for i,refs in ways)
    header=text(4,b'OsmSchema-V0.6')+text(4,b'DenseNodes')+num(32,1795536000)
    path.write_bytes(blob(b'OSMHeader',header,False)+blob(b'OSMData',text(1,strings)+text(2,text(2,dense))+text(2,ws)))
    path.with_suffix('').with_suffix('.geojson').write_text(json.dumps({'type':'Polygon','coordinates':[[[55,47],[57,47],[57,49],[55,49],[55,47]]]}))
    return {'points':[p1,p2],'nodes':len(nodes),'ways':len(ways),'side':side,'car_switch':args.car_switch}


async def run(path,meta):
    provider=pbf.PBFProvider(path,path.parent/'index.sqlite')
    started=time.perf_counter();assert provider.prepare(),provider.status
    build=time.perf_counter()-started
    points=meta['points']
    report={'release':args.repo.name,'fixture_nodes':meta['nodes'],'fixture_ways':meta['ways'],'distance_m':distance(*points),'index_prepare_s':round(build,3),'index_bytes':provider.index.stat().st_size}
    with tempfile.TemporaryDirectory() as td:
        c,mod=fixtures.CoordinatorTests().make(td,limit=64)
        c.settings.update(person_count=2,pbf_max_area=1024,endpoint='https://example.invalid/api')
        c.pbf_provider=provider;c._pbf_ready=True;c._pbf_version=provider.probe();c.download_tile=type(c).download_tile.__get__(c)
        if args.car_switch:
            c.car_modes=[False,False];c.stationary_modes=[False,args.fixed_target];c.traffic_modes=[False,False]
            c.settings['pbf_max_area']=4096
        counts={'graph_builds':0,'solver_calls':0,'local_batches':0,'recoveries':0,'reused_recoveries':0,'skipped_failed_solves':0}
        def log(message,*a):
            if message.startswith('TILE MERGE'):counts['graph_builds']+=1
            elif message.startswith('ROUTING dispatch'):counts['solver_calls']+=1
            elif message.startswith('TILE LOCAL BATCH'):counts['local_batches']+=1
            elif message.startswith('SNAP RECOVERY selected'):counts['recoveries']+=1
            elif message.startswith('SNAP RECOVERY reusing'):counts['reused_recoveries']+=1
            elif message.startswith('SNAP RECOVERY skipping'):counts['skipped_failed_solves']+=1
        c.log=log
        started=time.perf_counter()
        for refresh in range(1,15):
            result,checked,reason=await c.search_tiles(points)
            if result and result['within_tolerance']: break
        elapsed=time.perf_counter()-started
        assert result and result['within_tolerance'],(reason,c.tile_progress)
        assert c.fetch_times==[]
        report.update(cold_s=round(elapsed,3),refreshes=refresh,tiles=len(c.active_records),area_km2=c.coverage().area,graph_nodes=len(c.graph.nodes),graph_edges=len(c.graph.edges),travel_seconds=result['travel_seconds'],optimal_travel_seconds=result['optimal_travel_seconds'],optimality_gap_seconds=result['optimality_gap_seconds'],latitude=result['latitude'],longitude=result['longitude'],snap_m=result['snap_m'],within_tolerance=result['within_tolerance'],**counts)
        started=time.perf_counter();warm,checked,reason=await c.search_tiles(points);report['warm_s']=round(time.perf_counter()-started,3)
        assert warm and warm['within_tolerance']
        if args.car_switch:
            c.car_modes=[True,False];c.last_result={'travel_modes':['walking','stationary' if args.fixed_target else 'walking']}
            before=dict(counts);started=time.perf_counter()
            for refresh in range(1,15):
                mixed,checked,reason=await c.search_tiles(points)
                if mixed and mixed['within_tolerance']: break
            assert mixed and mixed['within_tolerance'],(reason,c.tile_progress)
            report.update(car_switch_s=round(time.perf_counter()-started,3),car_refreshes=refresh,
                          car_tiles=len(c.active_records),car_area_km2=c.coverage().area,
                          car_travel_seconds=mixed['travel_seconds'],car_optimal_seconds=mixed['optimal_travel_seconds'],
                          car_gap_seconds=mixed['optimality_gap_seconds'],
                          car_graph_builds=counts['graph_builds']-before['graph_builds'],
                          car_local_batches=counts['local_batches']-before['local_batches'],
                          car_performance={k:v for k,v in c.tile_progress.items() if k in
                            ('search_evaluations','walking_incremental_builds','car_incremental_builds','graph_build_seconds','mixed_solver_seconds','local_search_cache_hits','local_search_pbf_tiles_generated')})
            assert c.fetch_times==[]
            started=time.perf_counter();again,_,_=await c.search_tiles(points)
            report['car_warm_s']=round(time.perf_counter()-started,3)
            assert again and again['within_tolerance']
            if args.fixed_target and hasattr(mod,'PreparedDisk'):
                # Measure compiled activation plus a fresh proof, using
                # identical records in RAM on the same host. No GPS/ETA is
                # persisted and no network request is allowed.
                disk=mod.PreparedDisk(Path(td)/'prepared-benchmark')
                snapshot=dict(c.active_records)
                started=time.perf_counter()
                assert disk.save(snapshot,'car',c.graph,c._profiles_cache[1],disk.generation)
                report['prepared_save_s']=round(time.perf_counter()-started,3)
                report['prepared_file_bytes']=disk.path('car').stat().st_size
                for use_disk in (False,True):
                    fresh,_=fixtures.CoordinatorTests().make(td,limit=64)
                    fresh.settings.update(c.settings)
                    fresh.pbf_provider=provider;fresh._pbf_ready=True;fresh._pbf_version=provider.probe()
                    fresh.car_modes=[True,False];fresh.stationary_modes=[False,True];fresh.traffic_modes=[False,False]
                    fresh.download_tile=type(fresh).download_tile.__get__(fresh)
                    if use_disk: fresh.prepared_disk=mod.PreparedDisk(disk.root)
                    started=time.perf_counter()
                    await fresh.activate(snapshot)
                    proof,_,reason=await fresh.search_tiles(points)
                    report['prepared_restore_and_proof_s' if use_disk else 'cold_build_and_proof_s']=round(time.perf_counter()-started,3)
                    assert proof and proof['within_tolerance'],reason
                    assert abs(proof['optimal_travel_seconds']-mixed['optimal_travel_seconds'])<=proof['optimality_gap_seconds']+mixed['optimality_gap_seconds']+0.01
                    assert not fresh.fetch_times
    print(json.dumps(report,indent=2),flush=True)

args.fixture.mkdir(parents=True,exist_ok=True)
path=args.fixture/'synthetic.osm.pbf';meta_path=args.fixture/'fixture.json'
if not path.exists() or not meta_path.exists():
    meta=build_fixture(path,args.side);meta_path.write_text(json.dumps(meta))
else:
    meta=json.loads(meta_path.read_text());assert meta['side']==args.side and meta.get('car_switch',False)==args.car_switch,'Choose a different --fixture for a different scenario'
asyncio.run(run(path,meta))
