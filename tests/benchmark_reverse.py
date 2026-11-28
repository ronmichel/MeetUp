"""Warm-cache fixed-target benchmark against a supplied v0.2.0 archive.

Run: python tests/benchmark_reverse.py /path/to/MeetUp_v0.2.0.zip
No network, Home Assistant, or historical runtime code is required.
"""
import argparse
import statistics
import sys
import time
import types
import zipfile

import test_tiles  # establishes the standalone test package
from tile_test import routing, uncertainty


def run(baseline_path, repetitions=5):
    old = types.ModuleType('baseline_routing')
    sys.modules[old.__name__] = old
    with zipfile.ZipFile(baseline_path) as archive:
        exec(compile(archive.read('custom_components/meetup/routing.py'),
                     'baseline/routing.py', 'exec'), old.__dict__)
    side = 160
    nodes = {i:(47.95+(i//side)*.00016,56.36+(i%side)*.00023) for i in range(side**2)}
    pairs = ([(i,i+1) for i in nodes if i%side<side-1]
             + [(i,i+side) for i in nodes if i//side<side-1])
    points = [nodes[(side//5)*side+side//5], nodes[(side*4//5)*side+side*4//5],
              nodes[(side//5)*side+side*4//5], nodes[(side*4//5)*side+side//5]]
    speeds = (1.2,1.5,0.,1.4)
    cases = list(uncertainty.scenarios(points,[4,6,8,10]))
    for directed in (False, True):
        modules = (old, routing)
        graphs = [m.Graph(nodes,[m.Edge(a,b,m.distance(nodes[a],nodes[b]),True,
                                       not directed or j%13!=0) for j,(a,b) in enumerate(pairs)])
                  for m in modules]
        def measure(j):
            start=time.perf_counter()
            result=list(modules[j].fixed_scenario_costs(graphs[j],cases,speeds))
            return time.perf_counter()-start,result
        _,expected=measure(0);_,actual=measure(1)
        assert actual==expected
        times=[[],[]]
        for i in range(repetitions):
            for j in ((0,1) if i%2==0 else (1,0)):
                elapsed,result=measure(j)
                assert result==expected
                times[j].append(elapsed)
        baseline,current=map(statistics.median,times)
        print(f'{len(pairs)} edges, {len(nodes)} nodes, directed={directed}, '
              f'{len(cases)} scenarios: baseline={baseline:.6f}s, current={current:.6f}s, '
              f'speedup={baseline/current:.3f}x, exact equality; '
              f'shared_index={graphs[1].reverse_adjacency is graphs[1].adjacency}',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline_zip')
    parser.add_argument('--repetitions',type=int,default=5)
    args=parser.parse_args()
    run(args.baseline_zip,args.repetitions)
