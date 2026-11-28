"""Synthetic grid benchmark, no network or Home Assistant required."""
import time
import test_tiles  # establishes the standalone package
from tile_test import routing, uncertainty
from tile_test.bounds import select_time_result
from osm_fixtures import coverage_for_bbox


def run(side, fixed=False):
    nodes = {i:(47.95+(i//side)*.00016,56.36+(i%side)*.00023) for i in range(side**2)}
    pairs = [(i,i+1) for i in nodes if i%side<side-1] + [(i,i+side) for i in nodes if i//side<side-1]
    g = routing.Graph(nodes,[routing.Edge(a,b,routing.distance(nodes[a],nodes[b])) for a,b in pairs])
    points = [nodes[(side//5)*side+side//5], nodes[(side*4//5)*side+side*4//5],
              nodes[(side//5)*side+side*4//5], nodes[(side*4//5)*side+side//5]]
    speeds = (1.2,1.5,0. if fixed else 1.6,1.4)
    coverage = coverage_for_bbox((47.90,56.30,48.02,56.45))
    start = time.perf_counter()
    nominal = routing.solve(g,points,speeds=speeds,trace=False)
    elapsed = time.perf_counter()-start
    result = select_time_result(nominal,points,{'checked':True},0,speeds)
    start = time.perf_counter()
    estimate = uncertainty.estimate(g,coverage,points,[4,6,8,10],result,speeds,100)
    print(f'{len(g.edges)} edges, fixed={fixed}, nominal={elapsed:.3f}s, uncertainty={time.perf_counter()-start:.3f}s, status={estimate["uncertainty_status"]}, scenarios={estimate["uncertainty_scenarios"]}',flush=True)
    return estimate


if __name__ == '__main__':
    run(125)
    run(154)
    run(160)
    run(160,True)
