"""Synthetic graph-bound overhead, no network/HA. python tests/benchmark_graph_bounds.py"""
import statistics
import time
import test_tiles  # standalone package
from tile_test.routing import Graph, Edge, distance, solve
from tile_test.graph_bounds import OpenNodeIndex, evaluate
from tile_test.search import TileCoverage, point_tile
from tile_test.tiles import tile_bbox


def run(side=320):
    key=point_tile((48.,11.))
    s,w,n,e=tile_bbox(key)
    coverage=TileCoverage(frozenset({key}))
    nodes={i*side+j:(s+(n-s)*(.03+.94*i/(side-1)), w+(e-w)*(.03+1.02*j/(side-1)))
           for i in range(side) for j in range(side)}
    pairs=[(i,i+1) for i in nodes if i%side<side-1]+[(i,i+side) for i in nodes if i//side<side-1]
    g=Graph(nodes,[Edge(a,b,distance(nodes[a],nodes[b])) for a,b in pairs])
    t=time.perf_counter();index=OpenNodeIndex.build(g,coverage);index_ms=(time.perf_counter()-t)*1000
    points=[nodes[(side//4)*side+side//4],nodes[(side*3//4)*side+side*3//4],nodes[(side//4)*side+side*3//4]]
    print(f'{len(nodes)} nodes, {len(g.edges)} edges, {len(index.nodes)} open; index {index_ms:.1f} ms',flush=True)
    for speeds in ((1.2,1.5,1.4),(1.2,0.,1.4)):
        candidates=coverage.candidates(points,speeds)
        baseline=solve(g,points,speeds=speeds,trace=False)
        probe_ms=[];with_probe=[];without=[]
        def observer(offsets,settled,cutoff):
            t=time.perf_counter();bounds=evaluate(index,coverage,candidates,points,speeds,offsets,settled,cutoff)
            probe_ms.append((time.perf_counter()-t)*1000);assert 'source_bounds' in bounds
        for iteration in range(3):
            for enabled in (False,True) if iteration%2==0 else (True,False):
                t=time.perf_counter();result=solve(g,points,speeds=speeds,trace=False,boundary_probe=observer if enabled else None)
                (with_probe if enabled else without).append((time.perf_counter()-t)*1000)
                assert result==baseline
        print(f'fixed={0 in speeds}: solve median without {statistics.median(without):.1f} ms, with {statistics.median(with_probe):.1f} ms; probe median {statistics.median(probe_ms):.1f} ms',flush=True)
    # Large index-only scale comparable to the supplied log (no fake solve).
    m=500
    g=Graph({i*m+j:(s+(n-s)*(.03+.94*i/(m-1)),w+(e-w)*(.03+1.02*j/(m-1)))
             for i in range(m) for j in range(m)},[])
    t=time.perf_counter();index=OpenNodeIndex.build(g,coverage)
    print(f'{len(g.nodes)} node index: {len(index.nodes)} open, {(time.perf_counter()-t)*1000:.1f} ms',flush=True)


if __name__=='__main__':
    run()
