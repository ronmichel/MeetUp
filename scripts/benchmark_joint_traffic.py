#!/usr/bin/env python3
"""Same-host, separate-process comparison of the joint traffic refinement.

The real planner, matcher, overlay construction, split topology and traffic
solver are used. A pinned synthetic vector snapshot replaces HTTP; the
reference differs only in disabling cross-branch cost/topology/solve reuse.
No wall-clock threshold is asserted. RSS is whole-process high water.
"""
import argparse
import asyncio
from collections import Counter
from dataclasses import asdict
import gc
import hashlib
import json
import resource
import statistics
import sys
import time
from unittest.mock import patch

from benchmark_multimodal import grid,walking_profile,driving_profile,from_osm
from meetup_bench.search import TileCoverage,point_tile
from meetup_bench.multimodal_global import plan_joint_domains,refine_joint_domains
from meetup_bench.multimodal_runtime import traffic_independent_witness
from meetup_bench.traffic import multimodal as traffic
from meetup_bench.traffic.client import Tile
from meetup_bench.traffic.lazy import Run
from meetup_bench.traffic.matching import Matcher
from meetup_bench.traffic.mvt import Feature
from meetup_bench.multimodal_split import SplitTopology


class OfflineClient:
    def __init__(self):
        self.cache={}
        self.clock=time.monotonic
        self.disabled=False

    def purge(self):
        pass

    async def fetch(self,*args,**kwargs):
        raise AssertionError('Cache-only benchmark attempted HTTP')


async def execute(fn,*args):
    return fn(*args)


def features(profile,matcher):
    """Cover the road network with tiles, but not every road with a feature."""
    entries={}
    for j,e in enumerate(profile.graph.edges):
        tiles=matcher.edge_tiles(j)
        for t in tiles:entries.setdefault(t,[])
        if j%17:continue
        a,b=profile.graph.nodes[e.u],profile.graph.nodes[e.v]
        closed=j%85==0
        f=Feature((a,b),'residential',0. if closed else .45,
                  0. if closed else 12.,closed,True)
        for t in tiles:entries[t].append(f)
    return {('vector',t):tuple(rows) for t,rows in entries.items()}


def signature(result):
    if result is None:return None
    # Compare complete original-edge routes, not just minimax times.
    raw=json.dumps(asdict(result),sort_keys=True,separators=(',',':'))
    return hashlib.sha256(raw.encode()).hexdigest()


def describe(out):
    return dict(chosen=list(out.chosen.branch.reference_modes) if out.chosen is not None else None,
        verified=bool(out.chosen is not None and out.chosen.verified),
        meeting_seconds=out.chosen.result.travel_seconds if out.chosen is not None else None,
        global_lower_seconds=out.global_lower_seconds,unresolved=out.unresolved,
        rows=[dict(reference_modes=r.branch.reference_modes,verified=r.verified,
                   reason=r.traffic.reason,static=signature(r.traffic.static),
                   optimistic=signature(r.traffic.optimistic),nominal=signature(r.traffic.nominal),
                   upper=signature(r.traffic.upper)) for r in out.evaluated])


async def benchmark(opt):
    raw,nodes=grid(opt.side)
    tick=time.perf_counter()
    pp={'walking':walking_profile(from_osm(raw)),'car':driving_profile(raw)}
    graph_build_s=time.perf_counter()-tick
    corners=tuple((nodes[i]['lat'],nodes[i]['lon']) for i in (0,opt.side-1,-1,-opt.side))
    points=corners[:3] if opt.fixed else corners
    target=corners[3] if opt.fixed else None
    n=len(points);modes=('taxi',)*n
    coverage=TileCoverage(frozenset((y+dy,x+dx) for y,x in map(point_tile,corners)
                                   for dy in (-1,0,1) for dx in (-1,0,1)))
    radii=(5.,)*(n+int(opt.fixed));expanded=(50.,)*n+((5.,) if opt.fixed else ())
    # The full map has open edges outside this coverage. Use the actual
    # conservative index rather than inventing additional proof labels.
    from meetup_bench.graph_bounds import OpenNodeIndex
    opens=OpenNodeIndex.build(pp['walking'].graph,coverage).nodes
    del raw,nodes
    tick=time.perf_counter()
    plan=plan_joint_domains(pp,coverage,points,modes,(1.4,)*n,radii,expanded,
        car_expanded_radii=(505.,)*n,target_point=target,traffic_sources=tuple(range(n)),
        max_branches=5,physical_geometry=True,open_nodes=opens,tolerance=0.)
    static_s=time.perf_counter()-tick
    assert sum(b.feasible for b in plan.branches)>1
    matcher=Matcher(pp['car'])
    data=features(pp['car'],matcher)
    assert data and any(f.closed for rows in data.values() for f in rows)
    client=OfflineClient()
    settings={'traffic_strategy':'vector','optimization_tolerance':0.}
    counts=Counter()
    orig_build=traffic.build_traffic_costs
    orig_init=SplitTopology.__init__
    orig_solve=SplitTopology.solve
    orig_shared_solve=traffic.SharedTrafficSolves.solve
    orig_shared_topo=traffic.SharedTrafficSolves.topology
    def build(*args,**kwargs):
        counts['cost_builds']+=1
        return orig_build(*args,**kwargs)
    def init(self,*args,**kwargs):
        counts['topology_builds']+=1
        return orig_init(self,*args,**kwargs)
    def solve(self,*args,**kwargs):
        counts['solver_calls']+=1
        return orig_solve(self,*args,**kwargs)
    def shared_solve(self,*args,**kwargs):
        before=self.hits
        result=orig_shared_solve(self,*args,**kwargs)
        counts['solver_hits']+=self.hits-before
        return result
    def shared_topo(self,*args,**kwargs):
        before=self.topology_hits
        result=orig_shared_topo(self,*args,**kwargs)
        counts['topology_hits']+=self.topology_hits-before
        return result
    async def independent(*args,**kwargs):
        kwargs.pop('shared_costs',None);kwargs.pop('shared_solves',None)
        return await traffic.refine(*args,**kwargs)
    rows=[]
    with patch.object(traffic,'build_traffic_costs',build),patch.object(SplitTopology,'__init__',init), \
         patch.object(SplitTopology,'solve',solve),patch.object(traffic.SharedTrafficSolves,'solve',shared_solve), \
         patch.object(traffic.SharedTrafficSolves,'topology',shared_topo):
        # Cold and warm matching runs; then replace every observation with
        # fresh evidence (open the previously closed segments).
        for epoch in ('closure','reopened'):
            if epoch=='closure':payload=data
            else:
                from dataclasses import replace
                payload={k:tuple(replace(f,closed=False,relative=.7,absolute=25.) for f in v)
                         for k,v in data.items()}
            client.cache={k:Tile(v,time.monotonic()+3600.) for k,v in payload.items()}
            for i in range(opt.repeat):
                gc.collect()
                counts.clear()
                run=Run.for_refresh(client,settings)
                tick=time.perf_counter()
                out=await refine_joint_domains(client,settings,run,matcher,execute,plan,pp,
                    cache_only=True,open_nodes=opens,independent_upper=traffic_independent_witness,
                    _refine=independent if opt.independent else None)
                elapsed=time.perf_counter()-tick
                assert run.requests==0
                assert len({r.snapshot for r in out.evaluated})==1
                assert out.chosen is not None and out.chosen.verified
                # One construction per relevant snapshot in shared mode.
                if not opt.independent:assert counts['cost_builds']==1
                result=describe(out)
                rows.append(dict(epoch=epoch,repeat=i,elapsed_s=elapsed,
                    counts={k:counts[k] for k in ('cost_builds','topology_builds','solver_calls','solver_hits','topology_hits')},
                    result=result))
                del out,run
    rss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return dict(side=opt.side,fixed=opt.fixed,independent=opt.independent,
        graph_build_s=graph_build_s,static_s=static_s,
        walking_edges=len(pp['walking'].graph.edges),car_edges=len(pp['car'].graph.edges),
        open_nodes=len(opens),traffic_tiles=len(data),branches=len(plan.branches),
        median_s=statistics.median(r['elapsed_s'] for r in rows),
        total_s=sum(r['elapsed_s'] for r in rows),
        peak_rss_mib=rss/(1024**2 if sys.platform=='darwin' else 1024),
        rows=rows)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side',type=int,default=25)
    parser.add_argument('--fixed',action='store_true')
    parser.add_argument('--independent',action='store_true')
    parser.add_argument('--repeat',type=int,default=2)
    parser.add_argument('--output',required=True)
    opt=parser.parse_args()
    if opt.side<5 or opt.side%4!=1 or opt.repeat<1:
        parser.error('Side must be 4k+1 and repeat must be positive')
    report=asyncio.run(benchmark(opt))
    with open(opt.output,'w',encoding='utf-8') as f:json.dump(report,f,indent=2)
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
