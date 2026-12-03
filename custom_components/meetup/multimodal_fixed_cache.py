"""Exact source-local fixed-goal reuse for static GPS sensitivity only.

The shared finite transfer domain is part of every cache key. No
boundary proof, traffic comparison or recovery decision is cached.
"""
from collections import OrderedDict
from .cancellation import check_cancelled
from .multimodal import LocalResult,solve_local
from .multimodal_split import SplitTopology,candidate_transfers

MAX_ROWS=96
MAX_ITEMS=32768


class FixedSourceCache:
    def __init__(self,profiles,entries=(),*,reuse_relaxed_potential=True):
        self.profiles=profiles
        self.reuse_relaxed_potential=reuse_relaxed_potential
        self.rows=OrderedDict(entries)
        self.items=sum(cost for cost,_ in self.rows.values())
        self.hits=0
        self.potential_hits=0
        self.topology_key=None
        self.topology=None

    def snapshot(self):
        # Immutable complete witnesses, no live search or split graph.
        return tuple(self.rows.items())

    def solve(self,profiles,problem,*,charge,charge_result,cancel=None):
        if profiles is not self.profiles or problem.target_point is None or problem.target_attachments is None or any(s.traffic for s in problem.sources):
            raise ValueError('Fixed GPS cache requires identical static profiles and a fixed goal')
        check_cancelled(cancel)
        split=any(s.mode=='taxi' for s in problem.sources)
        cuts=candidate_transfers(profiles,problem.sources,target_attachments=problem.target_attachments,cancel=cancel) if split else {}
        topology_key=(split,tuple(sorted(cuts.items())))
        rows=[]
        for source,targets in zip(problem.sources,problem.target_attachments):
            check_cancelled(cancel)
            key=(topology_key,problem.target_point,problem.geometric,source,targets)
            if key in self.rows:
                self.rows.move_to_end(key)
                self.hits+=1
                _,result=self.rows[key]
            else:
                charge(source_count=1)
                if split:
                    if self.topology_key!=topology_key:
                        self.topology=SplitTopology(profiles,cuts,cancel=cancel)
                        self.topology_key=topology_key
                    extra={}
                    if (self.reuse_relaxed_potential and source.mode=='taxi' and problem.geometric
                            and sum(len(p.graph.edges) for p in profiles.values())>=1000):
                        from .multimodal_gps_potential import gps_fixed_potential
                        potential,hit=gps_fixed_potential(profiles,self.topology,source,targets,cancel=cancel)
                        self.potential_hits+=int(hit)
                        extra['fixed_potentials']=(potential,)
                    result=self.topology.solve((source,),target_point=problem.target_point,
                        target_attachments=(targets,),geometric=problem.geometric,cancel=cancel,**extra)
                else:
                    result=solve_local(profiles,(source,),target_point=problem.target_point,
                        target_attachments=(targets,),geometric=problem.geometric,cancel=cancel)
                check_cancelled(cancel)
                charge_result(result)
                # Account for retained attachment keys and route steps,
                # not just the number of rows. Never retain search labels.
                cost=1+len(targets)+len(source.starts)+len(source.car_starts)+len(source.car_targets)+sum(1+len(fs) for _,fs in topology_key[1])+sum(1+len(r.steps) for r in result.routes)
                if cost<=MAX_ITEMS:
                    self.rows[key]=(cost,result)
                    self.items+=cost
                    while len(self.rows)>MAX_ROWS or self.items>MAX_ITEMS:
                        _,(removed,_)=self.rows.popitem(last=False)
                        self.items-=removed
            rows.append(result)
        feasible=all(r.routes for r in rows)
        return LocalResult(problem.target_point if feasible else None,
            tuple(r.routes[0] for r in rows) if feasible else (),
            sum(r.settled for r in rows),tuple(r.cutoff[0] for r in rows))
