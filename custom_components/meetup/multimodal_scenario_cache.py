"""Bounded replay of completed joint solves within one static GPS sample.

Never use this cache for production map-boundary proofs or traffic. The
sensitivity estimator needs exact finite-model routes, not boundary labels.
The entire joint input remains in the key: a free meeting is NOT separable.
"""
from collections import OrderedDict
from .cancellation import check_cancelled

MAX_ROWS=24
MAX_ITEMS=32768


class ScenarioSolveCache:
    def __init__(self,profiles,sample=None,entries=(),hits=0):
        self.profiles=profiles
        self.sample=sample
        self.rows=OrderedDict(entries)
        self.items=sum(cost for cost,_ in self.rows.values())
        self.hits=hits

    def begin(self,sample):
        if self.sample!=sample:
            self.sample=sample
            self.rows.clear()
            self.items=0

    def snapshot(self):
        return tuple(self.rows.items())

    def solve(self,problem,*,charge,charge_result,cancel=None):
        check_cancelled(cancel)
        if self.sample is None or any(s.traffic for s in problem.sources):
            raise ValueError('Scenario cache requires a static sample')
        key=(problem.sources,problem.target_point,problem.target_attachments,problem.geometric)
        if key in self.rows:
            self.rows.move_to_end(key)
            self.hits+=1
            return self.rows[key][1]
        charge()
        result=problem.solve(self.profiles,cancel=cancel)
        charge_result(result)
        cost=1+sum(1+len(s.starts)+len(s.car_starts)+len(s.car_targets) for s in problem.sources)
        cost+=sum(len(a) for a in (problem.target_attachments or ()))
        cost+=sum(1+len(r.steps) for r in result.routes)
        if cost<=MAX_ITEMS:
            self.rows[key]=(cost,result)
            self.items+=cost
            while len(self.rows)>MAX_ROWS or self.items>MAX_ITEMS:
                _,(removed,_)=self.rows.popitem(last=False)
                self.items-=removed
        return result
