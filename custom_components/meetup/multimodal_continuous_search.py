"""Bounded continuous search over explicit joint route-template cells.

AP11 supplies the exact affine relaxation. The caller must cover the real
route domain by the roots, establish valid cost lower models, and verify
actual route witnesses. An empty relaxation is proof; a rejected sample is
not. This module does not enumerate OSM paths or certify map completeness.
"""
from dataclasses import dataclass, replace
from fractions import Fraction as F
from heapq import heappop, heappush
from itertools import count
from math import inf

from .multimodal_continuous import _interval, arrival_lines, exact_minimax


@dataclass(frozen=True, slots=True)
class Template:
    intercept: F
    slopes: tuple
    domains: tuple
    terminal_slope: F = F(0)
    orders: tuple = ()
    # Opaque caller-owned path identity, retained when a cell is split.
    identity: object = None

    def __post_init__(self):
        object.__setattr__(self, 'intercept', F(self.intercept))
        object.__setattr__(self, 'slopes', tuple(map(F,self.slopes)))
        object.__setattr__(self, 'domains', tuple(_interval(d) for d in self.domains))
        object.__setattr__(self, 'terminal_slope', F(self.terminal_slope))
        object.__setattr__(self, 'orders', tuple(tuple(o) for o in self.orders))
        n=len(self.domains)
        if n>2 or len(self.slopes)!=n or any(len(o)!=2 or any(type(i) is not int or not 0<=i<=n for i in o) for o in self.orders):
            raise ValueError('Invalid template')

    def cost(self,x,z):
        return self.intercept+self.terminal_slope*x+sum(a*v for a,v in zip(self.slopes,z))


@dataclass(frozen=True, slots=True)
class Cell:
    templates: tuple
    terminal: tuple = (F(0),F(1))

    def __post_init__(self):
        object.__setattr__(self,'templates',tuple(self.templates))
        object.__setattr__(self,'terminal',_interval(self.terminal))
        if not 1<=len(self.templates)<=4 or any(not isinstance(t,Template) for t in self.templates):
            raise ValueError('Invalid joint cell')

    def groups(self):
        return tuple(arrival_lines(t.intercept,t.slopes,t.domains,terminal=self.terminal,
                                   terminal_slope=t.terminal_slope,orders=t.orders) for t in self.templates)

    def split(self):
        # Bisect the widest fraction interval. All dimensions eventually
        # shrink on an infinite branch; zero slopes do not hide legality.
        widths=[(self.terminal[1]-self.terminal[0],-1,-1)]
        widths.extend((hi-lo,i,j) for i,t in enumerate(self.templates) for j,(lo,hi) in enumerate(t.domains))
        width,i,j=max(widths)
        if not width:return ()
        lo,hi=self.terminal if i<0 else self.templates[i].domains[j]
        mid=(lo+hi)/2
        result=[]
        for domain in ((lo,mid),(mid,hi)):
            if i<0:result.append(replace(self,terminal=domain))
            else:
                ts=list(self.templates);ds=list(ts[i].domains);ds[j]=domain
                ts[i]=replace(ts[i],domains=tuple(ds))
                result.append(replace(self,templates=tuple(ts)))
        return tuple(result)


@dataclass(frozen=True, slots=True)
class Witness:
    cell: Cell
    terminal: F
    transfers: tuple
    times: tuple
    payload: object = None

    @property
    def seconds(self):return max(self.times)


def _sample(cell,groups):
    """A relative-interior sample of the closed order-polytope relaxation.

    Projection onto x is an interval for each convex source polytope.
    Average its feasible vertex assignments at the common midpoint. This
    can find a positive ride when the relaxed optimum has zero length.
    """
    lo=max(min(l.lo for l in g) for g in groups)
    hi=min(max(l.hi for l in g) for g in groups)
    if lo>hi:return None
    x=(lo+hi)/2;zs=[]
    for g,t in zip(groups,cell.templates):
        active=tuple(l.witness(x) for l in g if l.lo<=x<=l.hi)
        if not active:return None
        zs.append(tuple(sum(z[j] for z in active)/len(active) for j in range(len(t.domains))))
    return x,tuple(zs)


@dataclass(frozen=True, slots=True)
class ContinuousSearch:
    best: Witness | None
    lower_seconds: object
    pending: tuple
    processed: int
    exact: int
    empty: int
    pruned: int
    tolerance: F

    @property
    def upper_seconds(self):return inf if self.best is None else self.best.seconds

    @property
    def gap(self):return inf if self.best is None else self.upper_seconds-self.lower_seconds

    @property
    def within_tolerance(self):return self.best is not None and self.gap<=self.tolerance

    @property
    def proven_infeasible(self):return self.best is None and not self.pending and self.lower_seconds==inf


def search_cells(roots,verify,*,classify=None,initial=None,tolerance=0,max_cells=128,check=None):
    """Best-first continuous B&B; closed affine cells need no subdivision.

    verify(cell,x,z) returns (actual individual seconds,payload) for a
    feasible witness, or None. classify(cell) optionally proves 'exact'
    (every relaxed point is feasible with the given affine costs) or
    'empty' (no legal point); otherwise return 'unknown'. These are proof
    contracts, not heuristics. The default assumes no such proof.
    An optional initial=(root,x,z) is revalidated by verify, even with
    zero relaxation budget. Never accept a bare unverified upper time.

    All real feasible points must be covered by roots and have costs >=
    their template affine costs. Nonnegative actual times permit the
    initial zero bound. A rejected or indivisible cell retains its bound;
    reaching a work limit never silently drops it. Cancellation via check
    propagates the caller's exception. Only max_cells popped cells incur
    relaxation work; root construction belongs to the caller's budget.
    """
    tolerance=F(tolerance)
    if tolerance<0 or type(max_cells) is not int or max_cells<0:
        raise ValueError('Invalid continuous search budget')
    classify=classify or (lambda cell:'unknown')
    check=check or (lambda:None)
    serial=count();heap=[];stalled=[];discarded=inf
    best=None;processed=exact=empty=pruned=0
    initial_root=None if initial is None else initial[0]
    has_initial=False;dimension=None
    for cell in roots:
        check()
        if not isinstance(cell,Cell):raise ValueError('Invalid root cell')
        if dimension is None:dimension=len(cell.templates)
        elif dimension!=len(cell.templates):raise ValueError('Inconsistent joint source count')
        has_initial=has_initial or cell==initial_root
        heappush(heap,(F(0),next(serial),cell))

    def evaluate(cell,x,z):
        nonlocal best
        x=F(x);z=tuple(tuple(map(F,row)) for row in z)
        if not cell.terminal[0]<=x<=cell.terminal[1] or len(z)!=len(cell.templates):
            raise ValueError('Witness outside continuous cell')
        for model,row in zip(cell.templates,z):
            coords=row+(x,)
            if len(row)!=len(model.domains) or any(not l<=v<=r for v,(l,r) in zip(row,model.domains)) or any(coords[i]>coords[j] for i,j in model.orders):
                raise ValueError('Witness outside continuous cell')
        check();value=verify(cell,x,z)
        if value is None:return None
        times,payload=value;times=tuple(map(F,times))
        if len(times)!=len(cell.templates) or any(t<0 or t<model.cost(x,row) for t,model,row in zip(times,cell.templates,z)):
            raise ValueError('Verified witness violates continuous lower model')
        witness=Witness(cell,x,z,times,payload)
        if best is None or witness.seconds<best.seconds:best=witness
        return witness

    if initial is not None:
        if not has_initial or evaluate(*initial) is None:
            raise ValueError('Initial incumbent is not a verified root witness')

    while heap and processed<max_cells:
        check()
        inherited,_,cell=heappop(heap)
        if best is not None and inherited>=best.seconds-tolerance:
            discarded=min(discarded,inherited);pruned+=1;continue
        processed+=1
        status=classify(cell)
        if status not in ('exact','empty','unknown'):raise ValueError('Invalid cell classification')
        if status=='empty':empty+=1;continue
        groups=cell.groups();optimum=exact_minimax(groups)
        if optimum is None:empty+=1;continue
        value,x,lines=optimum;lower=max(inherited,F(0),value)
        if best is not None and lower>=best.seconds-tolerance:
            discarded=min(discarded,lower);pruned+=1;continue
        z=tuple(l.witness(x) for l in lines)
        witness=evaluate(cell,x,z)
        if witness is not None and witness.seconds<lower:
            raise ValueError('Verified witness violates inherited bound')
        if status=='exact':
            if witness is None or witness.times!=tuple(t.cost(x,row) for t,row in zip(cell.templates,z)):
                raise ValueError('Exact cell lacks its affine witness')
            exact+=1;continue
        # A verified relaxed minimizer also closes an otherwise unknown cell.
        if witness is not None and witness.seconds==lower:
            exact+=1;continue
        sample=_sample(cell,groups)
        if sample is not None and sample!=(x,z):evaluate(cell,*sample)
        if best is not None and lower>=best.seconds-tolerance:
            discarded=min(discarded,lower);pruned+=1;continue
        children=cell.split()
        if not children:stalled.append((lower,cell));continue
        for child in children:heappush(heap,(lower,next(serial),child))
    pending=tuple((lb,cell) for lb,_,cell in sorted(heap))+tuple(stalled)
    upper=inf if best is None else best.seconds
    lower=min(upper,discarded,min((lb for lb,_ in pending),default=inf))
    return ContinuousSearch(best,lower,pending,processed,exact,empty,pruned,tolerance)
