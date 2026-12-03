"""Read-only scenario costs from the final common layered traffic evidence.

This is the restricted verified-upper model, not an estimate of unknown
traffic. Recovery itself is still performed on the static graph exactly
as in run_layered. All branches use the same cuts, rates and stop rules
for their traffic evaluation. Never fetch, pin, renew or mutate Run here.
"""
from dataclasses import dataclass,replace
from types import MappingProxyType

from ..cancellation import check_cancelled
from ..multimodal_split import SplitTopology,candidate_transfers
from .multimodal import lower_model


@dataclass(frozen=True,slots=True,eq=False)
class FrozenScenarioTraffic:
    profile: object
    nominal: object
    lower: object
    upper: object
    allowed: frozenset
    stops: object
    snapshot: tuple
    run: object

    def matches(self,run):
        return _matches(run,self.run,self.snapshot)

    def solve(self,profiles,problem,*,open_nodes=(),cancel=None):
        check_cancelled(cancel)
        if profiles['car'] is not self.profile:raise ValueError('Scenario traffic profile mismatch')
        overlays=(self.nominal,self.lower,self.upper)
        problem=problem.with_traffic_targets(overlays,self.stops,cancel=cancel)
        cuts=candidate_transfers(profiles,problem.sources,target_attachments=problem.target_attachments,
                                 overlays=overlays,stop_ranges=(self.stops,),cancel=cancel)
        return SplitTopology(profiles,cuts,cancel=cancel).solve(
            problem.sources,target_point=problem.target_point,target_attachments=problem.target_attachments,
            geometric=problem.geometric,overlay=self.upper,allowed_arcs=self.allowed,
            stop_ranges=self.stops,open_nodes=open_nodes,cancel=cancel)


def _matches(run,original,snapshot):
    return (run is not None and run is original and len(run.snapshot)==len(snapshot) and
            all(run.snapshot.get(k) is v for k,v in snapshot))


@dataclass(frozen=True,slots=True,eq=False)
class ScenarioEvidence:
    """Small references to matching data only, not routes/search labels."""
    profile: object
    rows: tuple
    run: object
    snapshot: tuple

    def matches(self,run):
        return _matches(run,self.run,self.snapshot)

    def prepare(self,*,cancel=None):
        if not self.matches(self.run):return None
        model=freeze_scenario_traffic(self.profile,self.rows,self.run,cancel=cancel)
        return model if self.matches(self.run) else None


def capture_scenario_traffic(profile,rows,run):
    """Defer graph-sized comparisons until sensitivity actually runs.

    Map expansions may perform many solves. Only retain references to
    matching data, strip all route/branch labels, and do not build a
    second overlay or scan observations for every expansion.
    """
    if run is None or not rows:return None
    slim=tuple(replace(row,branch=None,traffic=replace(row.traffic,
        static=None,optimistic=None,nominal=None,upper=None,problem=None)) for row in rows)
    return ScenarioEvidence(profile,slim,run,tuple(run.snapshot.items()))


def freeze_scenario_traffic(profile,rows,run,*,cancel=None):
    """Reuse graph-wide observations, not the winning route's path evidence.

    Each traffic refinement has already been repeated on the final Run
    snapshot. Verify that every evaluated row represents the same graph
    model, including unverified losing rows. A discrepancy leaves optional
    uncertainty unavailable, never changes the selected route. Empty
    evidence is valid: controlled unknown arcs stay excluded, and a
    wholly independent walking witness may still be verified.
    """
    check_cancelled(cancel)
    rows=tuple(rows)
    if run is None or not rows:return None
    first=rows[0];tr=first.traffic
    nominal,upper=tr.overlay,tr.upper_overlay
    if nominal is None or upper is None or nominal.profile is not profile or upper.profile is not profile:
        return None
    for row in rows:
        check_cancelled(cancel)
        t=row.traffic
        if (row.snapshot!=first.snapshot or t.vector_tiles!=tr.vector_tiles or t.raster_tiles!=tr.raster_tiles
                or t.overlay is None or t.upper_overlay is None or t.overlay.profile is not profile
                or t.upper_overlay.profile is not profile or t.overlay.times!=nominal.times
                or t.overlay.pieces!=nominal.pieces or t.upper_overlay.times!=upper.times
                or t.upper_overlay.pieces!=upper.pieces or t.allowed!=tr.allowed
                or t.stops!=tr.stops or t.observations!=tr.observations or t.pieces!=tr.pieces):
            return None
    if any(('vector',t) not in run.snapshot for t in tr.vector_tiles) or any(
            ('raster',t) not in run.snapshot for t in tr.raster_tiles):return None
    lower=lower_model(profile,tr.observations,tr.pieces)
    check_cancelled(cancel)
    return FrozenScenarioTraffic(profile,nominal,lower,upper,frozenset(tr.allowed),
                                 MappingProxyType({j:tuple(r) for j,r in tr.stops.items()}),
                                 tuple(run.snapshot.items()),run)
