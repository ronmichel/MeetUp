"""Scope-matched certificates for the layered recovery model.

A feasible witness on the active graph is not automatically feasible
under a different strict GPS main-network hypothesis. Keep the global
physical floor independent of the loaded and finite-source pairs.
"""
from dataclasses import dataclass
from math import isfinite

from .cancellation import check_cancelled
from .multimodal import Layer,Segment
from .routing import radius_snaps


@dataclass(frozen=True,slots=True)
class BoundPair:
    lower: float | None
    upper: float | None
    gap: float | None
    within: bool


def bound_pair(lower,upper,tolerance):
    """No silent clamping of an inconsistent proof into an exact optimum."""
    if not isfinite(tolerance) or tolerance<0:raise ValueError('Invalid proof tolerance')
    if lower is not None and (not isfinite(lower) or lower<0):lower=None
    if upper is not None and (not isfinite(upper) or upper<0):upper=None
    if lower is not None and upper is not None:
        if lower>upper+1e-7:return BoundPair(None,upper,None,False)
        lower=min(lower,upper)
        gap=upper-lower
        return BoundPair(lower,upper,gap,gap<=tolerance+1e-8)
    return BoundPair(lower,upper,None,False)


def _node(graph,j,f):
    edge=graph.edges[j]
    return edge.u if f==0. else edge.v if f==1. else None


def walking_root_reason(graph,origin,radius,original,a):
    guard=getattr(graph,'connector_guard',None)
    if guard is None or not guard.complete:return 'connector_obstacles_unproved'
    edge=graph.edges[a.edge]
    if min(edge.u,edge.v)<0:return 'barrier_root_unproved'
    offset=a.seconds*original.walking_mps
    near=radius_snaps(graph,origin,min(radius,offset+.02))
    if not any(j==a.edge and abs(f-a.fraction)<=1e-12 for j,f,_ in near):
        return 'walking_projection_unproved'
    node=_node(graph,a.edge,a.fraction)
    for j,f,d in near:
        if j==a.edge and abs(f-a.fraction)<=1e-12:continue
        if d<=offset+.01 and (node is None or node<0 or _node(graph,j,f)!=node):
            return 'ambiguous_walking_projection'
    return None


def stable_pbf_walking_witness(profiles,branch,problem,result,snapshot,*,verified,cancel=None):
    """Sufficient (not necessary) stability proof for a pure-foot witness.

    Only stage-one all-Walking references are admitted. A strict Car
    main component can change due to remote roads, even with perfectly
    covered root balls. Recovery requiring failure of an earlier stage
    is also not invariant under additive map expansion. Do not equate
    a chosen snap with an independently proved stable one.

    Padded root coverage includes every source/target attachment and
    connector obstacle within its radius (the coverage safety margin is
    larger than ConnectorGuard's extra .25 m search). Full source ways
    and node tags are immutable. Added walking ways may add directions
    but do not remove a known directed walking edge. For a normal
    nearest snap, exclude ambiguous ties except exact identical positive
    OSM junctions. No virtual barrier-root identity is certified.

    The caller has already checked same-source provenance. The proof
    concerns this immutable PBF only, never worldwide OSM or live traffic.
    """
    if not verified:return False,'unverified_route'
    if snapshot is None or not snapshot.root_edges_covered:return False,'source_root_coverage_unproved'
    ref=branch.reference
    if any(m!='walking' for m in branch.reference_modes):return False,'vehicle_or_mixed_recovery_unproved'
    if ref.stage!=1 or ref.pending or ref.recovered or not ref.feasible:return False,'conditional_recovery_unproved'
    if (len(problem.sources)!=len(result.routes) or len(ref.problem.sources)!=len(result.routes)
            or not result.routes or problem.origins!=ref.problem.origins
            or problem.target_point!=ref.problem.target_point):
        return False,'witness_dimension_mismatch'
    graph=profiles['walking'].graph
    guard=getattr(graph,'connector_guard',None)
    if guard is None or not guard.complete:return False,'connector_obstacles_unproved'
    for i,(source,route,original) in enumerate(zip(problem.sources,result.routes,ref.problem.sources)):
        check_cancelled(cancel)
        if (route.start.layer==Layer.DRIVE or route.car_stop is not None or
                (route.target is not None and route.target.layer==Layer.DRIVE) or
                any(not isinstance(s,Segment) or s.layer==Layer.DRIVE for s in route.steps)):
            return False,'vehicle_witness_unproved'
        if (original.mode!='walking' or source.walking_mps!=original.walking_mps
                or len(original.starts)!=1 or route.start not in original.starts or route.start not in source.starts):
            return False,'changed_walking_attachment'
        reason=walking_root_reason(graph,ref.problem.origins[i],ref.radii[i],original,route.start)
        if reason is not None:return False,reason
        if problem.target_point is not None:
            if (route.target is None or ref.problem.target_attachments is None or
                    route.target not in ref.problem.target_attachments[i]):
                return False,'changed_walking_target'
    return True,'normal_walking_witness'


def proof_metadata(*,global_lower,loaded_lower,source_lower,seconds,verified,
                   source_stable,source_reason,tolerance):
    """Compute each gap only from endpoints proved in the SAME scope."""
    upper=seconds if verified and isfinite(seconds) and seconds>=0 else None
    verified=upper is not None
    physical=bound_pair(global_lower,None,tolerance)
    loaded=bound_pair(loaded_lower,upper,tolerance)
    source_stable=bool(source_stable and verified and source_lower is not None)
    source=bound_pair(source_lower,upper if source_stable else None,tolerance)
    # No provider currently certifies all worldwide OSM and strict-GPS
    # hypotheses. A source-scoped proof must never promote this pair.
    data=dict(multimodal_route_verified=bool(verified),
                multimodal_upper_scope='loaded_conditional_recovery' if verified else 'unverified',
                multimodal_global_lower_seconds=physical.lower,
                multimodal_global_witness_stable=False,
                multimodal_global_upper_seconds=None,multimodal_global_gap_seconds=None,
                multimodal_global_within_tolerance=False,
                multimodal_global_proof_reason='global_recovery_or_source_unproved',
                multimodal_loaded_continuous_lower_seconds=loaded.lower,
                multimodal_loaded_continuous_upper_seconds=loaded.upper,
                multimodal_loaded_continuous_gap_seconds=loaded.gap,
                multimodal_loaded_continuous_within_tolerance=loaded.within,
                multimodal_pbf_source_lower_seconds=source.lower,
                multimodal_pbf_source_upper_seconds=source.upper,
                multimodal_pbf_source_gap_seconds=source.gap,
                multimodal_pbf_source_within_tolerance=source.within,
                multimodal_pbf_source_recovery_stable=bool(source_stable),
                multimodal_pbf_source_witness_reason=source_reason)
    if source_lower is None:
        data.pop('multimodal_pbf_source_lower_seconds')
    return data


def preserve_proof_publication(data,result):
    """Keep nominal ETA separate from the verified frozen-model upper.

    Legacy fields remain for existing sensors. Their upper is a loaded
    witness, not a worldwide certificate; their numeric gap is diagnostic
    (global floor vs conditional incumbent), and absent without a witness.
    """
    if not result.get('multimodal_joint_domain'):return
    upper=result.get('multimodal_loaded_continuous_upper_seconds') if result.get('multimodal_route_verified') else None
    lower=result.get('multimodal_global_lower_seconds')
    pair=bound_pair(lower,upper,0.)
    data.update(upper_bound_seconds=pair.upper,lower_bound_seconds=pair.lower,
                optimality_gap_seconds=pair.gap,
                multimodal_gap_scope='physical_floor_vs_loaded_witness' if pair.gap is not None else 'unavailable')
    if not result.get('multimodal_global_within_tolerance'):
        data['within_tolerance']=False
        data['boundary_checked']=False
        data['traffic_joint_model_within_tolerance']=False
        data['traffic_model_within_tolerance']=False
