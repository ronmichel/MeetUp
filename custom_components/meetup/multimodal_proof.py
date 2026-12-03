"""Scope-matched certificates for the layered recovery model.

A feasible witness on the active graph is not automatically feasible
under a different strict GPS main-network hypothesis. Keep the global
physical floor independent of the loaded-model pair.
"""
from dataclasses import dataclass
from math import isfinite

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


def proof_metadata(*,global_lower,loaded_lower,seconds,verified,tolerance):
    """Compute each gap only from endpoints proved in the SAME scope."""
    upper=seconds if verified and isfinite(seconds) and seconds>=0 else None
    verified=upper is not None
    physical=bound_pair(global_lower,None,tolerance)
    loaded=bound_pair(loaded_lower,upper,tolerance)
    # The loaded map can still grow or remap a GPS hypothesis.
    # No data-source-specific certificate is part of the routing model.
    return dict(multimodal_route_verified=bool(verified),
                multimodal_upper_scope='loaded_conditional_recovery' if verified else 'unverified',
                multimodal_global_lower_seconds=physical.lower,
                multimodal_global_witness_stable=False,
                multimodal_global_upper_seconds=None,multimodal_global_gap_seconds=None,
                multimodal_global_within_tolerance=False,
                multimodal_global_proof_reason='global_recovery_or_map_unproved',
                multimodal_loaded_continuous_lower_seconds=loaded.lower,
                multimodal_loaded_continuous_upper_seconds=loaded.upper,
                multimodal_loaded_continuous_gap_seconds=loaded.gap,
                multimodal_loaded_continuous_within_tolerance=loaded.within)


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
