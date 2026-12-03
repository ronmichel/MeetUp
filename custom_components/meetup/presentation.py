"""Pure publication and departure planning; never mutates coordinator state."""
from datetime import datetime, timedelta
from math import isfinite, floor, ceil

from .const import IMMEDIATE_THRESHOLD_SECONDS,PROOF_FIELDS
from .proximity import ACCURACY_LIMIT_M

SCHEDULE_INTERVAL_SECONDS=300

def position_quality(accuracy):
    """Classify the reported radii of the GPS sample used by a plan."""
    if any(a is not None and a >= ACCURACY_LIMIT_M for a in accuracy):
        return 'low'
    return 'unknown' if any(a is None for a in accuracy) else 'good'


def plan_inputs(data):
    """Validate complete physical-person durations and speeds before planning."""
    values, speeds = data.get('individual_seconds'), data.get('speeds_kmh')
    if (data.get('route_available') is False
            or data.get('status') in ('initializing', 'waiting_for_gps', 'not_available', 'no_common_path', 'search_area_exhausted', 'stationary_conflict')
            or not isinstance(values, (list, tuple)) or len(values) < 2
            or ('person_count' in data and len(values) != data['person_count'])
            or not isinstance(speeds, (list, tuple)) or len(speeds) != len(values)
            or any(type(v) not in (int, float) or not isfinite(v) or v < 0
                   for v in (*values, *speeds))):
        return None
    return tuple(values), tuple(speeds), max(values)


def build_departure_plan(data, threshold=IMMEDIATE_THRESHOLD_SECONDS):
    """Relative advice for an immediate start of the slowest route, not a countdown."""
    inputs = plan_inputs(data)
    if inputs is None:
        count = data.get('person_count', 0)
        count = count if type(count) is int and 2 <= count <= 4 else 0
        return {'departure_statuses': [None] * count, 'departure_delays_seconds': [None] * count}
    values, speeds, upper = inputs
    # A short trip needs no departure schedule, but it does not establish
    # that the physical sources share a location. Use the same proximity
    # classification as the stationary-anchor logic.
    together = data.get('calculation_mode') == 'co_located' and data.get('status') == 'co_located'
    statuses, delays = [], []
    for value, speed in zip(values, speeds):
        delay = max(0., upper - value)
        if speed == 0:
            status, delay = 'stationary', None
        elif together:
            status, delay = 'already_together', 0
        elif delay <= threshold:
            status, delay = 'leave_now', 0
        else:
            status, delay = 'wait', round(delay)
        statuses.append(status)
        delays.append(delay)
    return {'departure_statuses': statuses, 'departure_delays_seconds': delays}


SCHEDULE_KEYS = ('meeting_timestamp', 'departure_timestamps', 'schedule_reference_timestamp')


def add_schedule(data, now, previous=None, *, snapshot=None):
    """Static departure advice plus optional, throttled UTC forecasts.

    Short trips never have absolute timestamps. Longer forecasts share a
    reference for at most five minutes, renewing at the first expiry or
    route change. Every emitted offset exceeds the immediate threshold,
    so unchanged routes cannot trigger a sub-minute renewal.
    """
    out = {k:v for k,v in data.items() if k not in SCHEDULE_KEYS}
    out.update(build_departure_plan(data))
    inputs = plan_inputs(data)
    if inputs is None:
        return out
    values, speeds, upper = inputs
    if data.get('calculation_mode') == 'co_located' or upper <= IMMEDIATE_THRESHOLD_SECONDS:
        return out
    reference = now
    previous = previous or {}
    if (tuple(previous.get('individual_seconds') or ()) == values
            and tuple(previous.get('speeds_kmh') or ()) == speeds
            and previous.get('snapshot') == snapshot):
        try:
            candidate = datetime.fromisoformat(previous['schedule_reference_timestamp'])
            age = (now - candidate).total_seconds()
            # Renew the whole plan at the earliest expiry, not just the
            # meeting time. All emitted offsets exceed the 60 s threshold.
            earliest = min((upper-v for v, status in zip(values, out['departure_statuses'])
                            if status == 'wait'), default=upper)
            if (0 <= age < SCHEDULE_INTERVAL_SECONDS
                    and candidate + timedelta(seconds=earliest) > now):
                reference = candidate
        except (KeyError, TypeError, ValueError, OverflowError):
            pass
    try:
        meeting = reference + timedelta(seconds=upper)
        departures = [reference + timedelta(seconds=upper-v) if status == 'wait' else None
                      for v, status in zip(values, out['departure_statuses'])]
    except OverflowError:
        return out
    out['meeting_timestamp'] = meeting.isoformat()
    out['departure_timestamps'] = [t.isoformat() if t is not None else None for t in departures]
    out['schedule_reference_timestamp'] = reference.isoformat()
    return out


def presentation_status(data):
    """Translate the model classification into the actionable HA enum state.

    Keep reason text and raw model status separately. When several limitations
    apply, the OSM blocker is the first actionable one, except a traffic
    configuration/authentication failure (which cannot be fixed by map work).
    """
    status = data.get('status')
    reason = data.get('reason') or ''
    traffic = data.get('traffic_reason')
    enabled = any(data.get('traffic_enabled') or ())
    if data.get('mode_change_pending'):
        return status
    # A local proximity result requires no road/traffic queries.
    traffic_relevant = enabled and status not in ('co_located', 'stationary_conflict', 'waiting_for_gps')
    if traffic_relevant:
        if traffic == 'no_api_key': return 'traffic_api_key_missing'
        if traffic in ('auth_disabled', 'http_401', 'http_403'): return 'traffic_auth_failed'
    if status not in ('provisional', 'not_available', 'no_common_path'):
        return status
    # A completed failure is not merely the cooldown it caused.
    if reason.startswith(('OSM download failed', 'Cannot read persistent Overpass budget', 'Cannot persist tile')):
        return 'osm_download_failed'
    if status != 'provisional' and not data.get('search_pending') and not traffic_relevant:
        return status
    if data.get('search_pending') or status == 'provisional':
        if reason.startswith(('Daily Overpass request', 'Daily Overpass download', 'Overpass cooldown',
                              'Waiting for mandatory start tiles', 'Waiting for next permitted tile download',
                              'Waiting for Overpass tile download', 'Waiting for local PBF index',
                              'Waiting for tile maintenance')):
            block = data.get('overpass_block_reason')
            if reason.startswith('Waiting for local PBF index'):
                return 'waiting_for_osm_tiles'
            if reason.startswith('Waiting for Overpass tile download') and data.get('overpass_download_pending'):
                return 'waiting_for_osm_tiles'
            budget_status = {'request_budget': 'waiting_for_request_budget',
                             'download_budget': 'waiting_for_download_budget',
                             'cooldown': 'waiting_for_overpass'}.get(block)
            if budget_status: return budget_status
            if reason.startswith('Waiting for tile maintenance'): return 'waiting_for_tile_maintenance'
            return 'waiting_for_osm_tiles'
        if reason.startswith('GPS changed during'): return 'gps_changed_recalculating'
        if reason.startswith('Local search step limit'): return 'osm_search_step_limit'
    if status == 'provisional':
        if data.get('tile_conflicts') or data.get('tile_missing_refs') or data.get('tile_car_conflicts') or data.get('tile_car_missing_refs') or reason.startswith('OSM tile versions conflict'):
            return 'osm_data_conflict'
        if reason.startswith('Search area limit') and not (data.get('route_available') and traffic in ('optimality_unproven','unobserved_or_ambiguous_path')):
            return 'search_area_exhausted'
        if data.get('map_cache_expired') or reason.startswith('Map cache expired'): return 'osm_cache_expired'
        if data.get('snap_failed_sources') or reason.startswith('Nearest snap disconnected'): return 'snap_unresolved'
    if traffic_relevant:
        if traffic == 'snapshot_expired': return 'waiting_for_traffic_refresh'
        if traffic == 'osm_first': return 'waiting_for_osm_tiles'
        if traffic == 'budget_exhausted': return 'waiting_for_traffic_budget'
        if traffic in ('backoff', 'http_429'): return 'waiting_for_traffic_retry'
        if traffic in ('refresh_limit', 'time_limit'): return 'waiting_for_traffic_limit'
        if traffic == 'cache_only': return 'waiting_for_traffic_cache'
        if traffic == 'cache_not_permitted': return 'traffic_cache_not_permitted'
        if traffic == 'ledger_error': return 'traffic_budget_error'
        if traffic == 'traffic_no_route': return 'traffic_route_unavailable'
        if traffic in ('fetch_error', 'expired') or (isinstance(traffic,str) and traffic.startswith('http_')):
            return 'traffic_download_failed'
        if traffic == 'unobserved_or_ambiguous_path': return 'traffic_matching_incomplete'
        if traffic == 'optimality_unproven': return 'traffic_optimality_unproven'
        if data.get('traffic_result_hidden'): return 'waiting_for_traffic'
        if data.get('traffic_path_model_complete') and not data.get('traffic_joint_model_within_tolerance'):
            return 'traffic_optimality_unproven'
        if status == 'provisional':
            if data.get('traffic_joint_model_within_tolerance'): return 'traffic_model_within_tolerance'
            if data.get('traffic_status') in ('vector_model', 'green_interval_model', 'partial'): return 'traffic_model_estimate'
    if status == 'provisional':
        if data.get('search_pending') or reason.startswith('Search region needs expansion'): return 'osm_search_incomplete'
        return 'optimization_not_certified'
    return status


def mark_incomplete_traffic(out):
    """Free-flow/partial traffic is an available estimate, not no route.

    Keep actionable failure reasons independently of the visible status.
    A stale estimate must not be relabelled as freshly computed free flow.
    """
    if (not any(out.get('traffic_enabled') or ()) or
            out.get('calculation_mode')=='co_located' or not out.get('route_available')
            or out.get('mode_change_pending')):
        return
    states=out.get('traffic_path_states') or {}
    missing=any(states.get(k,0) for k in ('unknown','partial_vector',
        'raster_unknown','raster_needs_vector','raster_estimate','ambiguous'))
    incomplete=bool(out.get('traffic_data_incomplete',missing)
        or out.get('traffic_estimate_selected')
        or out.get('traffic_snapshot_expired')
        or out.get('traffic_path_model_complete') is False
        or out.get('traffic_status') in ('pending','unavailable','paused_or_cache_only'))
    if out.get('multimodal_no_car_traffic') and out.get('traffic_path_model_complete'):
        incomplete=False
    out['traffic_data_incomplete']=incomplete
    if not incomplete:return
    out['traffic_action_status']=presentation_status(out)
    out['traffic_eta_scope']='stale_estimate' if out.get('traffic_snapshot_expired') else 'observed_and_freeflow_estimate'
    out['traffic_verified']=False
    out['traffic_model_complete']=False
    out['traffic_model_within_tolerance']=False
    out['traffic_joint_model_within_tolerance']=False
    out['traffic_model_local_within_tolerance']=False
    out['traffic_path_model_complete']=False
    out['within_tolerance']=False
    out['boundary_checked']=False
    out['upper_bound_seconds']=None
    out['optimality_gap_seconds']=None
    out['traffic_model_gap_seconds']=None
    if out.get('multimodal_joint_domain'):
        out['multimodal_route_verified']=False
        out['multimodal_search_satisfied']=False
        for key in PROOF_FIELDS:
            if key.endswith(('_upper_seconds','_gap_seconds')):out[key]=None
            elif key.endswith('_within_tolerance'):out[key]=False
        out['multimodal_upper_scope']='unverified'
        out['multimodal_gap_scope']='unavailable'


def apply_green_eta(data, result, groups, *, expanded=False):
    """Display the nominal ETA without changing the feasible upper witness.

    Keep individual times in the same source order as the caller. Bounds
    are always expressed in seconds; publication rounds them outward.
    """
    nominal=list(result['traffic_green_nominal_individual_seconds'])
    pessimistic=list(result['traffic_green_upper_individual_seconds'])
    eta=max(nominal);upper=max(pessimistic)
    raw_lower=data.get('lower_bound_seconds')
    lower=min(eta,raw_lower) if raw_lower is not None else 0.
    data.update(individual_seconds=groups.expand(nominal) if expanded else nominal,
                travel_seconds=eta,minutes=round(eta/60,2),optimal_travel_seconds=eta,
                lower_bound_seconds=lower,upper_bound_seconds=upper,
                optimality_gap_seconds=max(0.,upper-lower),
                traffic_green_nominal_individual_seconds=groups.expand(nominal),
                traffic_green_upper_individual_seconds=groups.expand(pessimistic))
    if result.get('multimodal_joint_domain'):
        # Raster ETA is display-only, not a replacement for the verified
        # witness or its physical lower floor.
        from .multimodal_proof import preserve_proof_publication
        preserve_proof_publication(data,result)


def classify_published_model(out):
    """Classify the optimization proof, independently of live-data certainty.

    Internal traffic results stay provisional for retry and memo decisions.
    Only a visible, current joint certificate may promote the HA result.
    """
    if not any(out.get('traffic_enabled') or ()) or out.get('calculation_mode')=='co_located':
        visible=bool(out.get('route_available'))
        if visible and out.get('status') in ('optimal_model','within_tolerance'):
            out.update(estimate=False,model_status=out['status'])
        elif visible and (out.get('model_status')=='provisional' or out.get('status')=='provisional'):
            out.update(estimate=True,model_status='estimate',within_tolerance=False)
            if out.get('status') in ('optimization_not_certified','provisional'):
                out['status']='estimate'
        else:
            out['estimate']=False
        return
    visible=bool(out.get('route_available'))
    if out.get('traffic_bound_scope')=='frozen_matched_model':
        out['bound_scope']='traffic_snapshot_conditional_model'
    lower=out.get('traffic_joint_lower_seconds');upper=out.get('traffic_incumbent_seconds')
    tolerance=out.get('optimization_tolerance_seconds')
    valid_bounds=all(type(v) in (int,float) and isfinite(v) and v>=0 for v in (lower,upper,tolerance))
    certified=bool(visible and (not out.get('multimodal_joint_domain') or out.get('multimodal_global_within_tolerance'))
                   and not out.get('traffic_data_incomplete')
                   and out.get('traffic_model_within_tolerance')
                   and out.get('traffic_joint_model_within_tolerance') and valid_bounds
                   and lower<=upper+1e-8 and upper-lower<=tolerance+1e-8
                   and not any(out.get(k) for k in ('traffic_snap_relaxed','traffic_static_map_pending',
                       'traffic_snapshot_expired','traffic_result_hidden','gps_snapshot_superseded','snap_recovery_uncertain','traffic_gps_recovery_assumed',
                       'mode_change_pending','tile_conflicts','tile_missing_refs','tile_car_conflicts','tile_car_missing_refs'))
                   and out.get('traffic_reason') not in ('osm_first','snapshot_expired','expired','no_api_key','auth_disabled','http_401','http_403'))
    out['traffic_model_within_tolerance']=certified
    out['within_tolerance']=certified
    out['estimate']=out['traffic_estimated']=visible and not certified
    out['traffic_live_estimate']=visible
    if certified:
        gap=max(0.,upper-lower)
        classification='optimal_model' if gap<=1e-8 else 'within_tolerance'
        out.update(status=classification,model_status=classification,
                   lower_bound_seconds=lower,upper_bound_seconds=upper,optimality_gap_seconds=gap,
                   traffic_model_gap_seconds=gap,boundary_checked=True,
                   bound_scope='traffic_snapshot_layered_model' if out.get('multimodal_model') else 'traffic_snapshot_joint_model')
        if not out.get('map_cache_expired'):
            out['reason']='Traffic snapshot model certified; live travel times may differ'
    elif visible:
        out['model_status']='estimate'
        if out.get('status') in ('traffic_model_estimate','traffic_model_within_tolerance',
                                  'traffic_optimality_unproven','optimization_not_certified','provisional',
                                  'within_tolerance','optimal_model'):
            out['status']='estimate'


def publication_data(data):
    """Round display-only diagnostics, leaving decisions and schedule raw.

    Bounds are rounded outward to preserve their meaning. Schedule timestamps
    have already been computed from raw durations. Never publish infinite costs.
    """
    out = dict(data)
    out.pop('traffic_snap_edges',None)
    out.pop('traffic_snap_positions',None)
    out.pop('route_paths',None)  # internal path witness, never HA history/diagnostics
    out['route_available'] = data.get('individual_seconds') is not None
    if out.get('multimodal_joint_domain'):
        from .multimodal_proof import preserve_proof_publication
        preserve_proof_publication(out,data)
        if not out.get('multimodal_global_within_tolerance') and out.get('status') in ('optimal_model','within_tolerance'):
            out['status']='provisional'
    mark_incomplete_traffic(out)
    if not out['route_available'] or out.get('mode_change_pending'):
        out.pop('route_geometry',None)
    displayed = presentation_status(out)
    # An available fallback ETA must not hide an actionable blocker.
    # Generic estimates may use the incomplete-data state; keep all
    # specific OSM, authentication, quota, retry and download statuses.
    if (out.get('traffic_data_incomplete') and out.get('route_available')
            and displayed in ('provisional','not_available','no_common_path',
                              'optimization_not_certified','traffic_model_estimate',
                              'traffic_matching_incomplete','traffic_optimality_unproven',
                              'traffic_model_within_tolerance','available','optimal')):
        displayed='traffic_data_incomplete'
    if displayed != out.get('status'):
        out['model_status'] = out.get('status')
        out['status'] = displayed
    classify_published_model(out)
    if out.get('multimodal_joint_domain'):
        invalid=not out.get('route_available') or any(out.get(k) for k in (
            'mode_change_pending','gps_snapshot_superseded','traffic_snapshot_expired',
            'tile_conflicts','tile_missing_refs','tile_car_conflicts','tile_car_missing_refs'))
        if invalid:
            # Do not expose a certified time from an old/hidden model.
            for key in PROOF_FIELDS:
                if key.endswith(('_upper_seconds','_gap_seconds')):out[key]=None
                elif key.endswith(('_within_tolerance','_recovery_stable','_witness_stable','_route_verified')):out[key]=False
            out['upper_bound_seconds']=None;out['optimality_gap_seconds']=None
            out['within_tolerance']=False;out['boundary_checked']=False
            out['multimodal_search_satisfied']=False
            out['multimodal_map_deferred']=False
            out.pop('multimodal_map_defer_reason',None)
            for key in ('traffic_incumbent_seconds','traffic_model_gap_seconds','traffic_local_gap_seconds'):
                if key in out:out[key]=None
            for key in ('traffic_verified','traffic_model_local_within_tolerance','traffic_path_model_complete'):
                if key in out:out[key]=False
            if out.get('gps_snapshot_superseded') or out.get('mode_change_pending'):
                for key in PROOF_FIELDS:
                    if key.endswith('_lower_seconds'):out[key]=None
                out['lower_bound_seconds']=None
            out['multimodal_upper_scope']='unverified'
            out['multimodal_gap_scope']='unavailable'
            out['multimodal_global_proof_reason']='published_witness_invalidated'
            if out.get('uncertainty_method') in ('gps_joint_static_scenarios','gps_joint_verified_traffic_scenarios'):
                # Sensitivity is conditional on the same route/map/model.
                # A stale snapshot cannot retain numeric scenario ranges.
                out.update(uncertainty_status='incomplete_scenarios',meeting_accuracy_m=None,
                           time_uncertainty_seconds=None,optimal_time_uncertainty_seconds=None,
                           sampled_earliest_seconds=None,sampled_latest_seconds=None,
                           uncertainty_scenarios=0,uncertainty_recovered_scenarios=0,
                           uncertainty_unique_scenarios=0)
            if out.get('status') in ('optimal_model','within_tolerance'):
                out['status']='estimate';out['model_status']='estimate';out['estimate']=True
        # Round the new scope-specific seconds outward like legacy bounds.
        for key in PROOF_FIELDS:
            v=out.get(key)
            if key.endswith(('_lower_seconds','_upper_seconds','_gap_seconds')) and v is not None:
                if not isfinite(v):out[key]=None
                elif key.endswith('_lower_seconds'):out[key]=max(0.,floor((v+1e-9)*1000)/1000)
                else:out[key]=max(0.,ceil((v-1e-9)*1000)/1000)
    # Minute bounds must use the same raw certificate as the seconds bounds.
    raw_bounds={key:out.get(key) for key in ('lower_bound_seconds','upper_bound_seconds')}
    for key in ('lower_bound_seconds','upper_bound_seconds','optimality_gap_seconds',
                'boundary_escape_lower_seconds','boundary_geometric_lower_seconds','boundary_graph_lower_seconds','search_next_lower_seconds','search_next_relevant_lower_seconds','traffic_lower_seconds','traffic_local_lower_seconds','traffic_model_gap_seconds','traffic_joint_lower_seconds','traffic_incumbent_seconds','traffic_local_gap_seconds','traffic_green_upper_seconds','traffic_optimistic_boundary_seconds','traffic_rematch_lower_seconds','traffic_outside_lower_seconds'):
        value = out.get(key)
        if value is None:
            continue
        if not isfinite(value):
            out[key] = None
        elif key in ('lower_bound_seconds','boundary_escape_lower_seconds','boundary_geometric_lower_seconds','boundary_graph_lower_seconds','search_next_lower_seconds','search_next_relevant_lower_seconds','traffic_lower_seconds','traffic_local_lower_seconds','traffic_joint_lower_seconds','traffic_optimistic_boundary_seconds','traffic_rematch_lower_seconds','traffic_outside_lower_seconds'):
            out[key] = max(0., floor((value+1e-9)*1000)/1000)
        else:
            # Match the solver's 1e-8 s comparison tolerance for the gap.
            epsilon = 1e-8 if key == 'optimality_gap_seconds' else 1e-9
            out[key] = max(0., ceil((value-epsilon)*1000)/1000)
    # Derive the minute display directly from raw seconds, not from the
    # already rounded seconds or the nearest-rounded minute fields.
    # The published minute interval must remain conservative as well.
    for key, seconds_key, rounding in (
        ('lower_bound_minutes', 'lower_bound_seconds', floor),
        ('upper_bound_minutes', 'upper_bound_seconds', ceil),
    ):
        if seconds_key in out:
            seconds = raw_bounds[seconds_key]
            if seconds is None or not isfinite(seconds):
                out[key] = None
            else:
                epsilon = 1e-9 if rounding is floor else -1e-9
                out[key] = max(0., rounding((seconds + epsilon) / 60 * 10000) / 10000)
    for key in ('travel_seconds', 'optimal_travel_seconds'):
        if key in out and out[key] is not None:
            out[key] = round(out[key], 3)
    for key in ('individual_seconds','traffic_green_nominal_individual_seconds','traffic_green_upper_individual_seconds'):
        if out.get(key) is not None:
            # Upper interval endpoints remain conservative after rounding.
            out[key] = [(max(0.,ceil((t-1e-9)*1000)/1000) if key=='traffic_green_upper_individual_seconds' else round(t,3))
                        if t is not None and isfinite(t) else None for t in out[key]]
    if out.get('boundary_graph_source_lower_seconds') is not None:
        out['boundary_graph_source_lower_seconds'] = [max(0., floor((v+1e-9)*1000)/1000) if isfinite(v) else None
                                                       for v in out['boundary_graph_source_lower_seconds']]
    if 'fixed_individual_lower_seconds' in out:
        out['fixed_individual_lower_seconds'] = [max(0., floor((t+1e-9)*1000)/1000) for t in out['fixed_individual_lower_seconds']]
    for key in ('distance_m', 'optimal_distance_m', 'max_pair_distance_m'):
        if out.get(key) is not None:
            out[key] = round(out[key], 2)
    for key in ('individual_m', 'snap_m', 'snap_clearance_m', 'snap_original_m'):
        if out.get(key) is not None:
            out[key] = [round(v, 2) if v is not None and isfinite(v) else None for v in out[key]]
    return out


