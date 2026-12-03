DOMAIN = 'meetup'
VERSION = '0.6.0'
IMMEDIATE_THRESHOLD_SECONDS = 60
DEPARTURE_STATUSES = ('already_together', 'leave_now', 'wait', 'stationary')
MIN_PERSONS = 2
MAX_PERSONS = 4
DEFAULT_PERSONS = 2
DEFAULT_SPEED = 5.0
MIB = 1024 * 1024
PLATFORMS = ['sensor', 'device_tracker', 'switch', 'select', 'number']
ATTRIBUTION = '© OpenStreetMap contributors — https://www.openstreetmap.org/copyright'
DEFAULTS = {'name':'MeetUp','interval':20,'movement':5,'optimization_tolerance':10,'max_snap':100,'car_target_recovery_m':500,'car_gps_recovery_m':500,'max_area':64,'cache_days':7,'max_gps_age_seconds':0,'daily_requests':24,'daily_mib':10,'max_response_mib':32,'cache_max_mib':0,'endpoint':'https://overpass-api.de/api/interpreter'}

DEFAULTS.update(pbf_path='', pbf_index_dir='', pbf_max_area=1024, overpass_fallbacks='auto')

DEFAULTS.update(traffic_api_key='', traffic_strategy='raster_first', traffic_vector_limit=190000, traffic_raster_limit=190000, traffic_reset_day=1, traffic_zoom=13, traffic_ttl=300, traffic_refresh_stationary=False, traffic_geometry_cache_mib=32)

# Detailed live status diagnostics; custom attributes are unrecorded via MATCH_ALL.
PROOF_FIELDS=(
    'multimodal_route_verified','multimodal_upper_scope',
    'multimodal_physical_access_upper_seconds','multimodal_eta_scope',
    'multimodal_position_hypothesis','multimodal_assumed_gps_correction_m',
    'multimodal_position_assumption_uncertain','multimodal_search_satisfied','multimodal_map_deferred','multimodal_map_defer_reason',
    'multimodal_global_witness_stable','multimodal_global_lower_seconds','multimodal_global_upper_seconds',
    'multimodal_global_gap_seconds','multimodal_global_within_tolerance',
    'multimodal_global_proof_reason',
    'multimodal_loaded_continuous_lower_seconds',
    'multimodal_loaded_continuous_upper_seconds',
    'multimodal_loaded_continuous_gap_seconds',
    'multimodal_loaded_continuous_within_tolerance',
    'multimodal_finite_lower_seconds','multimodal_finite_within_tolerance',
    'multimodal_reference_modes','multimodal_recovery_branches',
    'multimodal_recovery_evaluated','multimodal_recovery_unresolved',
    'multimodal_recovery_normal_subsumed',
    'multimodal_refinement_reason','multimodal_refinement_solves','multimodal_refinement_local_pending',
    'multimodal_refinement_improved','multimodal_refinement_gain_seconds',
)

DETAILS = (
    *PROOF_FIELDS, 'multimodal_gap_scope',
    'multimodal_model', 'multimodal_no_car_traffic', 'multimodal_proof_scope', 'snap_recovery_stage', 'snap_recovery_expanded', 'snap_recovery_uncertain', 'car_connector_speed_kmh', 'snap_domain_m', 'snap_candidate_counts', 'snap_target_candidate_counts', 'mixed_routing_enabled', 'car_start_walk_enabled', 'car_start_snap_correction_seconds', 'car_start_recovery', 'zone_target_mixed', 'zone_target_candidates', 'zone_target_walk_seconds', 'zone_start_alternative', 'car_start_walk_seconds', 'car_target_walk_seconds', 'car_drive_seconds', 'car_snap_search_stage', 'car_snap_search_radii_m', 'car_snap_search_candidate_counts', 'car_snap_search_target_counts', 'car_snap_search_reached_states', 'car_start_snap', 'car_target_snap',
    'boundary_fixed_pair_checks', 'boundary_sealed_walking_domains', 'graph_activations', 'graph_build_seconds', 'walking_incremental_builds', 'car_incremental_builds', 'mixed_solver_seconds', 'local_search_cache_hits', 'local_search_pbf_tiles_generated',
    'traffic_data_incomplete', 'traffic_action_status', 'traffic_eta_scope', 'traffic_estimate_selected', 'traffic_path_model_complete', 'traffic_optimistic_path_m_by_state', 'traffic_optimistic_uncertain_arcs', 'traffic_optimistic_issue_states', 'traffic_optimistic_effective_individual_seconds', 'traffic_path_raster_interval_m', 'traffic_vector_raster_mixed_arcs',
    'osm_pbf_status', 'osm_pbf_tiles', 'osm_overpass_tiles',
    'zone_sources', 'zone_walking_recovered', 'car_zero_drive_zone_egress', 'traffic_gps_recovery_sources', 'traffic_gps_recovery_assumed', 'traffic_start_blocked_sources', 'traffic_start_blocked_confirmed', 'traffic_blocked_start_target_m', 'traffic_zone_egress_radius_recovered', 'zone_prefer_nearest_target', 'zone_target_snap_recovered', 'traffic_map_deferred', 'traffic_global_lower_seconds', 'traffic_bound_scope', 'traffic_vector_tiles_matched', 'traffic_raster_tiles_matched', 'traffic_reverse_disconnected', 'traffic_reverse_checked_nodes', 'uncertainty_solver', 'uncertainty_work', 'estimate', 'traffic_live_estimate', 'model_status', 'mode_change_pending', 'traffic_result_hidden', 'calculation_mode', 'routing_groups', 'stationary_persons', 'fixed_target', 'fixed_individual_lower_seconds', 'effective_gps_accuracy_m',
    'snap_connector_model', 'snap_failed_sources', 'snap_failure_reason', 'travel_modes', 'walking_speeds_kmh', 'car_speed_cap_kmh', 'speed_semantics', 'car_model', 'car_unsupported_restrictions', 'meeting_candidate_model', 'traffic_status', 'traffic_enabled', 'traffic_model_complete', 'traffic_verified', 'traffic_raster_freeflow_model', 'traffic_green_tiles_used', 'traffic_green_upper_seconds', 'traffic_green_nominal_individual_seconds', 'traffic_green_upper_individual_seconds', 'traffic_path_states', 'traffic_match_counts', 'traffic_features', 'traffic_vector_tiles_used', 'traffic_raster_tiles_used', 'traffic_vector_monthly_used', 'traffic_raster_monthly_used', 'traffic_reason', 'traffic_local_lower_seconds', 'traffic_incumbent_seconds', 'traffic_local_gap_seconds', 'traffic_snap_relaxed', 'traffic_static_map_pending', 'traffic_model_local_within_tolerance', 'traffic_rematch_lower_seconds', 'traffic_optimistic_boundary_seconds','traffic_optimistic_boundary_scope','traffic_optimistic_boundary_relaxed','traffic_optimistic_boundary_reason', 'traffic_joint_lower_seconds', 'traffic_joint_model_within_tolerance', 'traffic_raster_relative_interval_arcs', 'traffic_raster_relative_unbounded_arcs', 'traffic_lower_seconds', 'traffic_model_gap_seconds', 'traffic_model_within_tolerance', 'traffic_map_model_within_tolerance', 'traffic_pending', 'traffic_closure_arcs', 'traffic_partial_closure_arcs', 'traffic_snap_changed', 'traffic_estimated', 'traffic_snapshot_expired', 'traffic_expired_tiles','traffic_refresh_due','traffic_tiles_past_ttl','traffic_outside_lower_seconds','traffic_geographic_sealed','traffic_bounded_ambiguity_arcs','traffic_ambiguity_upper_used', 'traffic_path_m_by_state', 'traffic_path_seconds_by_state', 'traffic_path_osm_gap_fallback_m', 'traffic_path_vector_observed_m', 'traffic_path_vector_observed_seconds', 'osm_tile_zoom', 'tile_car_conflicts', 'tile_car_missing_refs',
    'person_count', 'desired_person_count', 'slot_configuration_pending', 'configuration_error', 'unassigned_source_slots', 'effective_person_count', 'speeds_kmh', 'effective_speeds_kmh', 'travel_seconds', 'optimal_travel_seconds', 'max_pair_distance_m', 'map_cache_expired',
    'local_earliest_seconds', 'local_latest_seconds',
    'optimization_tolerance_seconds', 'optimality_gap_seconds', 'within_tolerance',
    'held_previous_point', 'optimal_latitude', 'optimal_longitude', 'optimal_distance_m',
    'input_gps_accuracy_m', 'meeting_accuracy_m', 'time_uncertainty_seconds',
    'optimal_time_uncertainty_seconds', 'uncertainty_method', 'uncertainty_status',
    'uncertainty_scope','uncertainty_unique_scenarios','uncertainty_reference_configurations',
    'uncertainty_reference_solves','uncertainty_reference_subsumed','uncertainty_work_units','uncertainty_work_accounting','uncertainty_fixed_source_cache_hits','uncertainty_fixed_potential_hits','uncertainty_moving_cache_hits',
    'uncertainty_hypothesis_status','uncertainty_hypothesis_scope','uncertainty_hypothesis_seconds','uncertainty_hypothesis_solves',
    'uncertainty_local_pending','uncertainty_completed_unique_scenarios','uncertainty_center_reused',
    'uncertainty_scenarios', 'uncertainty_failed_scenarios', 'uncertainty_recovered_scenarios',
    'sampled_earliest_seconds', 'sampled_latest_seconds',
    'tiles_required', 'tiles_cached', 'tiles_missing', 'tiles_missing_start', 'tiles_expired',
    'tile_count', 'tile_conflicts', 'tile_missing_refs', 'tile_duplicates',
    'tile_snapshot_mixed', 'osm_data_newest_timestamp',
    'tile_cache_total', 'tile_cache_size_bytes',
    'local_search_batches', 'local_search_tiles_added', 'search_evaluations',
    'joint_frontier_low_priority_tiles','joint_frontier_exploratory_tiles_added','joint_frontier_exploration_deferred','joint_map_budget_deferred',
    'search_frontier_tiles', 'search_area_km2', 'search_area_limit_km2', 'search_online_area_limit_km2',
    'search_next_lower_seconds', 'search_next_relevant_lower_seconds', 'fixed_unreachable_sources', 'route_available', 'search_pending', 'search_exhausted', 'search_strategy',
    'boundary_method', 'boundary_geometric_lower_seconds',
    'boundary_graph_checked', 'boundary_graph_skip_reason', 'boundary_graph_nodes', 'boundary_graph_lower_seconds',
    'boundary_graph_source_lower_seconds', 'boundary_graph_snap_radius_covered',
    'boundary_graph_infinite', 'boundary_graph_decisive', 'boundary_graph_avoids_expansion', 'boundary_graph_no_route',
    'walking_snap_network_pending', 'gps_snap_network_pending', 'walking_snap_recovered', 'local_tile_reads',
    'snap_covered', 'snap_clearance_m', 'snap_strategy', 'snap_original_m', 'snap_isolated_sources', 'snap_recovery_sources', 'snap_recovery_exhausted', 'uncertainty_scenarios_planned',
    'map_fetched_at', 'overpass_download_pending', 'overpass_next_fetch_at', 'overpass_block_reason', 'overpass_block_reasons', 'overpass_budget_remaining_requests',
    'overpass_budget_remaining_bytes', 'overpass_budget_limit_requests', 'overpass_budget_limit_bytes', 'gps_age_status', 'gps_ready_count', 'gps_missing_sources', 'gps_stale_sources', 'position_quality', 'gps_snapshot_superseded',
)

STATUSES = ('initializing', 'waiting_for_sources', 'configuration_invalid', 'waiting_for_gps', 'not_available', 'no_common_path', 'search_area_exhausted',
            'waiting_for_request_budget', 'waiting_for_download_budget', 'waiting_for_overpass',
            'provisional', 'estimate', 'within_tolerance', 'optimal_model', 'co_located', 'stationary_conflict',
            'waiting_for_osm_tiles',
            'waiting_for_tile_maintenance',
            'osm_download_failed',
            'osm_data_conflict',
            'osm_cache_expired',
            'osm_search_incomplete',
            'osm_search_step_limit',
            'gps_changed_recalculating',
            'snap_unresolved',
            'waiting_for_traffic',
            'waiting_for_traffic_budget',
            'waiting_for_traffic_retry',
            'waiting_for_traffic_refresh',
            'waiting_for_traffic_limit',
            'waiting_for_traffic_cache',
            'traffic_api_key_missing',
            'traffic_auth_failed',
            'traffic_download_failed',
            'traffic_cache_not_permitted',
            'traffic_budget_error',
            'traffic_route_unavailable',
            'traffic_matching_incomplete',
            'traffic_data_incomplete',
            'traffic_optimality_unproven',
            'traffic_model_estimate',
            'traffic_model_within_tolerance',
            'optimization_not_certified')


def person_count(settings):
    """Validate the active routing dimension."""
    count = settings.get('person_count')
    if type(count) is not int or not MIN_PERSONS <= count <= MAX_PERSONS:
        raise ValueError('Invalid configured person count')
    return count


def configured_trackers(settings):
    return [settings.get(f'tracker_{i}','') for i in range(1, person_count(settings)+1)]


def is_zone_source(entity):
    return isinstance(entity,str) and entity.startswith('zone.')


def configured_speeds(settings):
    """Configured physical tracker speeds in km/h, in tracker order."""
    return tuple(0. if is_zone_source(settings.get(f'tracker_{i}')) else settings.get(f'speed_{i}', DEFAULT_SPEED)
                 for i in range(1, person_count(settings)+1))


def default_settings(count):
    """Give four starts enough room for additional search tiles."""
    person_count({'person_count': count})
    return {**DEFAULTS, 'max_area': 128 if count == 4 else DEFAULTS['max_area']}


def entry_settings(data, options):
    """Project persisted preferences onto only the active routing slots."""
    count = person_count({'person_count':options.get('person_count',data.get('person_count'))})
    active = {f'{prefix}_{i}' for prefix in ('tracker', 'speed') for i in range(1, count+1)}
    mutable = (set(DEFAULTS) - {'name'}) | active
    out = {**default_settings(count), 'person_count': count}
    out.update({k:v for k,v in data.items() if k in mutable or k == 'name'})
    out.update({k:v for k,v in options.items() if k in mutable})
    for i in range(1,count+1):
        out.setdefault(f'tracker_{i}','')
        # The stored walking preference is distinct from the physical zone speed.
        k=f'speed_{i}'
        out.setdefault(k,DEFAULT_SPEED)
        if is_zone_source(out.get(f'tracker_{i}')) and not (type(out.get(k)) in (int,float) and 1<=out[k]<=12):
            out[k]=DEFAULT_SPEED
    return out
