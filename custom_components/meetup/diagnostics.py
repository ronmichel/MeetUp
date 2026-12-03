"""Home Assistant diagnostic export; locations and endpoint never exported."""

from .const import VERSION, DEFAULTS, person_count
from .slots import pending_slot_data

# A strict allowlist is safer than recursive redaction of arbitrary free text.
from .const import PROOF_FIELDS

SAFE_FIELDS=(*PROOF_FIELDS, 'joint_frontier_low_priority_tiles','joint_frontier_exploratory_tiles_added','joint_frontier_exploration_deferred', 'multimodal_gap_scope', 'walking_snap_network_pending', 'gps_snap_network_pending', 'walking_snap_recovered', 'local_tile_reads', 'snap_recovery_stage', 'snap_recovery_expanded', 'snap_recovery_uncertain', 'car_connector_speed_kmh', 'snap_domain_m', 'snap_candidate_counts', 'snap_target_candidate_counts', 'mixed_routing_enabled', 'car_start_walk_enabled', 'car_start_snap_correction_seconds', 'car_start_recovery', 'zone_target_mixed', 'zone_target_candidates', 'zone_target_walk_seconds', 'zone_start_alternative', 'car_start_walk_seconds', 'car_target_walk_seconds', 'car_drive_seconds', 'car_snap_search_stage', 'car_snap_search_radii_m', 'car_snap_search_candidate_counts', 'car_snap_search_target_counts', 'car_snap_search_reached_states','zone_sources','boundary_fixed_pair_checks', 'boundary_sealed_walking_domains', 'graph_activations', 'graph_build_seconds', 'walking_incremental_builds', 'car_incremental_builds', 'mixed_solver_seconds', 'local_search_cache_hits', 'local_search_pbf_tiles_generated', 'local_search_batches', 'local_search_tiles_added', 'search_evaluations', 'overpass_download_pending', 'traffic_path_model_complete', 'traffic_optimistic_path_m_by_state', 'traffic_optimistic_uncertain_arcs', 'traffic_optimistic_issue_states', 'traffic_optimistic_effective_individual_seconds', 'traffic_path_raster_interval_m', 'traffic_vector_raster_mixed_arcs', "osm_pbf_status", "osm_pbf_tiles", "osm_overpass_tiles", "model_status", "estimate", "traffic_live_estimate", "mode_change_pending", "traffic_result_hidden", "snap_connector_model", "snap_failed_sources", "travel_modes", "walking_speeds_kmh", "car_speed_cap_kmh", "speed_semantics", "car_model", "car_unsupported_restrictions", "meeting_candidate_model", "traffic_status", "traffic_enabled", "traffic_model_complete", "traffic_verified", "traffic_raster_freeflow_model", "traffic_green_tiles_used", "traffic_green_upper_seconds", "traffic_green_nominal_individual_seconds", "traffic_green_upper_individual_seconds", "traffic_path_states", "traffic_match_counts", "traffic_features", "traffic_vector_tiles_used", "traffic_raster_tiles_used", "traffic_vector_monthly_used", "traffic_raster_monthly_used", "traffic_reason", "traffic_local_lower_seconds", "traffic_incumbent_seconds", "traffic_local_gap_seconds", "traffic_snap_relaxed", "traffic_static_map_pending", "traffic_model_local_within_tolerance", "traffic_rematch_lower_seconds", "traffic_optimistic_boundary_seconds","traffic_optimistic_boundary_scope","traffic_optimistic_boundary_relaxed","traffic_optimistic_boundary_reason", "traffic_joint_lower_seconds", "traffic_joint_model_within_tolerance", "traffic_lower_seconds", "traffic_model_gap_seconds", "traffic_model_within_tolerance", "traffic_map_model_within_tolerance", "traffic_pending", "traffic_closure_arcs", "traffic_partial_closure_arcs", "traffic_snap_changed", "traffic_estimated", "traffic_snapshot_expired", "traffic_expired_tiles","traffic_refresh_due","traffic_tiles_past_ttl","traffic_outside_lower_seconds","traffic_geographic_sealed","traffic_bounded_ambiguity_arcs","traffic_ambiguity_upper_used", "traffic_raster_relative_interval_arcs", "traffic_raster_relative_unbounded_arcs", "traffic_path_m_by_state", "traffic_path_seconds_by_state", "traffic_path_osm_gap_fallback_m", "traffic_path_vector_observed_m", "traffic_path_vector_observed_seconds", "osm_tile_zoom", "tile_car_conflicts", "tile_car_missing_refs", "status", "boundary_checked", "boundary_method", "boundary_escape_lower_seconds",
             "boundary_geometric_lower_seconds", "boundary_graph_lower_seconds", "boundary_graph_source_lower_seconds",
             "boundary_graph_nodes", "boundary_graph_checked", "boundary_graph_skip_reason", "boundary_graph_snap_radius_covered",
             "boundary_graph_infinite", "boundary_graph_decisive", "boundary_graph_avoids_expansion", "boundary_graph_no_route", "within_tolerance", "optimality_gap_seconds",
             "lower_bound_minutes", "upper_bound_minutes", "lower_bound_seconds", "upper_bound_seconds", "speeds_kmh", "effective_speeds_kmh", "search_next_lower_seconds", "search_next_relevant_lower_seconds", "fixed_unreachable_sources", "route_available", "osm_data_status",
             "osm_data_timestamp", "map_fetched_at", "tile_count", "tile_conflicts",
             "tile_missing_refs", "tile_snapshot_mixed", "tiles_required", "tiles_cached",
             "tiles_missing", "tiles_missing_start", "tiles_expired", "tile_cache_total", "tile_cache_size_bytes",
             "snap_strategy", "snap_original_m", "snap_isolated_sources", "snap_recovery_sources", "snap_recovery_exhausted", "search_strategy", "search_pending", "search_exhausted", "search_area_km2", "search_area_limit_km2", "search_online_area_limit_km2",
             "overpass_budget_remaining_requests", "overpass_budget_remaining_bytes", "overpass_budget_limit_requests", "overpass_budget_limit_bytes",
             "overpass_next_fetch_at", "overpass_block_reason", "overpass_block_reasons", "uncertainty_status", "uncertainty_scenarios",
             "uncertainty_failed_scenarios", "uncertainty_recovered_scenarios", "gps_age_status", "gps_ready_count", "gps_missing_sources", "gps_stale_sources", "position_quality", "gps_snapshot_superseded", "fetch_failures",
             "map_age_hours", "cache_age_hours", "osm_data_age_hours", "oldest_gps_age_seconds",
             "departure_statuses", "departure_delays_seconds",
             "uncertainty_scenarios_planned", "uncertainty_scope", "uncertainty_unique_scenarios", "uncertainty_reference_configurations", "uncertainty_reference_solves", "uncertainty_reference_subsumed", "uncertainty_work_units", "uncertainty_hypothesis_status", "uncertainty_hypothesis_scope", "uncertainty_hypothesis_seconds", "uncertainty_hypothesis_solves", "bound_scope", "calculation_mode", "person_count", "desired_person_count", "slot_configuration_pending", "configuration_error", "unassigned_source_slots", "effective_person_count", "map_cache_expired", "fixed_target", "stationary_persons", "fixed_individual_lower_seconds")


async def async_get_config_entry_diagnostics(hass, entry):
    """Expose only aggregate diagnostic data, never tracker/entity identifiers."""
    coordinator = getattr(entry, "runtime_data", None)
    data = pending_slot_data(coordinator) or getattr(coordinator, "data", None) or {}
    settings = getattr(coordinator, "settings", {})
    numeric = {k: settings[k] for k, default in DEFAULTS.items()
               if type(default) in (int, float) and type(settings.get(k)) in (int, float)}
    if settings:
        count = person_count(settings)
        numeric['person_count'] = count
        for i in range(1, count+1):
            key = f'speed_{i}'
            if type(settings.get(key)) in (int, float):
                numeric[key] = settings[key]
    return {"version": VERSION, "settings": numeric, "status": {k:data[k] for k in SAFE_FIELDS if k in data}}
