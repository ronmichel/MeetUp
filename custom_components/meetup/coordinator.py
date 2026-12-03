"""Manage persistent OSM tiles and calculate rendezvous locally."""
import asyncio
import json
import logging
import time
from datetime import datetime, timedelta, timezone
from urllib.parse import urlsplit
from math import isfinite, ceil, floor, inf
from functools import partial
from copy import deepcopy
from collections import OrderedDict
from threading import Event
from .cancellation import SearchSuperseded, check_cancelled, drain_owned_task
from .logutil import DetailLogger, RUN_CONTEXT, RefreshTrace, logged_phase, refresh_summary_due, install_quiet_refresh_filter, captured_executor, debug_enabled, run_debug
from .slowlog import CAPTURE, SlowRefreshCapture, save_slow_refresh, capture_message
from pathlib import Path
from hashlib import sha256
from .pbf import PBFProvider
from .osm_sources import fallback_endpoints, query_for as osm_query_for
from .overpass import (OSMResponseError, FetchDeferred, retry_delay, retry_after_seconds,
                       sanitize_budget, query_for, parse_map, MAX_RETRY_AFTER, QUERY_TIMEOUT)
from .presentation import (position_quality, plan_inputs, build_departure_plan, add_schedule,
                           presentation_status, apply_green_eta,
                           classify_published_model, publication_data, SCHEDULE_KEYS, SCHEDULE_INTERVAL_SECONDS)
from aiohttp import ClientError, ClientTimeout
from homeassistant.const import STATE_UNAVAILABLE, STATE_UNKNOWN
from homeassistant.core import callback
from homeassistant.helpers.aiohttp_client import async_get_clientsession
from homeassistant.helpers.event import async_track_state_change_event
from homeassistant.helpers.storage import Store
from homeassistant.helpers.update_coordinator import DataUpdateCoordinator
from .const import DEFAULTS, DEFAULT_SPEED, DOMAIN, VERSION, MIB, configured_speeds, configured_trackers, entry_settings, person_count, IMMEDIATE_THRESHOLD_SECONDS, is_zone_source
from .bounds import source_metadata, select_time_result
from .uncertainty import accuracy_value, estimate, empty_estimate, scenario_count, scenario_edge_limit, estimate_mixed, mixed_preflight
from .routing import validate_points, bbox_area, distance, from_osm, solve, solve_zone, SnapError, preserve_way_prefix
from .snap_recovery import recover_local_snap, walking_start_recovery, car_stop_reachability
from .graph_bounds import OpenNodeIndex, evaluate as evaluate_graph_bounds
from .prepared import PreparedDisk
from weakref import ref as weakref_ref
from .tiles import TileDisk, tile_bbox, merge_records, validate_raw, stamp, MergeBuilder, shared_tile_disk, record_fingerprint
from .search import TileCoverage, point_tile, prioritized, relevant_candidates, rank_graph_frontier, SAFETY_M, cell_sides, partial_snap_needed, result_snap_needed, joint_frontier_plan, optional_map_probe, JOINT_ROUTE, JOINT_EXPLORATORY
from .proximity import group_positions, local_result, anchor_groups, ACCURACY_LIMIT_M, Groups
from .driving import CAR_CAP_KMH, CONNECTOR_KMH, driving_profile, walking_profile, solve_profiles
from .tile_grid import OSM_ZOOM, MAX_TILE_AREA_KM2, CACHE_SCHEMA, segment_xyz_tiles
from .traffic.client import shared_client
from .traffic.lazy import Run, route as traffic_route
from .traffic.matching import Matcher
from .bounds import geometric_lower_seconds, gps_free_seconds
from .multimodal_proof import preserve_proof_publication
from types import SimpleNamespace

_LOGGER = logging.getLogger(__name__)
install_quiet_refresh_filter(_LOGGER)
_DETAIL_LOGGER = DetailLogger(__name__)
BUDGET_WINDOW_SECONDS = 86400
HTTP_TIMEOUT = 210
HTTP_POOL_TIMEOUT = 180
HTTP_FALLBACK_TIMEOUT = 90
# Limit CPU/disk work per refresh while permitting cheap cached expansions.
MAX_SEARCH_STEPS = 12
# Soft wall-clock slice: yield only at a completely evaluated map snapshot.
# A single activation/solve can exceed this target; never interrupt it here.
JOINT_MAP_SLICE_SECONDS = 12.
LOCAL_BATCH_MAX = 8
LOCAL_BATCH_NEAR = 4
CONFLICT_RETRY_SECONDS = 3600
# On a superseded snapshot, favor a fresh nominal plan over a second long
# sensitivity run. This affects only the optional uncertainty calculation.
RETRY_SCENARIO_WORK = 1_000_000


def snapshot_keys(snapshot):
    """Validate the active tile index; geometry is rebuilt from disk records."""
    keys = snapshot.get('tile_keys')
    if not isinstance(keys, list) or not keys:
        raise ValueError('Missing active tile index')
    result = set()
    for key in keys:
        if (not isinstance(key, (list, tuple)) or len(key) != 2
                or any(type(v) is not int for v in key)):
            raise ValueError('Invalid active tile key')
        key = tuple(key)
        tile_bbox(key)  # validates row and column
        result.add(key)
    return result


def can_reuse_tiles(coverage, seeds):
    """Use the same geographic warm-start rule before and after restart."""
    return (seeds <= coverage.keys or
            seeds <= coverage.keys | {side.neighbor for side in coverage.frontier})


def physical_unreachable(indices, members):
    """Translate zero-based solver sources to one-based physical trackers."""
    if any(type(i) is not int or not 0 <= i < len(members) for i in indices):
        raise ValueError('Invalid effective source index')
    return sorted(p + 1 for i in indices for p in members[i])


def cached_expansions(pool, found, area, limit):
    """Batch cache hits without spending the next missing cell's area budget.

    A higher-priority cached cell may consume the remaining area. Once a
    missing cell is encountered, reserve its space before any later hit.
    The caller can re-evaluate the route before actually downloading it.
    """
    reserve = 0.
    for candidate in pool:
        extra = bbox_area(tile_bbox(candidate.key))
        if candidate.key not in found:
            if not reserve:
                reserve = extra
            continue
        if area + reserve + extra <= limit + 1e-8:
            area += extra
            yield candidate


def trim_active_tiles(previous, seeds, points, limit):
    """Retain nearby connected cached cells after crossing an area limit.

    Mandatory seeds always win. Keep up to one maximum-sized tile of
    headroom for new search work rather than filling the budget with the
    old footprint. This is a warm-start heuristic, not a certificate;
    all actual routing and frontier bounds are recalculated afterwards.
    """
    kept = set(seeds)
    area = TileCoverage(frozenset(kept)).area
    # XYZ tiles have a latitude-dependent area. Reserve a tile in this
    # region rather than the equatorial maximum. This is only a heuristic.
    nearby=set(previous)|kept|{side.neighbor for k in set(previous)|kept for side in cell_sides(k) if side.neighbor is not None}
    reserve=max((bbox_area(tile_bbox(k)) for k in nearby),default=0.)
    budget = max(area, limit - reserve)
    remaining = set(previous) - kept
    frontier = {side.neighbor for k in kept for side in cell_sides(k)} & remaining

    priorities = {}

    def priority(key):
        # Minimize the maximum distance to the starts, then their sum.
        # This favors the shared corridor over tiles behind a single start.
        # Connectivity and area constraints below remain unchanged.
        if key not in priorities:
            south, west, north, east = tile_bbox(key)
            center = ((south + north) / 2, (west + east) / 2)
            distances = [distance(center, p) for p in points]
            priorities[key] = max(distances), sum(distances), key
        return priorities[key]

    while frontier:
        key = min(frontier, key=priority)
        frontier.remove(key)
        remaining.remove(key)
        extra = bbox_area(tile_bbox(key))
        if area + extra > budget + 1e-8:
            continue
        kept.add(key)
        area += extra
        frontier.update(side.neighbor for side in cell_sides(key) if side.neighbor in remaining)
    return kept


class MeetingCoordinator(DataUpdateCoordinator):
    def __init__(self, hass, entry):
        self.settings = entry_settings(entry.data, entry.options)
        self._configured_settings = dict(self.settings)
        self._pending_source_settings = None
        self._source_unsubscribe = None
        self.person_count = person_count(self.settings)
        self.trackers = configured_trackers(self.settings)
        self._init_modes()
        self._profiles_cache = None
        super().__init__(hass, _LOGGER, name=DOMAIN, update_interval=timedelta(seconds=self.settings['interval']), config_entry=entry, always_update=False)
        self.store = Store(hass, 1, f'{DOMAIN}.{entry.entry_id}.{CACHE_SCHEMA}')
        self.budget_store = Store(hass, 1, f'{DOMAIN}.{entry.entry_id}.budget')
        self.cache = None
        self.graph = None
        self.loaded = False
        self._saved_active_index = None
        self.bookkeeping_loaded = False
        self._entry_tile_base=Path(hass.config.path(".storage", f"{DOMAIN}.{entry.entry_id}.tiles"))
        self._tile_owner=entry.entry_id
        self.tile_disk=shared_tile_disk(hass,self.settings)
        self.tile_disk.protect(self._tile_owner,())
        self.prepared_disk=PreparedDisk(self._entry_tile_base/'prepared-v1')
        self._prepared_task=None
        self._prepared_last={}
        self.pbf_provider=None
        # Resolve mount paths and symlinks in an executor on first map use.
        # Keep the existing index location/hash, including symlink aliases.
        self._pbf_provider_pending=bool(self.settings.get('pbf_path',''))
        self._pbf_task=None
        self._pbf_cancel=None
        self._pbf_ready=False
        self._legacy_pbf_cleaned=False
        self._http_task=None
        self._http_generation=0
        self._http_ready_changed=False
        self._http_errors={}
        self._pbf_version=None
        self._server_retry={}
        self.tile_progress = {}
        self._routing_context = None
        self.active_records = {}
        self._coverage = None
        self._open_node_index = None
        self.tile_stats = {}
        self.last_points = None
        self.last_result = None
        self.last_compute = None
        self._refresh_input = None
        self._recheck_cache_only = False
        self._uncertainty_elapsed = 0.
        self.boundary_details = None
        self.last_accuracy = None
        self.gps_accuracy = None
        self.gps_updated_at=[]
        self.uncertainty_key = None
        self.uncertainty_result = None
        self.next_fetch = 0.
        self.fetch_times = []
        self.downloads = []
        self.fetch_failures = 0
        self.conflict_attempts = {}
        self.session = async_get_clientsession(hass)
        self.traffic_client = None
        if self.settings.get('traffic_api_key'):
            self.traffic_client = shared_client(hass,self.session,self.settings['traffic_api_key'],lambda digest: Store(hass,1,f'{DOMAIN}.traffic.{digest}.budget'),self.settings,entry_id=entry.entry_id)
        self._traffic_matcher = None
        self._traffic_expiry = None
        self._traffic_run = None
        self._traffic_meta = {}
        self.data = {'status': 'initializing'}
        self._maintenance_lock=asyncio.Lock()
        self._gps_ready_refresh_pending = False
        self._quiet_gps_read = False
        self.run_number = 0
        self.entry_tag = entry.entry_id
        self._slow_log_dirs=(Path('/media/meetup'),Path(hass.config.path('meetup','slow-logs')))
        self.log('INIT version=%s sources=%d',VERSION,len(self.trackers))

    def _init_modes(self):
        """Initialize controls before the platforms restore their HA states."""
        self.car_modes = [False] * self.person_count
        self.traffic_modes = [False] * self.person_count
        self.mixed_routing_modes = [False] * self.person_count
        self._mixed_routing_explicit=set()
        self._mixed_routing_snapshot=None
        self._traffic_explicit = set()
        self._traffic_snapshot = None
        # Old zero-speed settings become a stationary default; restored switch
        # state takes precedence. Walking itself always has a positive speed.
        self.stationary_modes = [v == 0 and not is_zone_source(t) for v,t in zip(configured_speeds(self.settings),configured_trackers(self.settings))]
        for i, stationary in enumerate(self.stationary_modes, 1):
            if stationary:
                self.settings[f'speed_{i}'] = DEFAULT_SPEED
        self._mode_defaults = tuple(self.stationary_modes)
        self._restored_modes = {}
        self._explicit_modes = set()
        self._mode_listeners = set()
        self._mode_snapshot = None
        self._mode_refresh_task = None
        self._mode_started = False
        self._mode_generation = 0
        self._mode_generation_snapshot = None

    def _executor_job(self,fn,*args):
        return captured_executor(self.hass.async_add_executor_job,fn,*args)

    def log(self, message, *args):
        if not debug_enabled(_LOGGER): return
        tag=getattr(self,'entry_tag','meetup')
        context=RUN_CONTEXT.get()
        run=context[1] if context is not None and context[0]==tag else self.run_number
        capture_message(_LOGGER.name,'[%s run=%04d] '+message,tag,run,*args)
        _LOGGER.debug('[%s run=%04d] ' + message,tag,run,*args)

    def detail(self, message, *args):
        if _DETAIL_LOGGER.isEnabledFor(logging.DEBUG):
            _DETAIL_LOGGER.debug(message, *args)

    @callback
    def start(self):
        self._sources_stopped=False
        self._mode_started = True
        self.detail('EVENT registering state listeners: %r', self.trackers)
        self._bind_sources()
        return self.stop_sources

    @callback
    def stop_sources(self):
        if getattr(self,'_sources_stopped',False): return
        self._sources_stopped=True
        self._mode_started=False
        if getattr(self,'_source_unsubscribe',None) is not None:
            self._source_unsubscribe()
            self._source_unsubscribe=None
        self._mode_generation+=1
        cancel=getattr(self,'_search_cancel',None)
        if cancel is not None: cancel.set()
        self._http_generation=getattr(self,'_http_generation',0)+1
        self._shutdown_tasks=[]
        # Cancelling an asyncio wrapper alone does not stop its executor.
        # Signal the worker and drain it on unload, without cancelling it.
        pbf_cancel=getattr(self,'_pbf_cancel',None)
        if pbf_cancel is not None: pbf_cancel.set()
        pbf_task=getattr(self,'_pbf_task',None)
        if pbf_task is not None and not pbf_task.done():
            self._shutdown_tasks.append(pbf_task)
        for name in ('_mode_refresh_task','_http_task','_prepared_task'):
            task=getattr(self,name,None)
            if task is not None and not task.done():
                self._shutdown_tasks.append(task)
                task.cancel()

    async def async_stop_sources(self):
        self.stop_sources()
        # A cancelled Overpass request still persists its accounting in its
        # finally block. Drain it before a new coordinator loads the ledger.
        tasks=getattr(self,'_shutdown_tasks',())
        if tasks: await asyncio.gather(*tasks,return_exceptions=True)
        # Drain a refresh owned by HA rather than by the mode task as well.
        lock=getattr(self,'_maintenance_lock',None)
        if lock is not None:
            async with lock: pass

    @callback
    def _bind_sources(self):
        if getattr(self,'_source_unsubscribe',None) is not None:
            self._source_unsubscribe()
            self._source_unsubscribe=None
        if self._mode_started:
            selected=[t for t in self.trackers if t]
            if selected:
                self._source_unsubscribe=async_track_state_change_event(self.hass,selected,self._changed)

    def requested_trackers(self):
        pending=getattr(self,'_pending_source_settings',None)
        return configured_trackers(pending) if pending is not None else list(getattr(self,'trackers',()))

    @callback
    def request_source_settings(self,settings):
        """Stage source/speed-only updates without touching in-flight inputs."""
        current=getattr(self,'_configured_settings',None)
        if current is None: return False
        hot={f'{p}_{i}' for p in ('tracker','speed') for i in range(1,self.person_count+1)}
        if any(current.get(k)!=settings.get(k) for k in current.keys()|settings.keys() if k not in hot):
            return False
        if current==settings: return True
        self._configured_settings=dict(settings)
        self._pending_source_settings=dict(settings)
        self._mode_changed()
        return True

    def apply_slot_configuration(self,settings,entry):
        """Swap source-dependent runtime under the maintenance lock."""
        count=person_count(settings)
        old=self.person_count
        if count!=old:
            chosen=[self.travel_mode_preference(i) if i<old else
                    entry.options.get(f'mode_{i+1}','walking') for i in range(count)]
            self.traffic_modes=[self.traffic_modes[i] if i<old else
                                bool(entry.options.get(f'traffic_{i+1}',False)) for i in range(count)]
            self.car_modes=[m in ('car','taxi') for m in chosen]
            self.stationary_modes=[m=='stationary' for m in chosen]
            self.mixed_routing_modes=[m=='taxi' for m in chosen]
            self._mode_defaults=tuple(self.stationary_modes)
            self._restored_modes={}
            for name in ('_explicit_modes','_mixed_routing_explicit','_traffic_explicit'):
                setattr(self,name,{i for i in getattr(self,name,set()) if i<count})
            self.person_count=count
            self.settings['person_count']=count
            for i in range(count+1,old+1):
                for prefix in ('tracker','speed'):self.settings.pop(f'{prefix}_{i}',None)
            self.gps_accuracy=None
            self.gps_updated_at=[]
            self._gps_ready_refresh_pending=False
        self._configured_settings=dict(settings)
        self._pending_source_settings=dict(settings)
        self.apply_source_settings()

    def _reset_position_caches(self):
        """Invalidate graph/position dependent hints and pinned traffic models."""
        self._joint_optional_map_probe=None
        self._car_snap_history=None
        self._gps_traffic_sensitivity=None
        self._static_mixed_memo=None
        self._traffic_witness=None
        self._layered_traffic_witness=None
        self._clear_car_graph_memos()
        self._zone_local_walk_memo=None

    def _clear_car_graph_memos(self):
        self._layered_static_memo=None
        self._layered_recovery_geometry=None
        self._layered_traffic_rotation=None
        self._layered_traffic_sample=None
        self._layered_traffic_round=None
        self._layered_uncertainty_context=None
        self._layered_uncertainty_checkpoint=None
        self._zone_walk_graph_memo=None
        self._static_recovery_memo=None
        self._static_outside_memo=None

    def apply_source_settings(self):
        """Called under the maintenance lock, before taking a new snapshot."""
        pending=getattr(self,'_pending_source_settings',None)
        if pending is None: return
        self._pending_source_settings=None
        old=list(self.trackers)
        self.trackers=configured_trackers(pending)
        if old!=self.trackers:
            self._local_window_anchor=self._local_window_peak_span=None
        for i,t in enumerate(self.trackers,1):
            self.settings[f'tracker_{i}']=t
            self.settings[f'speed_{i}']=pending.get(f'speed_{i}') or DEFAULT_SPEED
        self.last_points=self.last_accuracy=self.last_result=None
        self._refresh_input=None
        self._schedule_snapshot=None
        self.uncertainty_key=None
        self.uncertainty_result=None
        self._mode_result_memo={}
        self._mode_snapshots={}
        self._reset_position_caches()
        self._walking_search_memo={}
        self._local_recovery_memo=None
        self._routing_context=None
        self._traffic_expiry=None
        self._traffic_was_paused=self._traffic_pause=False
        self.reset_search_progress()
        self._bind_sources()
        self.log('SOURCES changed slots=%s; retaining maps and traffic caches',
                 [i+1 for i,(a,b) in enumerate(zip(old,self.trackers)) if a!=b])

    def requested_source_is_zone(self,index):
        trackers=self.requested_trackers()
        return index<len(trackers) and is_zone_source(trackers[index])

    def source_is_zone(self,index):
        trackers=getattr(self,'trackers',())
        return index<len(trackers) and is_zone_source(trackers[index])

    def source_positions_unchanged(self,points,baseline):
        return (len(points)==len(baseline) and all(
            tuple(a)==tuple(b) if self.source_is_zone(i) else distance(a,b)<=self.settings['movement']
            for i,(a,b) in enumerate(zip(points,baseline))))

    def source_is_feedback(self, entity, state):
        """Person sources can be reassigned after the config flow has run."""
        if state is None: return False
        if not entity.startswith("person."): return False
        source=state.attributes.get("source")
        if not isinstance(source,str) or not source.startswith("device_tracker."): return False
        # HA entity registry lookups are in-memory and run in the event loop.
        from homeassistant.helpers import entity_registry as er
        entry=er.async_get(self.hass).async_get(source)
        return entry is not None and entry.platform==DOMAIN

    def read_source(self,entity,state):
        if self.source_is_feedback(entity,state):
            raise ValueError("MeetUp output cannot be a location source")
        point,accuracy=self.read_position(state)
        # The configured centre is a fixed model coordinate; zone.radius
        # is geofence membership, not a measurement error.
        return point,0. if is_zone_source(entity) else accuracy

    @staticmethod
    def read_position(state):
        """Validate a single state without mutating coordinator fields."""
        if state is None or state.state in (STATE_UNKNOWN, STATE_UNAVAILABLE):
            raise ValueError('No location')
        attrs = state.attributes
        if any(isinstance(attrs[k], bool) for k in ('latitude', 'longitude')):
            raise ValueError('Boolean coordinate')
        point = (float(attrs['latitude']), float(attrs['longitude']))
        if not all(map(isfinite, point)) or not (-90 <= point[0] <= 90 and -180 <= point[1] <= 180):
            raise ValueError('Coordinates not finite or outside valid range')
        return point, accuracy_value(attrs.get('gps_accuracy'))

    def previous_groups(self):
        """Recover the previous effective membership (published indices are 1-based)."""
        return tuple(tuple(i - 1 for i in group)
                     for group in (self.last_result or {}).get('routing_groups', ()))

    @callback
    def _changed(self, event):
        if event.data.get('entity_id') not in self.trackers:
            return
        from .slots import pending_slot_data
        if pending_slot_data(self) is not None:return
        old = event.data.get('old_state')
        new = event.data.get('new_state')

        def signature(state):
            if state is None:
                return None
            attrs = state.attributes
            return (state.state in (STATE_UNKNOWN, STATE_UNAVAILABLE),
                    attrs.get('latitude'), attrs.get('longitude'),
                    accuracy_value(attrs.get('gps_accuracy')),
                    isinstance(attrs.get('latitude'), bool), isinstance(attrs.get('longitude'), bool), attrs.get('source'))

        before, after = signature(old), signature(new)
        if old is not None and new is not None and old.attributes.get('friendly_name')!=new.attributes.get('friendly_name'):
            self.async_update_listeners()
            for listener in tuple(self._mode_listeners): listener()
        waiting = (getattr(self, 'data', None) or {}).get('status') == 'waiting_for_gps'
        if before == after and not waiting:
            return
        previous = self.last_result or {}
        stable = previous.get('calculation_mode') == 'co_located' or (
            (previous.get('within_tolerance') or previous.get('traffic_map_model_within_tolerance') or previous.get('traffic_geographic_sealed') or previous.get('multimodal_search_satisfied') or previous.get('multimodal_map_deferred') or previous.get('traffic_map_deferred') or previous.get('search_exhausted')) and not previous.get('search_pending'))
        stable = (stable and not previous.get('gps_snapshot_superseded')
                  and previous.get('uncertainty_status') != 'deferred_gps_change')
        if (before and after and not before[0] and not after[0]
                and before[3] == after[3] and self.last_points and stable):
            try:
                # Read ALL current states, not stale positions of other trackers.
                # Do not mutate gps_accuracy while a routing task awaits I/O.
                states = [new if entity == event.data['entity_id'] else self.hass.states.get(entity)
                          for entity in self.trackers]
                samples = [self.read_source(entity,state) for entity,state in zip(self.trackers,states)]
                points, accuracies = map(list, zip(*samples))
                speeds = self.model_speeds()
                _, groups = self.make_groups(points, accuracies, speeds)
                if (groups is not None and groups.members == self.previous_groups()
                        and previous.get('speeds_kmh') == list(speeds)
                        and accuracies == self.last_accuracy
                        and self.source_positions_unchanged(points,self.last_points)):
                    self.detail('EVENT small movement; periodic refresh still checks age and maintenance')
                    return
            except (KeyError, ValueError, TypeError, AttributeError, OverflowError):
                pass
        # Wait for the last missing tracker instead of debouncing partial fixes.
        if waiting:
            if not self.gps_ready(event):
                self.detail('EVENT GPS still incomplete; waiting for remaining sources')
                return
            if getattr(self, '_gps_ready_refresh_pending', False):
                return
            if not self._maintenance_lock.locked():
                self._gps_ready_refresh_pending = True
                self.log('EVENT all GPS sources ready; immediate refresh')
                self.config_entry.async_create_background_task(
                    self.hass, self.refresh_gps_ready(), 'GPS sources ready')
                return
        self.detail('EVENT %s; requesting refresh', event.data.get('entity_id'))
        self.detail('EVENT old=%r new=%r', before, after)
        self.config_entry.async_create_background_task(self.hass, self.async_request_refresh(), 'tracker changed')

    def gps_readiness(self, event=None):
        """Report physical source readiness without mutating routing inputs."""
        change = event.data if event is not None else {}
        limit = self.settings.get('max_gps_age_seconds', 0)
        now = time.time()
        missing, stale = [], []
        states = getattr(self.hass, 'states', {})
        for i, entity in enumerate(self.trackers, 1):
            if not entity:
                missing.append(i)
                continue
            state = (change.get('new_state') if entity == change.get('entity_id')
                     else states.get(entity))
            try:
                self.read_source(entity,state)
                if limit and not is_zone_source(entity):
                    reported = getattr(state, 'last_reported', None) or state.last_updated
                    if now - reported.timestamp() > limit:
                        stale.append(i)
            except (KeyError, TypeError, ValueError, AttributeError, OverflowError):
                missing.append(i)
        return {'gps_ready_count': len(self.trackers) - len(missing) - len(stale),
                'gps_missing_sources': missing, 'gps_stale_sources': stale}

    def gps_ready(self, event=None):
        return self.gps_readiness(event)['gps_ready_count'] == len(self.trackers)

    async def refresh_gps_ready(self):
        try:
            # Recheck after scheduling: a normal poll may already have run.
            if (self.data or {}).get('status') == 'waiting_for_gps' and self.gps_ready():
                if self._maintenance_lock.locked():
                    await self.async_request_refresh()
                else:
                    await self.async_refresh()
        finally:
            self._gps_ready_refresh_pending = False

    def positions(self):
        points, accuracy, updated = [], [], []
        self.gps_updated_at = []
        self.gps_accuracy = None
        for i, entity in enumerate(self.trackers, 1):
            if not entity: raise ValueError(f'Coordinate source {i} is not assigned')
            state = self.hass.states.get(entity)
            if not getattr(self, '_quiet_gps_read', False) and _DETAIL_LOGGER.isEnabledFor(logging.DEBUG):
                attrs = state.attributes if state is not None else {}
                self.detail('GPS %d/%d entity=%s state=%r lat=%r lon=%r accuracy=%r last_updated=%s last_reported=%s',
                         i, len(self.trackers), entity, getattr(state, 'state', None),
                         attrs.get('latitude'), attrs.get('longitude'), attrs.get('gps_accuracy'),
                         getattr(state, 'last_updated', None), getattr(state, 'last_reported', None))
            try:
                point, radius = self.read_source(entity,state)
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                raise ValueError(f'No valid GPS coordinates: {entity}') from exc
            # last_reported also advances when a tracker reports identical data.
            reported = getattr(state, 'last_reported', None) or state.last_updated
            points.append(point)
            updated.append(reported.timestamp())
            accuracy.append(radius)
            if not getattr(self, '_quiet_gps_read', False):
                self.detail('GPS %d accepted: %r accuracy_m=%r reported=%s', i, point, radius, reported)
        self.gps_accuracy = accuracy
        self.gps_updated_at = updated
        limit = self.settings.get('max_gps_age_seconds', 0)
        mobile_stamps=[stamp for i,stamp in enumerate(updated) if not self.source_is_zone(i)]
        if limit and mobile_stamps and time.time() - min(mobile_stamps) > limit:
            raise ValueError('At least one GPS source state is older than the configured limit')
        return points

    def gps_metadata(self):
        stamps=getattr(self,'gps_updated_at',[])
        if not stamps:
            return {}
        mobile_stamps=[stamp for i,stamp in enumerate(stamps) if not self.source_is_zone(i)]
        age=max(0.,time.time()-min(mobile_stamps)) if mobile_stamps else 0.
        limit=self.settings.get('max_gps_age_seconds',0) or 300
        return {'gps_state_updated_at':[datetime.fromtimestamp(t,timezone.utc).isoformat() for t in stamps],
                'oldest_gps_age_seconds':int(age//60)*60, 'gps_age_status':'stale' if age>limit else 'fresh'}

    async def load_bookkeeping(self):
        """Load lightweight persistent diagnostics without rebuilding a map."""
        if getattr(self, 'bookkeeping_loaded', False):
            return
        self.tile_stats = await self._executor_job(self.tile_disk.stats)
        raw = await self.budget_store.async_load()
        budget = sanitize_budget(raw)
        self.fetch_times = budget['fetch_times']
        self.downloads = budget['downloads']
        if budget.get('endpoint') == self.settings['endpoint']:
            self.next_fetch = min(time.time() + MAX_RETRY_AFTER, budget['next_fetch'])
            self.fetch_failures = budget['fetch_failures']
        endpoints=self.osm_endpoints()
        if len(endpoints)>1:
            retry={}
            stored=(raw or {}).get('server_retry',{}) if isinstance(raw,dict) else {}
            if not isinstance(stored,dict): stored={}
            for server in endpoints:
                row=stored.get(server)
                if isinstance(row,list) and len(row)==2:
                    at,n=row
                    if type(at) in (int,float) and isfinite(at) and at>=0 and type(n) is int and n>=0:
                        retry[server]=(min(at,time.time()+MAX_RETRY_AFTER),n)
            if budget.get('endpoint') in endpoints and budget['endpoint'] not in retry:
                retry[budget['endpoint']]=(min(budget['next_fetch'],time.time()+MAX_RETRY_AFTER),budget['fetch_failures'])
            self._server_retry=retry
            self.next_fetch=min(retry.get(server,(0.,0))[0] for server in endpoints)
            self.fetch_failures=min(retry.get(server,(0.,0))[1] for server in endpoints)
        normalized={**budget, 'next_fetch': self.next_fetch, 'endpoint': self.settings['endpoint'],
                    'fetch_failures': self.fetch_failures, **({'server_retry':{k:list(v) for k,v in self._server_retry.items()}} if len(endpoints)>1 else {})}
        if raw is not None and raw != normalized:
            try:
                await self.budget_store.async_save(normalized)
            except OSError:
                _LOGGER.warning('Could not persist repaired download budget', exc_info=True)
        self.bookkeeping_loaded = True
        self.detail('CACHE budget loaded: %d request records, %d download records',
                 len(self.fetch_times), len(self.downloads))

    async def local_working_set(self, keys, points, *, mode_changed=False):
        """Reduce an oversized warm-start footprint, not the durable cache.

        A one-cell halo around the connecting corridor is only a seed set;
        all excluded cells remain eligible in the ordinary frontier proof.
        Hysteresis prevents shrinking a search again on the next GPS tick.
        """
        provider=getattr(self,'pbf_provider',None)
        if not provider or not getattr(self,'_pbf_ready',False) or not points:
            return set(keys)
        old=getattr(self,'_local_window_anchor',None)
        car='car' in self.physical_modes()
        span=max((distance(a,b) for i,a in enumerate(points) for b in points[i+1:]),default=0.)
        peak=getattr(self,'_local_window_peak_span',None)
        if peak is None and old is not None:
            peak=max((distance(a,b) for i,a in enumerate(old) for b in old[i+1:]),default=0.)
        peak=max(span,peak or 0.) if car and old is not None else span
        prior_peak=peak
        contracted=old is not None and span<=prior_peak/2 and prior_peak-span>=3000.
        if not car and old is not None:
            prior_span=max((distance(a,b) for i,a in enumerate(old) for b in old[i+1:]),default=0.)
            contracted=span<=prior_span/2 and prior_span-span>=3000.
        self._local_window_peak_span=peak
        # Short trips should not inherit a large earlier driving or walking
        # region. A seed-only window is a hint: the ordinary snap/route
        # certificate may demand more cells. Never trim on every GPS tick.
        seeds={point_tile(p) for p in points}
        prior=self.last_result or {}
        marker=(tuple(self.physical_modes()),tuple(tuple(p) for p,m in zip(points,self.physical_modes()) if m=='stationary') or tuple(sorted(seeds)))
        compact=(car and len(keys)>max(48,12*len(seeds)) and getattr(self,'_traffic_compaction_marker',None)!=marker
                 and (prior.get('traffic_map_deferred') or (prior.get('search_exhausted') and prior.get('traffic_reason') in
                     ('traffic_no_route','optimality_unproven','unobserved_or_ambiguous_path'))))
        short=span<=max(1000.,4*float(self.settings['max_snap']))
        short_marker=(tuple(self.physical_modes()),tuple(self.physical_traffic()),tuple(sorted(seeds)))
        oversized_short=short and len(keys)>max(16,4*len(seeds)) and getattr(self,'_short_compaction_marker',None)!=short_marker
        if not short:self._short_compaction_marker=None
        if short and len(keys)>max(4,4*len(seeds)) and (mode_changed or old is None or contracted or compact or oversized_short):
            covered=await self._executor_job(provider.coverage_mask,[tile_bbox(k) for k in sorted(seeds)])
            if all(covered):
                self._short_compaction_marker=short_marker
                if compact:self._traffic_compaction_marker=marker
                self._local_window_anchor=tuple(points)
                self._local_window_peak_span=span
                self.log('TILE LOCAL WINDOW old=%d retained=%d reason=short_trip permanent_cache_unchanged=True',len(keys),len(seeds))
                return seeds
        if compact:self._traffic_compaction_marker=marker
        if not compact and not mode_changed and old is not None and len(old)==len(points) and max(distance(a,b) for a,b in zip(old,points))<1500.:
            return set(keys)
        # Mere translation of the starts is not evidence that a car route
        # needs fewer tiles. Only a substantial contraction of trip scale
        # justifies a live trim (half the peak span, at least 3 km shorter).
        # Cold starts, distant teleports and hard area caps remain separate.
        if not compact and not mode_changed and old is not None and car and not contracted:
            return set(keys)
        self._local_window_anchor=tuple(points)
        corridor=set(self.local_corridor(points))|seeds
        window=corridor|{(y+dy,x+dx) for y,x in corridor for dy in (-1,0,1) for dx in (-1,0,1)
                         if 0<=y+dy<(1<<OSM_ZOOM) and 0<=x+dx<(1<<OSM_ZOOM)}
        # Keep a broad warm start if its footprint is already proportional
        # to the current trip. Never shrink an ongoing search merely because
        # a previous refresh needed additional cells for the certificate.
        kept=set(keys)&window
        if len(keys)>=16 and len(kept)*2<=len(keys) and seeds<=kept:
            # Outside the extract (including border cells), retain the old
            # online warm start rather than speculate on local data.
            covered=await self._executor_job(provider.coverage_mask,[tile_bbox(k) for k in sorted(seeds)])
            if not all(covered): return set(keys)
            self._local_window_peak_span=span
            self.log('TILE LOCAL WINDOW old=%d retained=%d permanent_cache_unchanged=True',len(keys),len(kept))
            return kept
        return set(keys)

    @logged_phase("cache_load")
    async def load_cache(self, points=None):
        if self.loaded:
            self.detail('CACHE disk load skipped: already attempted; in-memory cache=%s graph=%s', self.cache is not None, self.graph is not None)
            return
        self.loaded = True
        try:
            await self.load_bookkeeping()
            self.detail('CACHE reading active tile index')
            cached = await self.store.async_load()
            if not isinstance(cached, dict):
                return
            keys = snapshot_keys(cached)
            self._mode_windows={}
            windows=cached.get('mode_windows',{})
            if cached.get('endpoint')==CACHE_SCHEMA and isinstance(windows,dict):
                for mode,value in list(windows.items())[-12:]:
                    if not isinstance(mode,str) or not 2<=len(mode.split(','))<=4 or any(m not in ('walking','car','stationary','taxi') for m in mode.split(',')): continue
                    try:
                        candidate=snapshot_keys({'tile_keys':value})
                        if len(candidate)<=2048: self._mode_windows[mode]=frozenset(candidate)
                    except (ValueError,TypeError): pass
            self._saved_mode_windows=dict(self._mode_windows)
            self._saved_active_index = (cached.get('endpoint'), frozenset(keys))
            if points is not None:
                seeds = {point_tile(p) for p in points}
                warm=self.mode_window(seeds)
                if warm: keys=set(warm)
                online=max(float(self.settings['max_area']),TileCoverage(frozenset(seeds)).area)
                limit=max(online,float(self.settings.get('pbf_max_area',DEFAULTS['pbf_max_area']))) if getattr(self,'_pbf_ready',False) else online
                if TileCoverage(frozenset(keys)).area>limit+1e-8:
                    return  # search trims/reloads; do not build an oversized snapshot
                if not can_reuse_tiles(TileCoverage(frozenset(keys)), seeds):
                    # Search would discard this distant active footprint.
                    # Do not decompress its tiles or construct an unused graph.
                    self.log('CACHE old active region distant from current starts; keep permanent tiles only')
                    return
            # Reassess even a remembered mode window on a cold restore.
            keys = await self.local_working_set(keys,points,mode_changed=True)
            records = await self.read_tiles(keys)
            if set(records) != keys:
                self.log('CACHE active snapshot incomplete; rebuild via search')
                return
            await self.activate(records)
            self.tile_progress = {
                'tiles_required': len(records), 'tiles_cached': len(records),
                'tiles_missing': 0,
                'tiles_missing_start': 0,
                'tiles_expired': sum(self.tile_expired(r,time.time())
                                     for r in records.values()),
            }
            self.log('CACHE graph ready: nodes=%d edges=%d', len(self.graph.nodes), len(self.graph.edges))
        except (ValueError, KeyError, TypeError, OSError):
            _LOGGER.warning('Could not load OSM cache; will rebuild it', exc_info=True)

    def make_pbf_provider(self):
        path=self.settings['pbf_path']
        source=Path(path) if Path(path).is_absolute() else Path(self.hass.config.path(path))
        configured=self.settings.get('pbf_index_dir','')
        if configured:
            cache_dir=Path(configured)
        else:
            try: media=Path('/media').is_dir()
            except OSError: media=False
            cache_dir=Path('/media/meetup') if media else Path(self.hass.config.path('meetup_cache'))
        if not cache_dir.is_absolute(): cache_dir=Path(self.hass.config.path(str(cache_dir)))
        try: canonical=source.resolve()
        except (OSError,RuntimeError): canonical=source.absolute()
        key=sha256(str(canonical).encode()).hexdigest()[:24]
        return PBFProvider(source,cache_dir/key/'pbf-index-v2.sqlite')

    @logged_phase("pbf_check")
    async def check_pbf_version(self):
        if getattr(self,'_pbf_provider_pending',False):
            self.pbf_provider=await self._executor_job(self.make_pbf_provider)
            self._pbf_provider_pending=False
        provider=getattr(self,'pbf_provider',None)
        if provider is None: return False
        version=await self._executor_job(provider.probe)
        self._pbf_source_available=bool(version)
        if not version:
            changed=getattr(self,'_pbf_ready',False)
            self._pbf_ready=False
            if changed:
                self._mode_snapshots={}
                self._reset_position_caches()
            return changed  # previous complete tiles remain usable
        changed=version!=getattr(self,'_pbf_version',None)
        self._pbf_version=version
        if hasattr(self,'_pbf_task'):
            if not getattr(self,'_legacy_pbf_cleaned',False):
                self._legacy_pbf_cleaned=await self._executor_job(self._remove_legacy_pbf_index)
            ready=await self._executor_job(provider.ready)
            changed=changed or ready!=self._pbf_ready
            self._pbf_ready=ready
            if ready and provider.status in ('available','not_checked','building_index','source_changed'):
                provider.status='ready'
            task=self._pbf_task
            if not ready and (task is None or task.done()) and provider.can_prepare() and not getattr(self,'_sources_stopped',False):
                self._pbf_cancel=Event()
                self._pbf_task=self.config_entry.async_create_background_task(
                    self.hass,self._prepare_pbf_index(),'Build compact OSM index')
        obsolete={k for k,r in self.active_records.items() if self.obsolete_pbf(r)}
        if obsolete:
            self.log('PBF source changed; invalidating %d active tiles',len(obsolete))
            self.active_records={k:r for k,r in self.active_records.items() if k not in obsolete}
            self.cache=self.graph=self._coverage=self._profiles_cache=self._open_node_index=None
            self._merge_builder=None
            self._walking_search_memo={}
            self._mode_result_memo={}
            self._mode_snapshots={}
            self._local_recovery_memo=None
            self.last_points=self.last_result=None
            self.conflict_attempts={}
        if changed or obsolete:
            self._mode_snapshots={}
            self._reset_position_caches()
        return changed or bool(obsolete)

    def _remove_legacy_pbf_index(self):
        legacy=getattr(self,'_entry_tile_base',self.tile_disk.base)/'pbf-index.sqlite'
        try:
            legacy.unlink(missing_ok=True);return True
        except OSError:
            _LOGGER.warning('Unable to remove obsolete PBF index');return False

    async def _prepare_pbf_index(self):
        cancel=self._pbf_cancel
        worker=asyncio.ensure_future(self._executor_job(self.pbf_provider.prepare,cancel.is_set))
        if await drain_owned_task(worker,cancel.set):
            raise asyncio.CancelledError

    def obsolete_pbf(self,record):
        version=getattr(self,'_pbf_version',None)
        return bool(version and record.get('source')=='pbf' and record.get('pbf_version')!=version)

    def tile_expired(self,record,now):
        version=getattr(self,'_pbf_version',None)
        if version and getattr(self,'_pbf_source_available',True) and record.get('source')=='pbf' and record.get('pbf_version')==version:
            return False
        return now-record['timestamp']>self.settings.get('cache_days',DEFAULTS['cache_days'])*86400

    def map_expired(self,now):
        if not self.cache: return True
        records=getattr(self,'active_records',{})
        return (any(self.tile_expired(r,now) for r in records.values()) if records
                else self.tile_expired(self.cache,now))

    def pbf_index_pending(self):
        task=getattr(self,'_pbf_task',None)
        return bool(task is not None and not task.done()) or getattr(getattr(self,'pbf_provider',None),'status','')=='building_index'

    def osm_endpoints(self):
        return fallback_endpoints(self.settings['endpoint'],self.settings.get('overpass_fallbacks',''))

    def recent_http_errors(self):
        """Bounded one-shot notices, independent of the worker's lifetime."""
        errors=getattr(self,'_http_errors',None)
        if errors is None:
            errors=self._http_errors={}
        now=time.time()
        for key,notice in tuple(errors.items()):
            if now>notice[3]:
                del errors[key]
        return errors

    def consume_http_notice(self,key):
        notice=self.recent_http_errors().pop(key,None)
        consumed=getattr(self,'_consumed_http_notices',None)
        if notice is not None and consumed is not None:
            consumed[key]=notice
        return notice

    def restore_http_notices(self):
        errors=self.recent_http_errors()
        for key,notice in (getattr(self,'_consumed_http_notices',None) or {}).items():
            if time.time()<=notice[3]:
                errors.setdefault(key,notice)
        while len(errors)>32: errors.pop(next(iter(errors)))
        self._consumed_http_notices={}

    def reap_http_task(self):
        """Release completed tasks without losing tile-specific failures."""
        task=getattr(self,'_http_task',None)
        if task is None or not task.done(): return None
        self._http_task=None
        if task.cancelled(): return None
        generation,box,fetched_at,error,deferred,repair=task.result()
        if generation!=getattr(self,'_http_generation',0): return None
        key=point_tile(((box[0]+box[2])/2,(box[1]+box[3])/2))
        errors=self.recent_http_errors()
        if error:
            now=time.time()
            errors.pop(key,None)
            # Keep a one-shot diagnostic only through the HTTP retry window.
            # Conflict repair has its own independent per-tile cooldown.
            errors[key]=(error,deferred,repair,max(now+60,self.next_fetch))
            while len(errors)>32: errors.pop(next(iter(errors)))
            if repair and not deferred:
                self.conflict_attempts[key]=now
            self.log('TILE background download finished with error: %s',error)
        else:
            errors.pop(key,None)
            consumed=getattr(self,'_consumed_http_notices',None)
            if consumed is not None: consumed.pop(key,None)
        return box,fetched_at,error

    def http_in_flight(self):
        task=getattr(self,'_http_task',None)
        return task is not None and not task.done()

    @logged_phase("tile_request")
    async def download_tile(self,b):
        self._cached_tile_return=None
        completed=self.reap_http_task()
        key=point_tile(((b[0]+b[2])/2,(b[1]+b[3])/2))
        if completed is not None and tuple(b)==completed[0]:
            _,fetched_at,_=completed
            if fetched_at is not None:
                record=await self._executor_job(self.tile_disk.read,key)
                if record is not None and record['timestamp']==fetched_at: return record
        provider=getattr(self,'pbf_provider',None)
        if provider is not None and not getattr(self,'_prefer_overpass_repair',False):
            active=getattr(self,'active_records',{})
            old=active.get(key)
            if old is None and hasattr(self,'tile_disk'):
                old=await self._executor_job(self.tile_disk.read,key)
            old_stamp=stamp(old['raw'])[0] if old else None
            timestamp_reader=getattr(provider,'snapshot_timestamp',None)
            prefer_old=False
            if old is not None and old.get('source')!='pbf' and old_stamp is not None and timestamp_reader is not None:
                local_stamp=await self._executor_job(timestamp_reader)
                prefer_old=local_stamp is None or local_stamp<old_stamp
            if not prefer_old:
                record=await self._executor_job(provider.tile,b,self.settings.get('max_response_mib',DEFAULTS['max_response_mib'])*MIB,False)
                if record is not None:
                    version=getattr(self,'_pbf_version',None)
                    if version and record.get('pbf_version')!=version:
                        raise FetchDeferred('Local PBF changed during refresh; retry next refresh')
                    new_stamp=stamp(record['raw'])[0]
                    if old_stamp is None or (new_stamp is not None and new_stamp>=old_stamp):
                        self.detail('TILE generated from local PBF')
                        self.recent_http_errors().pop(key,None)
                        return record
                    prefer_old=True
            if prefer_old:
                if key not in active and old is not None and not self.obsolete_pbf(old) and time.time()-old['timestamp']<=self.settings.get('cache_days',DEFAULTS['cache_days'])*86400:
                    if getattr(self,'_restrict_overpass',False):
                        raise FetchDeferred('Local tile older than cached Overpass tile; Overpass search area limit reached')
                    self.recent_http_errors().pop(key,None)
                    self._cached_tile_return=(key,old,getattr(self,'_http_generation',0))
                    return old
                self.log('TILE local PBF older than current tile; requesting Overpass')
        notice=self.consume_http_notice(key)
        if notice is not None:
            error,deferred,_,_=notice
            raise (FetchDeferred if deferred else ValueError)(error)
        if getattr(self,'_recheck_cache_only',False):
            raise FetchDeferred('GPS changed during refresh; map download deferred to next refresh')
        if getattr(self,'_restrict_overpass',False):
            raise FetchDeferred('Local tile unavailable; Overpass search area limit reached')
        if not getattr(self,'bookkeeping_loaded',True):
            try: await self.load_bookkeeping()
            except (OSError,ValueError,TypeError) as exc: raise FetchDeferred('Cannot read persistent Overpass budget') from exc
        if hasattr(self,'_http_task'):
            if self._http_task is not None:
                raise FetchDeferred('Waiting for Overpass tile download')
            blocked=self.http_blockers(time.time())
            if blocked:
                reason=max(blocked,key=blocked.get)
                raise FetchDeferred({'request_budget':'Daily Overpass request budget reached',
                                     'download_budget':'Daily Overpass download budget reached',
                                     'cooldown':'Overpass cooldown active'}[reason])
            self._http_task=self.config_entry.async_create_background_task(
                self.hass,self._background_overpass(tuple(b),self._http_generation,
                    repair=getattr(self,'_repair_request_key',None)==key),'Download OSM tile')
            raise FetchDeferred('Waiting for Overpass tile download')
        return await self._download_overpass_pool(b)

    async def _background_overpass(self,b,generation,repair=False):
        """Network I/O never holds the map maintenance lock; commit a tile only
        after checking that a clear-cache action has not superseded the request."""
        fetched_at=None;error=None;deferred=False
        try:
            record=await self._download_overpass_pool(b)
            key=point_tile(((b[0]+b[2])/2,(b[1]+b[3])/2))
            async with self._maintenance_lock:
                if generation==self._http_generation:
                    record=await self.persist_tile(key,record)
                    fetched_at=record['timestamp']
                    self._http_persisted=(key,fetched_at,generation)
                    # Publish the replacement to RAM under the same lock as
                    # disk commit. The next activate() sees a changed signature
                    # and rebuilds before routing; never mutate the old graph.
                    if key in getattr(self,'active_records',{}):
                        self.active_records[key]=record
                        if any(key in map(tuple,(self.cache or {}).get(attr,[])) for attr in self.conflict_fields()):
                            self.conflict_attempts[key]=time.time()
        except FetchDeferred as exc:
            error=str(exc);deferred=True
        except ValueError as exc:
            error=str(exc)
        except Exception as exc:
            _LOGGER.warning('Unexpected background Overpass failure (%s)',type(exc).__name__)
            error='OSM download failed: unexpected error'
        finally:
            if generation==getattr(self,'_http_generation',0):
                self._http_ready_changed=True
        # Do not retain potentially megabytes of raw JSON in a finished Task.
        return generation,b,fetched_at,error,deferred,repair

    async def _download_overpass_pool(self,b):
        endpoints=self.osm_endpoints()
        if len(endpoints)==1:
            return await self._download_overpass(b,endpoints[0])
        # All providers share the rolling request/byte budget. Each server's
        # Retry-After and exponential backoff are independent and persistent.
        retry=getattr(self,'_server_retry',{})
        self._server_retry=retry
        now=time.time()
        if self.http_blockers(now):
            return await self._download_overpass(b,endpoints[0])  # raises before HTTP
        last=None
        attempts=0
        deadline=time.monotonic()+HTTP_POOL_TIMEOUT
        for endpoint in endpoints:
            available,failures=retry.get(endpoint,(0.,0))
            if available>time.time(): continue
            remaining_time=deadline-time.monotonic()
            if attempts>=3 or remaining_time<=1: break
            attempts+=1
            self.next_fetch,self.fetch_failures=available,failures
            previous_times=tuple(self.fetch_times)
            try:
                record=await self._download_overpass(b,endpoint,timeout=min(HTTP_FALLBACK_TIMEOUT,remaining_time),persist=False)
            except FetchDeferred as exc:
                last=exc
                break
            except ValueError as exc:
                last=exc
                retry[endpoint]=(self.next_fetch,self.fetch_failures)
                continue
            else:
                retry[endpoint]=(self.next_fetch,self.fetch_failures)
                # Normal 15 second gap applies to the pool, not just one server.
                gap=time.time()+15
                for server in endpoints:
                    at,n=retry.get(server,(0.,0)); retry[server]=(max(at,gap),n)
                return record
            finally:
                retry[endpoint]=(self.next_fetch,self.fetch_failures)
                self.next_fetch=min(retry.get(server,(0.,0))[0] for server in endpoints)
                self.fetch_failures=min(retry.get(server,(0.,0))[1] for server in endpoints)
                if tuple(self.fetch_times)!=previous_times:
                    try:
                        await self.budget_store.async_save({'fetch_times':self.fetch_times,'downloads':self.downloads,
                            'endpoint':self.settings['endpoint'],'next_fetch':self.next_fetch,'fetch_failures':self.fetch_failures,
                            'server_retry':{server:list(retry[server]) for server in endpoints if server in retry}})
                    except OSError:
                        _LOGGER.warning('Unable to persist Overpass provider retry state',exc_info=True)
        if last is not None: raise last
        raise FetchDeferred('All Overpass providers cooling down')

    async def _download_overpass(self, b, endpoint, *, timeout=HTTP_TIMEOUT, persist=True):
        if not getattr(self, 'bookkeeping_loaded', True):
            try:
                await self.load_bookkeeping()
            except (OSError, ValueError, TypeError) as exc:
                raise FetchDeferred('Cannot read persistent Overpass budget') from exc
        now = time.time()
        area = bbox_area(b)
        if area > MAX_TILE_AREA_KM2 + .001:
            raise ValueError(f'Tile area {area:.2f} km² exceeds {MAX_TILE_AREA_KM2:g} km²')
        self.fetch_times = [t for t in self.fetch_times if now-t < BUDGET_WINDOW_SECONDS]
        self.downloads = [item for item in self.downloads if now-item[0] < BUDGET_WINDOW_SECONDS]
        max_requests=self.settings.get('daily_requests',DEFAULTS['daily_requests'])
        _, remaining = self.budget_remaining(now)
        max_response=self.settings.get('max_response_mib',DEFAULTS['max_response_mib'])*MIB
        self.detail('FETCH budget: requests=%d/%d remaining_bytes=%d cooldown_remaining=%.1fs', len(self.fetch_times), max_requests, remaining, max(0., self.next_fetch-now))
        blocked = self.http_blockers(now)
        if blocked:
            reason = max(blocked, key=blocked.get)
            raise FetchDeferred({'request_budget': 'Daily Overpass request budget reached',
                                 'download_budget': 'Daily Overpass download budget reached',
                                 'cooldown': 'Overpass cooldown active'}[reason])
        self.detail('FETCH prepare: bbox=%r area=%.3f km² limit=%s km²', b, area, self.settings['max_area'])
        self.fetch_times.append(now)
        # The worker itself owns the in-flight reservation. next_fetch is
        # only a real retry/cooldown deadline, never an HTTP timeout marker.
        retry_after = 0.
        resp=None
        body=bytearray()
        started = time.monotonic()
        stage='connect';host=None
        query = osm_query_for(b, timeout=max(1,min(QUERY_TIMEOUT,int(timeout)-5)))
        try:
            # Do not dump endpoint query parameters or response headers containing secrets.
            url = urlsplit(endpoint)
            host=url.hostname
            self.log('OSM HTTP begin host=%s timeout_s=%s',host,timeout)
            async with self.session.post(endpoint, data={'data':query}, headers={'User-Agent':f'HomeAssistant-MeetUp/{VERSION} (personal travel-time routing)'}, timeout=ClientTimeout(total=timeout, connect=min(30 if persist else 15,timeout)), allow_redirects=False) as resp:
                header_at=time.monotonic()
                stage='body'
                next_progress=header_at+15.
                if resp.headers.get('Retry-After'):
                    retry_after = retry_after_seconds(resp.headers['Retry-After'], time.time())
                if resp.status != 200:
                    body.extend(await resp.content.read(2048))
                    # Server-controlled reason/body may echo credentials or URLs.
                    raise OSMResponseError(f'Overpass HTTP {resp.status}')
                chunks = 0
                async for chunk in resp.content.iter_chunked(65536):
                    body.extend(chunk)
                    chunks += 1
                    if time.monotonic()>=next_progress:
                        self.log('OSM HTTP receiving host=%s bytes=%d elapsed=%.1fs',host,len(body),time.monotonic()-started)
                        next_progress=time.monotonic()+15.
                    if len(body)>max_response:
                        raise OSMResponseError('Map download exceeds per-response decoded size limit')
                    if getattr(resp.content,'total_raw_bytes',len(body))>remaining:
                        raise OSMResponseError('Map download exceeds remaining daily network budget')
            body_at=time.monotonic()
            stage='parse'
            raw = await self._executor_job(parse_map, body)
            self.log('OSM HTTP done host=%s status=200 bytes=%d elements=%d headers_s=%.3f body_s=%.3f parse_s=%.3f total_s=%.3f',
                     host,len(body),len(raw['elements']),header_at-started,body_at-header_at,time.monotonic()-body_at,time.monotonic()-started)
        except asyncio.CancelledError:
            # Reload/shutdown is not a server failure. Keep a server-supplied
            # Retry-After if already received, otherwise just the normal gap.
            self.next_fetch = time.time() + max(15, retry_after)
            raise
        except (ClientError, asyncio.TimeoutError, ValueError) as exc:
            self.fetch_failures += 1
            delay = max(retry_delay(self.fetch_failures), retry_after)
            self.next_fetch = time.time()+delay
            self.log('OSM HTTP failed host=%s stage=%s status=%s error=%s elapsed=%.3fs retry_s=%.1f failures=%d',
                     host,stage,getattr(resp,'status',None),type(exc).__name__,time.monotonic()-started,delay,self.fetch_failures)
            # aiohttp exceptions may contain the full request URL including
            # private endpoint query parameters. Never propagate their text.
            detail = str(exc) if isinstance(exc, OSMResponseError) else type(exc).__name__
            raise ValueError(f'OSM download failed: {detail}') from None
        else:
            self.fetch_failures = 0
            self.next_fetch = time.time()+max(15, retry_after)
        finally:
            if resp is not None:
                # aiohttp >=3.13 exposes raw compressed body bytes; older
                # versions conservatively fall back to decoded body bytes.
                self.downloads.append([now,getattr(resp.content,'total_raw_bytes',len(body))])
            if persist:
                try:
                    await self.budget_store.async_save({'fetch_times':self.fetch_times, 'downloads':self.downloads, 'endpoint':self.settings['endpoint'], 'next_fetch':self.next_fetch, 'fetch_failures':self.fetch_failures})
                    self.detail('FETCH budget persisted: %d requests, %d bytes', len(self.fetch_times), sum(x[1] for x in self.downloads))
                except OSError:
                    _LOGGER.warning('Unable to persist Overpass budget', exc_info=True)
        return {'bbox':list(b),'timestamp':time.time(),'raw':raw,'source':'overpass'}

    def coverage(self):
        """Restore exact coverage from the snapshot, not its enclosing bbox."""
        keys = frozenset(tuple(k) for k in (self.cache or {}).get('tile_keys', []))
        if not keys:
            return None
        if self._coverage is None or self._coverage.keys != keys:
            self._coverage = TileCoverage(keys)
        return self._coverage

    def covers(self, points):
        if not self.cache:
            return False
        coverage = self.coverage()
        return coverage is not None and all(coverage.contains(p) for p in points)

    def protect_active_tiles(self):
        protect=getattr(self.tile_disk,"protect",None)
        if protect is not None and hasattr(self,"_tile_owner"):
            protect(self._tile_owner,self.active_records.keys())

    async def read_tiles(self, keys):
        """Read active RAM records first, then the permanent tile cache."""
        records = {k: self.active_records[k] for k in keys if k in self.active_records and not self.obsolete_pbf(self.active_records[k])}
        missing = set(keys) - records.keys()
        if missing:
            memo=getattr(self,'_search_tile_memo',None)
            read=getattr(self.tile_disk,'read_many_cached',None)
            if memo is not None and read is not None:
                records.update(await self._executor_job(read,sorted(missing),memo))
            else:
                records.update(await self._executor_job(self.tile_disk.read_many, sorted(missing)))
        return {k:r for k,r in records.items() if not self.obsolete_pbf(r)}

    def layered_taxi(self):
        return any(self.physical_mixed_routing())

    def car_only_graph(self):
        modes=self.physical_modes()
        return 'car' in modes and 'walking' not in modes and not self.layered_taxi()

    @staticmethod
    def build_profiles(raw, graph, coverage, previous=None, incremental=False, previous_index=None, previous_coverage=None, *, car_only=False, cancel=None):
        check_cancelled(cancel)
        started=time.monotonic()
        previous=previous or {}
        shared_state=getattr(graph,'_osm_build_state',None) if incremental and not car_only else None
        profiles={'car':driving_profile(raw,previous.get('car'),incremental,shared_state=shared_state,cancel=cancel)}
        if not car_only: profiles['walking']=walking_profile(graph,previous.get('walking'))
        check_cancelled(cancel)
        built=time.monotonic()
        nodes={}
        for profile in profiles.values(): nodes.update(profile.graph.nodes)
        combined=SimpleNamespace(nodes=nodes)
        can_extend=(previous_index is not None and previous_coverage is not None
                    and previous_coverage.keys<=coverage.keys and previous.keys()==profiles.keys()
                    and getattr(profiles['car'],'_incremental',False)
                    and (car_only or getattr(graph,'_osm_parent_token',None) is getattr(previous['walking'].graph,'_osm_token',object())))
        index=(OpenNodeIndex.extend(combined,coverage,previous_index,tuple(p.graph for p in previous.values()))
               if can_extend else OpenNodeIndex.build(combined,coverage))
        _DETAIL_LOGGER.debug('PROFILES build elapsed=%.3fs open_index=%.3fs car_edges=%d incremental=%s car_only=%s',
                      built-started,time.monotonic()-built,len(profiles['car'].graph.edges),
                      getattr(profiles['car'],'_incremental',False),car_only)
        check_cancelled(cancel)
        return profiles,index

    @logged_phase("graph_activation")
    async def activate(self, records):
        """Build an exact sparse-union graph, never a fictitious rectangle."""
        cancel=self.search_cancel_probe()
        check_cancelled(cancel)
        coverage = TileCoverage(frozenset(records))
        signature = [[*k, records[k]['timestamp']] for k in sorted(records)]
        car_only=self.car_only_graph()
        old_kind=getattr(self,'_graph_kind','walking')
        if (self.cache and self.cache.get('tile_signature') == signature and self.graph is not None
                and (old_kind!='car' or car_only)
                and records.keys()==self.active_records.keys()
                and all(r is self.active_records[k] or r==self.active_records[k] for k,r in records.items())):
            self.active_records = dict(records)
            self.protect_active_tiles()
            if self._coverage is None or self._coverage.keys != coverage.keys:
                self._coverage = coverage
            return
        started=time.monotonic()
        desired='car' if car_only else 'mixed' if 'car' in self.physical_modes() else 'walking'
        disk=getattr(self,'prepared_disk',None)
        restored=None;cache=None
        # Exact content key and checksum cover the stored graph AND merge
        # metadata. A warm restart need not walk the entire raw element list.
        if disk is not None and (self.graph is None or (old_kind=='car')!=car_only):
            saved=await self._executor_job(partial(disk.load,records,desired,with_metadata=True))
            if saved is not None:
                restored=saved[:2];meta=saved[2]
                required=('tile_conflicts','tile_missing_refs','tile_car_conflicts','tile_car_missing_refs')
                if (isinstance(meta,dict) and all(meta.get(k)==0 for k in required)
                        and meta.get('tile_signature')==signature and meta.get('bbox')==list(coverage.bbox)
                        and meta.get('tile_keys')==[list(k) for k in sorted(records)]
                        and meta.get('tile_count')==len(records) and meta.get('timestamp')==min(r['timestamp'] for r in records.values())
                        and isinstance(meta.get('osm3s'),dict)):
                    cache={**meta,'endpoint':self.settings['endpoint']}
                    self._merge_builder=None
        if cache is None:
            builder=getattr(self,"_merge_builder",None)
            if builder is None: builder=self._merge_builder=MergeBuilder()
            merge=partial(builder.merge,records,coverage.bbox,self.settings['endpoint'],cold_merge=merge_records)
            cache=await self._executor_job(merge)
        check_cancelled(cancel)
        merged=time.monotonic()
        # Source labels alone do not establish append safety. Require clean
        # old/new maps and retained cells, then compare exact OSM records.
        clean=not any(cache.get(k) for k in ('tile_conflicts','tile_missing_refs','tile_car_conflicts','tile_car_missing_refs'))
        if not clean: restored=None
        old_clean=not any((self.cache or {}).get(k) for k in ('tile_conflicts','tile_missing_refs','tile_car_conflicts','tile_car_missing_refs'))
        incremental=clean and (getattr(self,'_pbf_ready',False) or any(r.get('source')=='pbf' for r in records.values()))
        append=incremental and old_clean and set(self.active_records)<=set(records)
        old_profiles=getattr(self,'_profiles_cache',None)
        previous_profiles=old_profiles[1] if append and old_profiles and old_profiles[0] is self.graph else None
        old_state=getattr(self.graph,'_osm_build_state',None) if append and old_kind=='walking' else None
        if car_only and previous_profiles:
            old_state=getattr(previous_profiles['car'],'_osm_build_state',None)
        raw=cache.get('raw')
        if restored is None and old_state:
            raw=await self._executor_job(preserve_way_prefix,raw,old_state[1])
        profiles_cache=None
        if restored is not None:
            graph,profiles=restored
            walked=time.monotonic()
            if profiles is not None:
                nodes={}
                for profile in profiles.values(): nodes.update(profile.graph.nodes)
                index=await self._executor_job(OpenNodeIndex.build,SimpleNamespace(nodes=nodes),coverage)
                profiles_cache=(graph,profiles,index)
            self.detail('GRAPH prepared disk snapshot restored kind=%s',desired)
        else:
            graph=None if car_only else await self._executor_job(partial(from_osm,raw,self.graph if append and old_kind=='walking' else None,incremental,cancel=cancel))
            walked=time.monotonic()
            if 'car' in self.physical_modes():
                profiles,index=await self._executor_job(partial(self.build_profiles,raw,graph,coverage,previous_profiles,incremental,old_profiles[2] if previous_profiles else None,self._coverage,car_only=car_only,cancel=cancel))
                if car_only: graph=profiles['car'].graph
                profiles_cache=(graph,profiles,index)
        perf=getattr(self,'_search_perf',None)
        if perf is not None:
            perf['graph_activations']+=1
            perf['graph_build_seconds']+=time.monotonic()-started
            perf['walking_incremental_builds']+=int(hasattr(graph,'_osm_parent_token'))
            perf['car_incremental_builds']+=int(bool(profiles_cache and getattr(profiles_cache[1]['car'],'_incremental',False)))
        graph_elapsed=time.monotonic()-started
        profiles_elapsed=time.monotonic()-walked
        check_cancelled(cancel)
        # Commit only after all required operations succeeded.
        # TileDisk owns durable raw data. The active snapshot only needs
        # source metadata and identifiers after constructing the graph.
        if 'raw' in cache: cache['osm3s']=cache.pop('raw').get('osm3s',{})
        self.uncertainty_key=None
        self.uncertainty_result=None
        self.cache, self.graph = cache, graph
        self._clear_car_graph_memos()
        self._layered_static_memo=None
        self._layered_uncertainty_context=None
        self._static_mixed_memo=None
        self._traffic_witness=None
        self._graph_kind='car' if car_only else 'walking'
        self._mode_result_memo={}
        self._open_node_index = None
        self._profiles_cache = profiles_cache
        self.active_records, self._coverage = dict(records), coverage
        self.protect_active_tiles()
        self.log('GRAPH ready tiles=%d area_km2=%.3f nodes=%d edges=%d conflicts=%d elapsed=%.3fs merge_s=%.3f walking_s=%.3f profiles_s=%.3f',
                 len(records), coverage.area, len(graph.nodes), len(graph.edges), cache['tile_conflicts'],
                 graph_elapsed,merged-started,walked-merged,profiles_elapsed)
        self.log_source_age()

    def static_mode_key(self,points,accuracy,groups):
        return (self.physical_modes(),tuple(map(tuple,points)),tuple(accuracy),
                tuple(groups.members),tuple(self.model_speeds()),self.physical_mixed_routing(),
                self.settings['max_snap'],self.tolerance_seconds())

    def remember_static_mode_result(self,key,data):
        if (self.graph is None or not data.get('within_tolerance') or data.get('search_pending')
                or data.get('gps_snapshot_superseded') or data.get('held_previous_point')
                or any(self.physical_traffic()) or self.map_conflicting()
                or data.get('uncertainty_status')=='deferred_gps_change'):
            return
        memo=getattr(self,'_mode_result_memo',None)
        if memo is None: memo=self._mode_result_memo={}
        memo.pop(key,None)
        memo[key]=(self.graph,dict(data))
        while len(memo)>4: memo.pop(next(iter(memo)))
        self.remember_mode_snapshot(key,data)

    def local_snapshot_version(self,records):
        # Only a single, available, immutable PBF source can support an
        # independent certified map snapshot across graph changes.
        version=getattr(self,'_pbf_version',None)
        if (not version or not getattr(self,'_pbf_ready',False)
                or not getattr(self,'_pbf_source_available',True) or not records):
            return None
        return version if all(r.get('source')=='pbf' and r.get('pbf_version')==version
                              for r in records.values()) else None

    def remember_mode_snapshot(self,key,data):
        version=self.local_snapshot_version(self.active_records)
        if not version or not self.cache or not self.coverage() or not data.get('boundary_checked'):
            return
        snapshots=getattr(self,'_mode_snapshots',None)
        if snapshots is None: snapshots=self._mode_snapshots={}
        # Keep at most one exact snapshot per physical mode combination.
        for old_key in list(snapshots):
            if (old_key[0],old_key[5])==(key[0],key[5]): snapshots.pop(old_key)
        snapshots[key]=dict(version=version,graph=self.graph,kind=getattr(self,'_graph_kind','walking'),
            cache=self.cache,records=dict(self.active_records),coverage=self._coverage,
            profiles=getattr(self,'_profiles_cache',None),open_index=getattr(self,'_open_node_index',None),
            boundary=self.boundary_details,progress=dict(self.tile_progress),
            result=dict(data),uncertainty_result=self.uncertainty_result,uncertainty_identity=self.uncertainty_key)
        def footprint():
            graphs={};records={}
            for snapshot in snapshots.values():
                graph=snapshot['graph'];graphs[id(graph)]=graph
                if snapshot['profiles']:
                    for profile in snapshot['profiles'][1].values(): graphs[id(profile.graph)]=profile.graph
                for record in snapshot['records'].values(): records[id(record)]=record
            return (sum(len(g.edges) for g in graphs.values()),
                    sum(len(r['raw']['elements']) for r in records.values()))
        while snapshots:
            edges,elements=footprint()
            max_snapshots=1 if len(self.graph.edges)>150_000 or edges>150_000 else 2
            if len(snapshots)<=max_snapshots and edges<=500_000 and elements<=650_000: break
            snapshots.pop(next(iter(snapshots)))

    def restore_mode_snapshot(self,key):
        snapshots=getattr(self,'_mode_snapshots',{})
        saved=snapshots.get(key)
        current=self.local_snapshot_version(self.active_records)
        if (not saved or not current or saved['version']!=current or self.map_conflicting()
                or self.repair_pending() or any(self.physical_traffic())):
            return None
        # All overlapping active records must be exactly the same local
        # data, not merely have the same timestamp/source label.
        if any(self.active_records[k] is not r and self.active_records[k]['raw']!=r['raw']
               for k,r in saved['records'].items() if k in self.active_records):
            return None
        self._merge_builder=None
        self._walking_search_memo={}
        self._static_mixed_memo=None
        self._traffic_witness=None
        self._layered_traffic_witness=None
        self._clear_car_graph_memos()
        self._zone_local_walk_memo=None
        self.graph=saved['graph'];self._graph_kind=saved['kind']
        self.cache=saved['cache'];self.active_records=dict(saved['records'])
        self.protect_active_tiles()
        self._coverage=saved['coverage'];self._profiles_cache=saved['profiles']
        self._open_node_index=saved['open_index'];self.boundary_details=saved['boundary']
        self.tile_progress=dict(saved['progress'])
        self.uncertainty_key=saved['uncertainty_identity'];self.uncertainty_result=saved['uncertainty_result']
        self._local_recovery_memo=None
        self._traffic_matcher=None;self._traffic_expiry=None
        snapshots.pop(key);snapshots[key]=saved
        self.log('DECISION independent certified PBF mode snapshot reused')
        return self.graph,saved['result']

    def mode_window_key(self):
        return ','.join('taxi' if m=='car' and mixed else m
                        for m,mixed in zip(self.physical_modes(),self.physical_mixed_routing()))

    def mode_changed_since(self,previous):
        prior=previous.get('travel_modes')
        return bool(prior and (tuple(prior)!=self.physical_modes() or
                    tuple(previous.get('mixed_routing_enabled',(False,)*len(prior)))!=self.physical_mixed_routing()))

    def mode_window(self,seeds):
        keys=getattr(self,'_mode_windows',{}).get(self.mode_window_key(),frozenset())
        return keys if keys and can_reuse_tiles(TileCoverage(keys),seeds) else frozenset()

    def remember_mode_window(self,keys):
        if not keys or len(keys)>2048: return
        windows=getattr(self,'_mode_windows',None)
        if windows is None: windows=self._mode_windows={}
        mode=self.mode_window_key()
        windows.pop(mode,None)
        windows[mode]=frozenset(keys)
        while len(windows)>12: windows.pop(next(iter(windows)))

    @logged_phase("active_map_save")
    async def save_active(self):
        """Persist the index only when its last successful contents change."""
        if not self.cache or not self.cache.get('tile_keys'):
            return
        keys = frozenset(tuple(k) for k in self.cache['tile_keys'])
        index = (CACHE_SCHEMA, keys)
        windows=getattr(self,'_mode_windows',{})
        if index == self._saved_active_index and windows==getattr(self,'_saved_mode_windows',{}):
            return
        try:
            await self.store.async_save({'endpoint': index[0], 'tile_keys': [list(k) for k in sorted(keys)],
                                         'mode_windows':{mode:[list(k) for k in sorted(value)] for mode,value in windows.items()}})
        except OSError:
            _LOGGER.warning('Unable to persist active map; individual tiles remain saved', exc_info=True)
        else:
            self._saved_active_index = index
            self._saved_mode_windows=dict(windows)

    @logged_phase("map_search")
    async def search_tiles(self, points, *, members=None):
        # A single map/traffic scheduler owns the refresh. The traffic loop
        # yields before each network batch if the map can still improve.
        self._traffic_map_first=True
        self._search_tile_memo=OrderedDict()
        self._layered_refinement_budget=dict(max_solves=2,max_samples=8,max_segments=512)
        self._layered_resume_budget=1
        self._layered_traffic_window_budget=1
        self._layered_hysteresis_budget=1
        self._search_perf=dict(graph_activations=0,graph_build_seconds=0.,walking_incremental_builds=0,
                               car_incremental_builds=0,mixed_solver_seconds=0.,
                               local_search_cache_hits=0,local_search_pbf_tiles_generated=0,local_tile_reads=0)
        try:
            return await self._search_tiles_impl(points,members=members)
        finally:
            self._traffic_map_first=False
            self._map_priority_result=None
            self._search_perf=None
            self._search_tile_memo=None
            self._layered_refinement_budget=None
            self._layered_resume_budget=0
            self._layered_traffic_window_budget=0
            self._layered_hysteresis_budget=0

    def require_current_mode(self):
        generation=getattr(self,'_mode_generation_snapshot',None)
        if generation is not None and generation!=getattr(self,'_mode_generation',0):
            raise FetchDeferred('Travel mode changed; recalculating')

    @logged_phase("local_tiles")
    async def local_batch(self, records, keys, limit, count, online_limit=None):
        """Fill an ordered, bounded set of cells from disk/PBF only.

        Never starts HTTP, never treats a failed extraction as coverage.
        """
        started=time.monotonic()
        provider=self.pbf_provider
        area=TileCoverage(frozenset(records)).area if records else 0.
        online_limit=float(self.settings['max_area']) if online_limit is None else online_limit
        online_area=sum(bbox_area(tile_bbox(k)) for k,r in records.items() if r.get('source')!='pbf')
        online_only=getattr(self,'_local_online_only',set())
        choices=list(dict.fromkeys(k for k in keys if k is not None and k not in records))
        if not choices: return 0
        # Bound speculative work including disk reads, even for long corridors.
        choices=choices[:max(32,count*4)]
        # Bound the scan, not the number of decoded records up front.
        read_s=coverage_s=extract_s=0.
        read_count=added=generated=hits=0
        offset=0
        timestamp_reader=getattr(provider,'snapshot_timestamp',None)
        timestamp_known=timestamp_reader is not None
        local_stamp=None; timestamp_loaded=False
        while offset<len(choices) and added<count:
            self.require_current_mode()
            chunk=[];chunk_area=area
            while offset<len(choices) and len(chunk)<count-added:
                key=choices[offset];extra=bbox_area(tile_bbox(key))
                if area+extra>limit+1e-8:
                    offset+=1;continue
                if chunk_area+extra>limit+1e-8:
                    break  # reconsider if an earlier candidate was unavailable
                chunk.append(key);chunk_area+=extra;offset+=1
            if not chunk: break
            phase=time.monotonic()
            found=await self.read_tiles(chunk)
            read_s+=time.monotonic()-phase;read_count+=len(chunk)
            # Current cached PBF records already passed the version check.
            phase=time.monotonic()
            needs_mask=[k for k in chunk if (found.get(k) or {}).get('source')!='pbf']
            checked=await self._executor_job(provider.coverage_mask,[tile_bbox(k) for k in needs_mask]) if needs_mask else []
            by_key=dict(zip(needs_mask,checked))
            mask=[by_key.get(k,False) for k in chunk]
            if timestamp_known and not timestamp_loaded and any(r.get('source')!='pbf' for r in found.values()):
                local_stamp=await self._executor_job(timestamp_reader)
                timestamp_loaded=True
            coverage_s+=time.monotonic()-phase
            phase=time.monotonic()
            prepared={}
            prepared_keys=set()
            many=getattr(provider,'tile_many',None)
            max_bytes=self.settings.get('max_response_mib',DEFAULTS['max_response_mib'])*MIB
            if many is not None:
                planned_area=area; planned_online=online_area; planned=0
                for key,covered in zip(chunk,mask):
                    extra=bbox_area(tile_bbox(key))
                    if planned_area+extra>limit+1e-8: continue
                    existing=found.get(key)
                    if existing is not None and existing.get('source')=='pbf':
                        pass
                    else:
                        old_stamp=stamp(existing['raw'])[0] if existing is not None else None
                        prefer_online=existing is not None and (not covered or key in online_only or
                            (timestamp_known and old_stamp is not None and (local_stamp is None or local_stamp<old_stamp)))
                        if covered and not prefer_online:
                            prepared_keys.add(key)
                        elif existing is not None:
                            if planned_online+extra>online_limit+1e-8: continue
                            planned_online+=extra
                        else: continue
                    planned_area+=extra;planned+=1
                    if planned>=count-added: break
                if prepared_keys:
                    self.require_current_mode()
                    prepared=await self._executor_job(many,[tile_bbox(k) for k in sorted(prepared_keys)],max_bytes)
            for key,covered in zip(chunk,mask):
                self.require_current_mode()
                extra=bbox_area(tile_bbox(key))
                if area+extra>limit+1e-8: continue
                existing=found.get(key)
                record=existing
                if existing is None or existing.get('source')!='pbf':
                    old_stamp=stamp(existing['raw'])[0] if existing is not None else None
                    prefer_online=existing is not None and (not covered or key in online_only or
                        (timestamp_known and old_stamp is not None and (local_stamp is None or local_stamp<old_stamp)))
                    if prefer_online:
                        online_only.add(key)
                    elif covered:
                        if key in prepared_keys:
                            local=prepared.get(tile_bbox(key))
                        else:
                            local=await self._executor_job(provider.tile,tile_bbox(key),max_bytes,False)
                        if local is not None and not self.obsolete_pbf(local):
                            new_stamp=stamp(local['raw'])[0]
                            if old_stamp is not None and (new_stamp is None or new_stamp<old_stamp):
                                online_only.add(key)
                            else:
                                try: local=await self.persist_tile(key,local)
                                except ValueError: pass
                                else: record=local
                    if record is None: continue
                if record.get('source')!='pbf':
                    if online_area+extra>online_limit+1e-8: continue
                    online_area+=extra
                records[key]=record
                if record is existing: hits+=1
                else: generated+=1
                area+=extra;added+=1
                if added>=count: break
            extract_s+=time.monotonic()-phase
        if added:
            perf=getattr(self,'_search_perf',None)
            if perf is not None:
                perf['local_search_cache_hits']+=hits
                perf['local_search_pbf_tiles_generated']+=generated
                perf['local_tile_reads']=perf.get('local_tile_reads',0)+read_count
            self.log('TILE LOCAL BATCH added=%d cache_hits=%d generated=%d read=%d area_km2=%.3f elapsed=%.3fs read_s=%.3f coverage_s=%.3f extract_s=%.3f',
                     added,hits,generated,read_count,area,time.monotonic()-started,read_s,coverage_s,extract_s)
        return added

    @staticmethod
    def local_corridor(points):
        """Speculative connecting cells, never used as an exclusion proof."""
        connected={0};remaining=set(range(1,len(points)));keys=[]
        while remaining:
            _,i,j=min((distance(points[i],points[j]),i,j) for i in connected for j in remaining)
            connected.add(j);remaining.remove(j)
            try:
                cells=segment_xyz_tiles(points[i],points[j],OSM_ZOOM)
            except ValueError: continue
            a,b=point_tile(points[i]),point_tile(points[j])
            cells=sorted(((y,x) for _,x,y in cells),key=lambda k:(abs(2*k[0]-a[0]-b[0])+abs(2*k[1]-a[1]-b[1]),k))
            keys.extend(cells)
        return list(dict.fromkeys(keys))

    def publish_local_progress(self, result, points, records, limit, online_limit):
        """Publish one useful route while local certification continues.

        Only a real refresh has a GPS/mode snapshot and HA listeners. Never
        commit intermediate data to last_result or the departure reference.
        """
        context=getattr(self,'_routing_context',None)
        notify=getattr(self,'async_update_listeners',None)
        if ((getattr(self,'data',None) or {}).get('route_available')
                or result.get('gps_snap_network_pending') or result.get('walking_snap_network_pending')
                or not context or not notify or not getattr(self,'_refresh_input',None)
                or getattr(self,'_mode_snapshot',None) is None
                or self._mode_snapshot!=self.requested_modes()
                or getattr(self,'_mode_generation_snapshot',None)!=getattr(self,'_mode_generation',0)
                or self._traffic_snapshot!=self.requested_traffic()
                or (any(self.physical_traffic()) and result.get('car_model')!='osm_traffic_estimate')
                or self.map_conflicting() or not self.gps_ready()):
            return False
        groups,speeds=context
        try:
            samples=[self.read_source(entity,self.hass.states.get(entity)) for entity in self.trackers]
            current,accuracy=map(list,zip(*samples))
        except (ValueError,TypeError,AttributeError,KeyError): return False
        if self.snapshot_changed(groups.metadata(),current,accuracy):
            # snapshot_changed expects network data to be marked as such;
            # group metadata suffices, no stale/unrouted coordinates publish.
            return False
        data=self.format_result(result,points,'provisional','Local search continuing')
        fixed=0 in speeds
        data.update(groups.metadata(),effective_speeds_kmh=[v*3.6 for v in speeds],
                    stationary_persons=[i+1 for i,v in enumerate(self.model_speeds()) if v==0],fixed_target=fixed,input_gps_accuracy_m=list(self.gps_accuracy),
                    search_pending=True,search_exhausted=False,search_area_km2=round(self.coverage().area,3),
                    search_area_limit_km2=limit,search_online_area_limit_km2=online_limit,
                    tiles_cached=len(records),tiles_required=len(records)+1,tiles_missing=1,
                    tiles_missing_start=0,search_strategy='local_batch_corridor',
                    within_tolerance=False,boundary_checked=False,position_quality=position_quality(self.gps_accuracy),
                    gps_snapshot_superseded=False)
        data.update(empty_estimate(groups.accuracy,fixed=fixed))
        if fixed:
            accuracy=groups.accuracy[speeds.index(0)]
            data['meeting_accuracy_m']=ceil(accuracy) if accuracy is not None else None
        data['input_gps_accuracy_m']=list(self.gps_accuracy)
        if result.get('snap_strategy')=='alternative_local': data['bound_scope']+='_selected_snaps'
        if groups.mode=='grouped_network': data['bound_scope']+='_grouped'
        for key in ('individual_m','snap_m','snap_clearance_m','route_geometry'):
            if key in data: data[key]=groups.expand(data[key])
        if 'car' in self.physical_modes():
            # The 160 km/h cap is only a bound, never an ETA conversion.
            data['individual_seconds']=groups.expand(data['individual_seconds'])
            data['bound_scope']+='_car_static_shared_road_model'
            data['uncertainty_status']='unknown'
            data['uncertainty_method']='gps_mixed_static_scenarios'
        else:
            data['individual_seconds']=[d/(v/3.6) if v else 0. for d,v in zip(data['individual_m'],self.model_speeds())]
        if fixed: data['bound_scope']+='_fixed_target'
        if any(self.physical_traffic()):
            data['traffic_model_within_tolerance']=False
            data['traffic_joint_model_within_tolerance']=False
            data['traffic_verified']=False
            data['traffic_map_model_within_tolerance']=False
            if result.get('multimodal_joint_domain'):
                preserve_proof_publication(data,result)
            else:
                data['lower_bound_seconds']=min(data['travel_seconds'],geometric_lower_seconds(points,speeds,result))
                data['optimality_gap_seconds']=max(0.,data['travel_seconds']-data['lower_bound_seconds'])
            data['bound_scope']='geometric_traffic_snapshot_estimate'
            data['reason']='Traffic snapshot route; search continuing'
            data['uncertainty_status']='car_profile_not_supported'
            data['uncertainty_method']='not_evaluated'
            if 'traffic_green_nominal_individual_seconds' in result:
                apply_green_eta(data,result,groups,expanded=True)
        data['individual_minutes']=[round(v/60,2) for v in data['individual_seconds']]
        # Keep all route entities consistent; absolute timestamps still
        # belong to the final revalidated schedule only.
        data.update(build_departure_plan(data))
        published=publication_data(data)
        if not published.get('route_available'): return False
        self.data=published
        if hasattr(self,'last_update_success'): self.last_update_success=True
        notify()
        self.log('TILE LOCAL provisional route published while search continues')
        return True

    async def _search_tiles_impl(self, points, *, members=None):
        """Best-first expansion; at most one successful HTTP tile per refresh.

        Mandatory start cells are loaded first. After each feasible solution,
        legacy routing filters noncompetitive sides. Joint Taxi routing
        ranks all cells, because unseen full ways and changed GPS roots
        invalidate hard exclusion by a conditional frontier bound.
        Cache hits cannot leapfrog an urgent joint-domain tier.
        No-route results expand by the same geometric priorities. A failed
        download never deletes an active graph or any permanent tile.
        """
        members = tuple((i,) for i in range(len(points))) if members is None else members
        seeds = {point_tile(p) for p in points}
        previous = self.coverage()
        # A distant teleport should not spend the active area budget on old
        # disconnected regions; the permanent disk cache remains intact.
        reuse=previous and can_reuse_tiles(previous,seeds)
        keys=set(previous.keys)|seeds if reuse else set(seeds)
        if previous and not reuse:
            self._local_window_anchor=self._local_window_peak_span=None
        # Allow mandatory whole start cells even under a small configured limit;
        # expansion uses actual area, including all loaded cells.
        online_limit = max(float(self.settings['max_area']), TileCoverage(frozenset(seeds)).area)
        provider=getattr(self,'pbf_provider',None)
        local_ready=bool(provider and getattr(self,'_pbf_ready',False))
        limit=max(online_limit,float(self.settings.get('pbf_max_area',DEFAULTS['pbf_max_area']))) if local_ready else online_limit
        mode_changed=self.mode_changed_since(self.last_result or {})
        warm=self.mode_window(seeds) if mode_changed else frozenset()
        if warm:
            # A mode's own footprint is preferable to the union with an
            # unrelated much larger graph. Small existing graphs may still
            # profit from retaining a shared RAM profile.
            union=keys|set(warm)
            own=set(warm)|seeds
            if local_ready and len(union)>max(4,2*len(own)) and TileCoverage(frozenset(own)).area<=limit+1e-8:
                keys=own
            elif TileCoverage(frozenset(union)).area<=limit+1e-8:
                keys=union
            elif TileCoverage(frozenset(own)).area<=limit+1e-8:
                keys=own
            self.detail('TILE mode window hint cells=%d',len(warm))
        if local_ready:
            keys=await self.local_working_set(keys,points,mode_changed=mode_changed)
        if TileCoverage(frozenset(keys)).area > limit + 1e-8:
            keys = trim_active_tiles(keys, seeds, points, limit)
        records = await self.read_tiles(keys)
        self.log('MAP search seeds=%d initial=%d cached=%d area_limit_km2=%.3f pbf_ready=%s modes=%s', len(seeds),len(keys),len(records),limit,local_ready,self.active_modes())
        attempted = False
        map_downloaded = False
        reason = None
        repair_reason = None
        result = None
        checked = False
        candidates = []
        eligible = []
        next_missing = None
        self._fixed_progress = {}
        self._snap_recovery = None
        self.boundary_details = None
        search_started=time.monotonic()
        evaluations=0
        local_batches=0
        local_tiles_added=0
        self._local_online_only=set()
        progress_published=False
        side_cache={} if local_ready else None
        failed_index = None
        snap_failure_reason = None
        exhausted = False
        used_graph_priority=False
        joint_exploration=0
        joint_low_priority=0
        joint_exploration_deferred=False
        joint_map_budget_deferred=False
        first_evaluated_keys=None
        resume_map_slice=bool((self.last_result or {}).get('joint_map_budget_deferred'))
        pending = set(seeds) - records.keys()
        corridor_pending=local_ready and len(seeds)>1 and not (self.last_result or {}).get('individual_seconds')
        for step in range(MAX_SEARCH_STEPS+1):
            self.require_current_mode()
            if pending:
                if local_ready and step<MAX_SEARCH_STEPS:
                    added=await self.local_batch(records,sorted(pending),limit,LOCAL_BATCH_MAX,online_limit)
                    if added:
                        pending-=records.keys();map_downloaded=True
                        local_batches+=1;local_tiles_added+=added
                        continue
                key = min(pending)
                if attempted or step==MAX_SEARCH_STEPS:
                    reason = reason or 'Waiting for mandatory start tiles'
                    break
                attempted = True
                try:
                    record = await self.download_tile(tile_bbox(key))
                    record=await self.persist_tile(key, record)
                    attempted = record.get('source') != 'pbf'
                    records[key] = record
                    map_downloaded = True
                    pending.remove(key)
                except ValueError as exc:
                    reason = str(exc)
                    self.detail('TILE SEED deferred key=%r reason=%s', key, exc)
                    break
                continue
            if corridor_pending:
                corridor_pending=False
                # A long cold start can skip an expensive solve of two
                # disconnected seed islands. Never fetch this via HTTP.
                corridor=self.local_corridor(points)
                if len(corridor)>=4:
                    added=await self.local_batch(records,corridor,limit,LOCAL_BATCH_MAX,online_limit)
                    map_downloaded=map_downloaded or bool(added)
                    if added: local_batches+=1;local_tiles_added+=added
            await self.activate(records)
            evaluations+=1
            if first_evaluated_keys is None:first_evaluated_keys=frozenset(records)
            coverage = self.coverage()
            candidates = await self._executor_job(partial(coverage.candidates,points,self.routing_speeds(points),side_cache=side_cache)) if local_ready else await self._executor_job(coverage.candidates, points, self.routing_speeds(points))
            result, checked = None, False
            eligible = []
            self.boundary_details = None
            self._frontier_scores={}
            self._map_priority_result=None
            failed_index = None
            snap_failure_reason = None
            self._fixed_progress = {}
            self._snap_recovery = None
            # The prior iteration may have failed to snap before expansion.
            # Re-evaluate its reason with the newly activated graph.
            reason = repair_reason
            try:
                # Only defer once per refresh, while missing local corridor
                # cells can still be loaded. If expansion fails, retry on
                # the same graph with the full configured recovery radius.
                self._defer_wide_snap=bool(local_ready and evaluations==1 and len(seeds)>1 and step<MAX_SEARCH_STEPS
                    and any(k not in records and coverage.area+bbox_area(tile_bbox(k))<=limit+1e-8 for k in self.local_corridor(points)))
                result, checked = await self.run_solver(points, candidates)
                self.require_current_mode()
            except SnapError as exc:
                self.boundary_details = {'graph_skip_reason': 'snap_failed'}
                failed_index = exc.index
                snap_failure_reason = str(exc)
                reason = repair_reason or str(exc)
                self.log('TILE SNAP failed index=%s; checking nearby missing cells: %s', failed_index, exc)
            finally:
                self._defer_wide_snap=False
            # Repair contradictory route data before pursuing detours; older
            # snapshots can be responsible for a missing connection.
            now = time.time()
            repairs = self.recent_conflict_attempts(now)
            conflict_keys={tuple(k) for attr in self.conflict_fields() for k in self.cache.get(attr,[])}
            # A finished repair may have been reaped before this calculation,
            # or during an earlier solver await. Its cooldown is already set;
            # report the error once even if the repair is no longer eligible.
            self.reap_http_task()
            notices=self.recent_http_errors()
            for key in sorted(conflict_keys & records.keys() & notices.keys()):
                error,deferred,repair,_=notices[key]
                if repair and not deferred:
                    self.consume_http_notice(key)
                    repair_reason=reason=error
                    attempted=True
            repairable=[k for k in conflict_keys if k in records and now - repairs.get(k, 0) > CONFLICT_RETRY_SECONDS]
            if repairable and not attempted and step<MAX_SEARCH_STEPS:
                def source_priority(k):
                    t,_=stamp(records[k]['raw'])
                    return (t if t is not None else float('-inf'),records[k]['timestamp'],k)
                key=min(repairable,key=source_priority)
                attempted=True
                self._prefer_overpass_repair=records[key].get('source')=='pbf'
                self._repair_request_key=key
                try:
                    record=await self.download_tile(tile_bbox(key))
                    record=await self.persist_tile(key,record)
                    attempted = record.get('source') != 'pbf'
                    records[key]=record
                    map_downloaded = True
                    repairs[key]=time.time()
                    continue
                except FetchDeferred as exc:
                    reason=str(exc)
                except ValueError as exc:
                    repairs[key]=time.time()
                    reason=str(exc)
                finally:
                    self._prefer_overpass_repair=False
                    self._repair_request_key=None
                repair_reason = reason
                self.detail('TILE REPAIR deferred key=%r reason=%s',key,reason)
            if (result and result.get('traffic_map_deferred')) or (result is None and getattr(self,'_traffic_meta',{}).get('traffic_map_deferred')):
                reason=('Traffic matching limits local optimality; geographic alternatives not excluded' if result else
                        'No drivable route from current GPS projection due to modeled traffic closures' if getattr(self,'_traffic_meta',{}).get('traffic_start_blocked_confirmed') else
                        'No route in current traffic model; geographic alternatives not excluded')
                break
            if result and (result['within_tolerance'] or result.get('traffic_geographic_sealed') or result.get('multimodal_search_satisfied') or result.get('multimodal_map_deferred')):
                # Refresh a usable old tile only after boundary search has
                # finished. No speculative expansion to refresh source age.
                expired = [k for k,r in records.items() if self.tile_expired(r,time.time())]
                if expired and not attempted and step < MAX_SEARCH_STEPS:
                    key = min(expired, key=lambda k: records[k]['timestamp'])
                    attempted = True
                    try:
                        record = await self.download_tile(tile_bbox(key))
                        record=await self.persist_tile(key,record)
                        attempted = record.get('source') != 'pbf'
                        records[key] = record
                        map_downloaded = True
                    except ValueError as exc:
                        reason = str(exc)
                        break
                    continue
                reason = reason or ('Waiting for tile maintenance' if expired else
                    'Physical gap within tolerance on current verified witness; GPS remapping not certified'
                    if result.get('multimodal_search_satisfied') else None)
                break
            recovery = self._snap_recovery
            sealed = result is None and recovery is not None and recovery.exhausted
            network_pending=any(self._fixed_progress.get(k) for k in ('gps_snap_network_pending','walking_snap_network_pending'))
            graph_sealed = result is None and not network_pending and (self.boundary_details or {}).get('graph_no_route', False)
            priority_result=getattr(self,'_map_priority_result',None) or result
            ordered = [] if sealed or graph_sealed else prioritized(candidates, priority_result, self.settings['max_snap'], None if network_pending else failed_index,
                                  fixed_progress=self._fixed_progress)
            # Joint route-side bounds are only priorities. Do not lose an
            # unknown overhanging way or a different GPS component.
            joint_frontier=None
            joint_low_priority=0
            if result and result.get('multimodal_joint_domain'):
                scores=getattr(self,'_frontier_scores',{})
                joint_frontier=joint_frontier_plan(ordered,priority_result,self.routing_speeds(points),self.tolerance_seconds(),attachment_scores=scores)
                ordered=list(joint_frontier.ordered)
                if scores:
                    used_graph_priority=True
                    if _DETAIL_LOGGER.isEnabledFor(logging.DEBUG):
                        self.detail('TILE joint attachment priority (heuristic only): %r',[(c.key,scores.get(c.key)) for c in ordered[:8]])
                joint_low_priority=sum(joint_frontier.tier(c)==JOINT_EXPLORATORY for c in ordered if c.key is not None)
            elif result:
                ordered = relevant_candidates(ordered, priority_result, self.routing_speeds(points), self.tolerance_seconds())
            if joint_frontier is None and failed_index is None and any(isfinite(v) for row in getattr(self,'_frontier_scores',{}).values() for v in row):
                ranked=rank_graph_frontier(ordered,self._frontier_scores,priority_result,self.routing_speeds(points),self.tolerance_seconds(),self._fixed_progress)
                used_graph_priority=used_graph_priority or bool(ranked)
                if ranked and _DETAIL_LOGGER.isEnabledFor(logging.DEBUG):
                    self.detail('TILE graph priority (heuristic, not certificate): %r',[(c.key, self._frontier_scores.get(c.key)) for c in ranked[:8]])
                ordered=ranked
            online_area=sum(bbox_area(tile_bbox(k)) for k,r in records.items() if r.get('source')!='pbf')
            potential=[c for c in ordered if c.key is not None and c.key not in records
                       and coverage.area+bbox_area(tile_bbox(c.key))<=limit+1e-8]
            if local_ready and potential:
                boxes=[tile_bbox(c.key) for c in potential]
                local_coverage=await self._executor_job(provider.coverage_mask,boxes)
                eligible=[c for c,box,is_local in zip(potential,boxes,local_coverage)
                          if (is_local and c.key not in self._local_online_only) or online_area+bbox_area(box)<=online_limit+1e-8]
            else: eligible=potential
            self.detail('MAP frontier step=%d area_km2=%.3f candidates=%d eligible=%d',step,coverage.area,len(ordered),len(eligible))
            if not eligible and self._fixed_progress.get('wide_snap_deferred'):
                continue  # no expansion available: evaluate full domain now
            if not eligible:
                expired_keys = [k for k,r in records.items() if self.tile_expired(r,time.time())]
                if expired_keys and not attempted and step < MAX_SEARCH_STEPS:
                    key = min(expired_keys, key=lambda k: records[k]['timestamp'])
                    attempted = True
                    try:
                        record = await self.download_tile(tile_bbox(key))
                        record=await self.persist_tile(key,record)
                        attempted = record.get('source') != 'pbf'
                        records[key] = record
                        map_downloaded = True
                    except ValueError as exc:
                        reason = str(exc)
                        break
                    continue
                if expired_keys or self.repair_pending():
                    reason = reason or 'Waiting for tile maintenance'
                    break
                if provider is not None and self.pbf_index_pending() and not sealed and not graph_sealed and ordered:
                    reason='Waiting for local PBF index; continuing next refresh'
                    break
                exhausted = True
                reason = repair_reason or ('Search area limit or unsupported geographic boundary reached; walking network connection unresolved' if self._fixed_progress.get('walking_snap_network_pending') else
                    'GPS public road network unresolved within available map/search limits' if self._fixed_progress.get('gps_snap_network_pending') else
                    'No common reachable path: closed local snap components; no connecting alternative within snap radius' if sealed else
                    ('No common reachable path: no reachable open graph attachment; snap radii covered' if graph_sealed else
                    (reason if failed_index is not None and not ordered else 'Search area limit or unsupported geographic boundary reached')))
                break
            # Mandatory snap/component work is never deferred. On a usable
            # clean route, pause optional map work for the local ledger,
            # a conditional bound, or two non-improving optional probes.
            if (joint_frontier is not None and result.get('multimodal_optional_map_ready')
                    and joint_frontier.tier(eligible[0])>=JOINT_ROUTE):
                pause=result.get('multimodal_optional_map_pause')
                if pause!='local_work':
                    optional_signature=(tuple(map(tuple,points)),tuple(self.active_modes()),tuple(self.physical_traffic()),
                                        tuple(self.routing_speeds(points)),tuple(getattr(self,'gps_accuracy',None) or ()),
                                        self.settings['max_snap'],self.settings.get('car_gps_recovery_m'),self.tolerance_seconds())
                    probe=optional_map_probe(getattr(self,'_joint_optional_map_probe',None),
                        optional_signature,records,result['travel_seconds'],self.tolerance_seconds())
                    self._joint_optional_map_probe=probe
                    if pause is None and probe[-1]>=2:pause='no_material_improvement'
                if pause:
                    result.update(multimodal_map_deferred=True,multimodal_map_defer_reason=pause)
                    next_missing=None
                    expired_keys=[k for k,r in records.items() if self.tile_expired(r,time.time())]
                    if expired_keys and not attempted and step<MAX_SEARCH_STEPS:
                        key=min(expired_keys,key=lambda k:records[k]['timestamp'])
                        attempted=True
                        try:
                            records[key]=await self.persist_tile(key,await self.download_tile(tile_bbox(key)))
                            attempted=records[key].get('source')!='pbf';map_downloaded=True
                        except ValueError as exc:
                            reason=str(exc);break
                        continue
                    reason=reason or ('Waiting for tile maintenance' if expired_keys else
                        'Optional joint map search deferred: '+pause+'; global optimum unproved')
                    self.log('MAP joint optional expansion paused reason=%s tiles=%d',pause,len(records))
                    break
            else:self._joint_optional_map_probe=None
            # With no route, obey the best-first order strictly. Legacy
            # feasible routing may batch all eligible cached cells;
            # joint routing only batches its highest eligible tier.
            first = eligible[0]
            next_missing = first.key
            exploratory=joint_frontier is not None and joint_frontier.tier(first)==JOINT_EXPLORATORY
            # Limit speculative expansion, not the domain. The next
            # refresh can reconsider every deferred cell on its new graph.
            if exploratory and joint_exploration>=1:
                joint_exploration_deferred=True
                reason='Low-priority joint map exploration deferred; continuing next refresh'
                break
            if joint_frontier is not None:
                pool=joint_frontier.batch(eligible)
            elif result:
                pool = eligible
            elif failed_index is None:
                # In a partial fixed-target solve, snap priority still wins
                # over the route bound when batching equal-ranked cache hits.
                def snap_needed(c):
                    return partial_snap_needed(c, self._fixed_progress)
                pool = [c for c in eligible if snap_needed(c) == snap_needed(first)
                        and c.lower_cost <= first.lower_cost + 1e-8]
            else:
                pool = [first]
            # Do not let a cache hit override a higher-priority snap repair.
            if joint_frontier is None and result and not (self.boundary_details or {}).get('snap_covered'):
                pool = [c for c in eligible if result_snap_needed(c,priority_result)] or [first]
            if step == MAX_SEARCH_STEPS:
                reason = "Local search step limit reached; continuing next refresh"
                break
            # Do not start another expensive activation after the soft slice.
            # On the next refresh permit at least one actual map extension,
            # even if re-evaluating the initial snapshot already took >12 s.
            # This is scheduling only: no candidate is excluded, and the
            # returned route/coverage describe the same evaluated snapshot.
            if (self.layered_taxi() and (result is None or result.get('multimodal_joint_domain'))
                    and time.monotonic()-search_started>=JOINT_MAP_SLICE_SECONDS
                    and (not resume_map_slice or frozenset(records)!=first_evaluated_keys)):
                joint_map_budget_deferred=True
                reason='Joint map time slice reached; continuing next refresh'
                self.log('MAP joint time slice elapsed=%.3fs evaluations=%d route_available=%s; preserving evaluated map',
                         time.monotonic()-search_started,evaluations,result is not None)
                break
            if result and not progress_published and not result.get('within_tolerance'):
                progress_published=self.publish_local_progress(result,points,records,limit,online_limit)
            if local_ready:
                batch_keys=[c.key for c in (pool if joint_frontier is not None else eligible)]
                if result is None and failed_index is None and not any(partial_snap_needed(c,self._fixed_progress) for c in eligible):
                    batch_keys=self.local_corridor(points)+batch_keys
                if failed_index is not None:
                    batch_count=LOCAL_BATCH_NEAR
                elif result is None:
                    batch_count=LOCAL_BATCH_MAX
                else:
                    gap=(priority_result or result).get('optimality_gap_seconds',inf)
                    if gap is None:gap=inf
                    # The traffic scheduler may request map work using a
                    # lower witness different from the published ETA. Batch
                    # according to that witness, not the nominal map gap.
                    batch_count=LOCAL_BATCH_NEAR if gap<=max(30.,3*self.tolerance_seconds()) else LOCAL_BATCH_MAX
                if result is not None and 'car' in self.active_modes() and failed_index is None:
                    # Graph scores are ONLY priorities; unscored/later cells
                    # remain eligible. If few attachments look promising,
                    # check those first rather than pay for a full batch.
                    scores=getattr(self,'_frontier_scores',{})
                    threshold=(priority_result or result)['travel_seconds']+self.tolerance_seconds()
                    promising=sum(min(scores.get(key,()),default=inf)<=threshold for key in batch_keys)
                    # Large static fixed-target maps can profit from a larger
                    # local batch; all other cells remain eligible.
                    if (self.car_only_graph() and 0 in self.routing_speeds(points)
                            and gap>max(120.,8*self.tolerance_seconds()) and len(self.graph.edges)>30_000):
                        batch_count=min(16,max(batch_count,promising))
                    if 0<promising<batch_count:
                        batch_count=promising
                if exploratory:batch_count=1
                self.log('MAP expansion trigger=%s candidates=%d batch=%d upper_s=%s lower_s=%s gap_s=%s tolerance_s=%s',
                         'gps_network_pending' if self._fixed_progress.get('gps_snap_network_pending') else 'snap_repair' if failed_index is not None else 'traffic_boundary' if getattr(self,'_map_priority_result',None) is not None else 'no_route' if result is None else 'map_boundary',
                         len(batch_keys),batch_count,(priority_result or {}).get('upper_bound_seconds'),
                         (priority_result or {}).get('lower_bound_seconds'),(priority_result or {}).get('optimality_gap_seconds'),self.tolerance_seconds())
                added=await self.local_batch(records,batch_keys,limit,batch_count,online_limit)
                if added:
                    map_downloaded=True;next_missing=None
                    local_batches+=1;local_tiles_added+=added
                    if exploratory:joint_exploration+=added
                    continue
                if self._fixed_progress.get('wide_snap_deferred'):
                    continue  # PBF/cache could not extend; evaluate wide domain
                # Newly discovered fresher online-only tiles may not fit the
                # online area cap. Do not re-extract them via the normal path.
                allowed=[c for c in eligible if c.key not in self._local_online_only
                         or online_area+bbox_area(tile_bbox(c.key))<=online_limit+1e-8]
                if not allowed:
                    exhausted=True;next_missing=None
                    reason='Search area limit reached for cached Overpass tiles'
                    break
                if allowed[0]!=first:
                    first=allowed[0];next_missing=first.key
                    exploratory=joint_frontier is not None and joint_frontier.tier(first)==JOINT_EXPLORATORY
                    if exploratory and joint_exploration>=1:
                        joint_exploration_deferred=True
                        reason='Low-priority joint map exploration deferred; continuing next refresh'
                        break
                    pool=[first]
                else:
                    pool=[c for c in pool if c in allowed]
                eligible=allowed
            found = await self.read_tiles([c.key for c in pool])
            hits = list(cached_expansions(pool, found, coverage.area, limit))
            if local_ready:
                accepted=[];used_online=online_area
                for candidate in hits:
                    if found[candidate.key].get('source')!='pbf':
                        extra=bbox_area(tile_bbox(candidate.key))
                        if used_online+extra>online_limit+1e-8: continue
                        used_online+=extra
                    accepted.append(candidate)
                hits=accepted
            if hits:
                for candidate in hits:
                    records[candidate.key] = found[candidate.key]
                    self.detail('TILE EXPAND cache hit key=%r priority_bound_s=%.3f', candidate.key, candidate.lower_cost)
                if exploratory:joint_exploration+=len(hits)
                next_missing = None
                continue
            if attempted:
                reason = reason or 'Waiting for next permitted tile download'
                break
            attempted = True
            key = first.key
            self.detail('TILE EXPAND download key=%r priority_bound_s=%.3f', key, first.lower_cost)
            self._restrict_overpass=local_ready and online_area+bbox_area(tile_bbox(key))>online_limit+1e-8
            try:
                record = await self.download_tile(tile_bbox(key))
                record=await self.persist_tile(key,record)
                attempted = record.get('source') != 'pbf'
                records[key] = record
                map_downloaded = True
                if exploratory:joint_exploration+=1
                next_missing = None
            except ValueError as exc:
                reason = str(exc)
                self.log('TILE EXPAND deferred key=%r reason=%s', key, exc)
                break
            finally:
                self._restrict_overpass=False
        # A blocked/area-limited map must not starve traffic indefinitely.
        # Do not spend traffic quota between ordinary one-tile map steps.
        if (result is not None and result.get('traffic_reason')=='osm_first'
                and (exhausted or (not map_downloaded and self.http_blocked(time.time())))):
            self.log('TRAFFIC scheduler: map blocked, improving provisional route')
            self._traffic_map_first=False
            self._map_priority_result=None
            result,checked=await self.run_solver(points,candidates)
        # The final iteration is evaluation-only. The graph and tile metadata
        # describe the same downloaded snapshot; partial seeds remain on disk.
        active = self.coverage()
        requested = set(records) | seeds
        traffic_deferred=bool((result or {}).get('traffic_map_deferred') or (result is None and getattr(self,'_traffic_meta',{}).get('traffic_map_deferred')))
        if next_missing is not None and not traffic_deferred and not (result and (result.get('within_tolerance') or result.get('traffic_geographic_sealed') or result.get('multimodal_search_satisfied') or result.get('multimodal_map_deferred'))):
            requested.add(next_missing)
        # Reuse the actual area-filtered, ranked candidates from the final
        # evaluated snapshot. Maintenance after certification is not expansion.
        next_candidate = (eligible[0] if eligible and not exhausted and not traffic_deferred
                          and not (result and (result['within_tolerance'] or result.get('traffic_geographic_sealed') or result.get('multimodal_search_satisfied') or result.get('multimodal_map_deferred'))) else None)
        self.tile_progress = {
            'tiles_required': len(requested), 'tiles_cached': len(records),
            'tiles_missing': len(requested - records.keys()),
            'tiles_missing_start': len(seeds - records.keys()),
            'tiles_expired': sum(self.tile_expired(r,time.time()) for r in records.values()),
            'search_frontier_tiles': len(candidates),
            'joint_frontier_low_priority_tiles':joint_low_priority,
            'joint_frontier_exploratory_tiles_added':joint_exploration,
            'joint_frontier_exploration_deferred':joint_exploration_deferred,
            'joint_map_budget_deferred':joint_map_budget_deferred,
            'search_area_km2': round(active.area, 3) if active else None,
            'search_area_limit_km2': round(limit, 3),
            'search_online_area_limit_km2':round(online_limit,3),
            'search_next_lower_seconds': min((c.lower_cost for c in candidates), default=None),
            'search_next_relevant_lower_seconds': next_candidate.lower_cost if next_candidate else None,
            'fixed_unreachable_sources': physical_unreachable(self._fixed_progress.get('unreachable', ()), members),
            'snap_failed_sources': physical_unreachable((failed_index,), members) if failed_index is not None else [],
            'snap_failure_reason': snap_failure_reason,
            'search_pending': not exhausted and not traffic_deferred and bool(result is None or not (result.get('within_tolerance') or result.get('traffic_geographic_sealed') or result.get('multimodal_search_satisfied') or result.get('multimodal_map_deferred')) or any(self.tile_expired(r,time.time()) for r in records.values()) or self.repair_pending()),
            'search_exhausted': exhausted,
            'search_strategy': 'local_batch_corridor' if local_batches else ('graph_ranked_frontier' if used_graph_priority else 'ellipse_frontier_best_first'),
            'local_search_batches':local_batches,'local_search_tiles_added':local_tiles_added,
            'search_evaluations':evaluations,
            **{k:round(v,3) if isinstance(v,float) else v for k,v in (getattr(self,'_search_perf',None) or {}).items()},
        }
        # Local ledger work is independent of the tile/HTTP budget.
        # Preserve geographic exhaustion separately from recovery progress.
        local_recovery=bool(self._fixed_progress.get('multimodal_recovery_local_pending'))
        local_refinement=bool(self._fixed_progress.get('multimodal_refinement_local_pending'))
        if local_recovery or local_refinement:self.tile_progress['search_pending']=True
        self.tile_progress.update(
            multimodal_recovery_local_pending=local_recovery,
            multimodal_refinement_local_pending=local_refinement,
            walking_snap_network_pending=bool(self._fixed_progress.get('walking_snap_network_pending')),
            gps_snap_network_pending=bool(self._fixed_progress.get('gps_snap_network_pending')),
            walking_snap_recovered=bool(result and (result.get('walking_snap_recovered') or result.get('snap_strategy')=='alternative_local')))
        if 'car' in self.active_modes():
            self.tile_progress.update(car_snap_search_stage=self._fixed_progress.get('recovery_stage'),
                car_snap_search_radii_m=list(self._fixed_progress.get('snap_m',())),
                car_snap_search_candidate_counts=self._fixed_progress.get('snap_candidate_counts',[]),
                car_snap_search_target_counts=self._fixed_progress.get('snap_target_candidate_counts',[]),
                car_snap_search_reached_states=self._fixed_progress.get('reachable_states',[]))
        recovery = self._snap_recovery
        if recovery is not None and recovery.isolated:
            # Metadata is in physical tracker order, including failed routes.
            original_offsets = sorted((p, recovery.original[i][2])
                                      for i,group in enumerate(members) for p in group)
            self.tile_progress.update(snap_isolated_sources=physical_unreachable(recovery.isolated, members),
                                      snap_recovery_exhausted=recovery.exhausted,
                                      snap_original_m=[offset for _,offset in original_offsets],
                                      snap_strategy="alternative_local_unresolved")
            if recovery.choices is not None and result is not None:
                changed = tuple(i for i,(a,b) in enumerate(zip(recovery.original,recovery.choices)) if a != b)
                self.tile_progress.update(snap_strategy="alternative_local",
                    snap_recovery_sources=physical_unreachable(changed, members))
        self._snap_recovery = None
        cache_limit=self.settings.get('cache_max_mib',0)*MIB
        if cache_limit:
            protected=set(records)|seeds|(set(active.keys) if active else set())
            removed=await self._executor_job(self.tile_disk.prune,cache_limit,protected)
            if removed: self.log('TILE EVICT removed=%d limit_bytes=%d',removed,cache_limit)
        self.tile_stats = await self._executor_job(self.tile_disk.stats)
        if result is not None and result.get('within_tolerance') and not self.map_conflicting():
            self.remember_mode_window(active.keys)
            self.trim_build_state()
        await self.save_active()
        self.log('MAP done elapsed=%.3fs evaluations=%d batches=%d local_tiles=%d cached=%d missing=%d pending=%s gap_s=%s reason=%r',
                 time.monotonic()-search_started,evaluations,local_batches,local_tiles_added,len(records),
                 self.tile_progress['tiles_missing'],self.tile_progress['search_pending'],
                 (result or {}).get('optimality_gap_seconds'),reason)
        self.detail('MAP diagnostics=%r',self.tile_progress)
        return result, checked, reason

    def trim_build_state(self):
        # Keep exact incremental comparisons on normal maps; cap retained
        # reference-index memory on exceptional large certified maps. The
        # routing graph, arc indexes and certificate are not discarded.
        builder=getattr(self,'_merge_builder',None)
        # Live traffic can enlarge a previously certified car map. Keep
        # incremental state on moderately large car maps, with hard caps.
        keep=getattr(self,'_graph_kind',None)=='car' and len(self.graph.edges)<=250_000
        builder_limit=650_000 if keep else 250_000
        if builder is not None and (len(builder.elements)>builder_limit or len(self.graph.edges)>(250_000 if keep else 150_000)):
            self._merge_builder=None
        cached=getattr(self,'_profiles_cache',None)
        state=getattr(self.graph,'_osm_build_state',None)
        if state is None and cached and cached[0] is self.graph:
            state=getattr(cached[1]['car'],'_osm_build_state',None)
        if state is None or len(state[0])+len(state[1])<=(1_000_000 if keep else 500_000): return
        self.graph._osm_build_state=None
        if cached and cached[0] is self.graph:
            cached[1]['car']._osm_build_state=None
        self.log('GRAPH large certified snapshot: released raw comparison indexes')

    @logged_phase("tile_save")
    async def persist_tile(self,key,record):
        cached=getattr(self,'_cached_tile_return',None)
        self._cached_tile_return=None
        if cached and cached[0]==key and cached[1] is record and cached[2]==getattr(self,'_http_generation',0):
            return record  # exact disk record just read; do not recompress/fsync
        if getattr(self,'_http_persisted',None)==(key,record['timestamp'],getattr(self,'_http_generation',0)):
            return record  # already committed by the background HTTP worker
        try:
            stored=await self._executor_job(self.tile_disk.write,key,record)
            self.detail('TILE SAVE key=%r permanent compressed cache',key)
            if record.get('source')=='pbf':
                self.recent_http_errors().pop(key,None)
            return stored if stored is not None else record
        except OSError as exc:
            _LOGGER.warning('Unable to persist tile %r (%s)',key,type(exc).__name__)
            raise ValueError(f'Cannot persist tile {key}') from None

    async def local_retry_possible(self,points,provider):
        """Local coverage is a property of cells, not the provider status.

        Include warm-start frontier and existing cells (maintenance), not
        just seeds: border searches must still be allowed to expand locally.
        A provider without coverage inspection retains conservative behavior.
        """
        covers=getattr(provider,'covers',None)
        if covers is None: return True
        seeds={point_tile(p) for p in points}
        coverage=self.coverage()
        keys=set(seeds)
        if coverage and can_reuse_tiles(coverage,seeds):
            keys.update(coverage.keys)
            keys.update(side.neighbor for side in coverage.frontier if side.neighbor is not None)
        boxes=[tile_bbox(k) for k in sorted(keys)]
        return await self._executor_job(lambda: any(covers(b) for b in boxes))

    def recent_conflict_attempts(self, now):
        """Retain cooldowns across regions, but discard expired entries."""
        attempts = self.conflict_attempts
        for key in tuple(attempts):
            if now - attempts[key] > CONFLICT_RETRY_SECONDS:
                del attempts[key]
        return attempts

    def repair_pending(self, now=None):
        """A known conflict is work only when its repair cooldown has elapsed."""
        now = time.time() if now is None else now
        attempts = self.recent_conflict_attempts(now)
        return bool(self.cache and any(
            now - attempts.get(tuple(k), 0) > CONFLICT_RETRY_SECONDS
            for attr in self.conflict_fields()
            for k in self.cache.get(attr, [])))

    def budget_remaining(self, now):
        """Same rolling limits for HTTP, diagnostics and calculation reuse."""
        requests = self.settings.get('daily_requests', DEFAULTS['daily_requests'])
        used = sum(now - t < BUDGET_WINDOW_SECONDS for t in getattr(self, 'fetch_times', []))
        capacity = self.settings.get('daily_mib', DEFAULTS['daily_mib']) * MIB
        downloaded = sum(size for t, size in getattr(self, 'downloads', []) if now - t < BUDGET_WINDOW_SECONDS)
        return max(0, requests - used), max(0, capacity - downloaded)

    def http_blockers(self, now):
        """Absolute release times for all active rolling-budget constraints.

        All constraints must clear. Byte headroom permits an attempt, but
        the unknown size of the next tile may still exceed that headroom.
        """
        blockers = {}
        limit = self.settings.get('daily_requests', DEFAULTS['daily_requests'])
        times = sorted(t for t in getattr(self, 'fetch_times', [])
                       if now - t < BUDGET_WINDOW_SECONDS)
        if len(times) >= limit:
            blockers['request_budget'] = times[len(times) - limit] + BUDGET_WINDOW_SECONDS
        capacity = self.settings.get('daily_mib', DEFAULTS['daily_mib']) * MIB
        downloads = sorted((t, size) for t, size in getattr(self, 'downloads', [])
                           if now - t < BUDGET_WINDOW_SECONDS)
        used = sum(size for _, size in downloads)
        if used >= capacity:
            for t, size in downloads:
                used -= size
                if used < capacity:
                    blockers['download_budget'] = t + BUDGET_WINDOW_SECONDS
                    break
        if self.next_fetch > now:
            blockers['cooldown'] = self.next_fetch
        return blockers

    def http_blocked(self, now):
        requests, remaining = self.budget_remaining(now)
        return now < self.next_fetch or requests <= 0 or remaining <= 0

    def map_metadata(self):
        now=time.time()
        requests, remaining = self.budget_remaining(now)
        blockers = self.http_blockers(now) if requests <= 0 or remaining <= 0 or self.next_fetch > now else {}
        reason = max(blockers, key=blockers.get) if blockers else None
        sources=list(getattr(self,'active_records',{}).values())
        provider=getattr(self,'pbf_provider',None)
        budget={'osm_pbf_status':getattr(provider,'status','not_checked') if provider is not None or getattr(self,'_pbf_provider_pending',False) else 'disabled',
                'overpass_download_pending':self.http_in_flight(),
                'osm_pbf_tiles':sum(r.get('source')=='pbf' for r in sources),
                'osm_overpass_tiles':sum(r.get('source')!='pbf' for r in sources),
                'overpass_budget_limit_requests':self.settings.get('daily_requests', DEFAULTS['daily_requests']),
                'overpass_budget_limit_bytes':self.settings.get('daily_mib', DEFAULTS['daily_mib'])*MIB,
                'overpass_budget_remaining_requests':requests,
                'overpass_budget_remaining_bytes':remaining,
                'fetch_failures':getattr(self,'fetch_failures',0),
                'overpass_next_fetch_at':datetime.fromtimestamp(blockers[reason],timezone.utc).isoformat() if reason else None,
                'overpass_block_reason':reason, 'overpass_block_reasons':list(blockers)}
        if not getattr(self, 'bookkeeping_loaded', True):
            budget = {key: value if key.startswith('osm_') or key=='overpass_download_pending' else None for key,value in budget.items()}
        if not self.cache:
            return {**self.tile_progress, **self.tile_stats, **budget, 'map_cache_expired': None}
        age=round(max(0.,now-self.cache['timestamp'])/3600,0)
        return {'map_fetched_at':datetime.fromtimestamp(self.cache['timestamp'],timezone.utc).isoformat(),**budget,'cache_age_hours':age,'map_age_hours':age,'map_cache_expired':self.map_expired(now),**source_metadata({'osm3s':self.cache.get('osm3s',{})},now,self.settings['cache_days']),**{k:self.cache[k] for k in ('tile_count','tile_conflicts','tile_missing_refs','tile_car_conflicts','tile_car_missing_refs','tile_duplicates','tile_snapshot_mixed','osm_data_newest_timestamp') if k in self.cache},**self.tile_progress,**self.tile_stats}

    def log_source_age(self):
        meta=self.map_metadata()
        self.detail('OSM DATA freshness: %r', {k:v for k,v in meta.items() if not k.startswith('tile_cache_')})
        if meta.get('osm_data_status') != 'fresh':
            _LOGGER.warning('OSM database timestamp is %s: %s (age hours=%s); cached routes may be outdated',meta.get('osm_data_status'),meta.get('osm_data_timestamp'),meta.get('osm_data_age_hours'))

    def format_result(self, result, points, status, reason=None):
        data = {'status':status, 'reason':reason, 'trackers':self.trackers, **self.speed_metadata()}
        data.update(self.map_metadata())
        data.update(self.gps_metadata())
        details = self.boundary_details or {}
        profiles=getattr(self,'_profiles_cache',None)
        if 'car' in self.physical_modes():
            data['car_model']='osm_static_estimate'
            if profiles and profiles[0] is self.graph:
                data['car_unsupported_restrictions']=profiles[1]['car'].unsupported
        if 'graph_skip_reason' in details or 'graph_checked' in details:
            data.update(boundary_method='geometric_and_graph' if details.get('graph_checked') else 'geometric',
                        boundary_graph_checked=details.get('graph_checked', False),
                        boundary_graph_skip_reason=details.get('graph_skip_reason'),
                        boundary_graph_nodes=details.get('graph_nodes'),
                        boundary_sealed_walking_domains=details.get('graph_sealed_walking_domains',0),
                        boundary_fixed_pair_checks=details.get('graph_fixed_pair_checks',0),
                        boundary_graph_lower_seconds=details.get('graph_lower_seconds'),
                        boundary_graph_source_lower_seconds=details.get('graph_source_bounds'),
                        boundary_graph_snap_radius_covered=details.get('graph_snap_radius_covered'),
                        boundary_geometric_lower_seconds=details.get('geometric_escape_lower_seconds'),
                        boundary_graph_infinite=details.get('graph_lower_seconds') == inf,
                        boundary_graph_decisive=details.get('graph_decisive', False),
                        boundary_graph_avoids_expansion=details.get('graph_avoids_expansion', False),
                        boundary_graph_no_route=details.get('graph_no_route', False))
        if result is not None:
            data.update(result)
            # Search progress already carries physical-order diagnostics;
            # the solver carries effective-source order. Convert only the
            # solver's own value, never expand progress a second time.
            if result.get('snap_original_m') is not None:
                context = getattr(self, '_routing_context', None)
                data['snap_original_m'] = (context[0].expand(result['snap_original_m'])
                                           if context else list(result['snap_original_m']))
            data['minutes'] = round(result['travel_seconds']/60, 2)
            data['individual_minutes'] = [round(t/60, 2) for t in result['individual_seconds']]
            data['bbox'] = self.cache['bbox']
            details=self.boundary_details or {}
            checked=details.get('checked',False)
            data['boundary_checked'] = checked
            data['boundary_escape_lower_seconds'] = details.get('escape_lower_seconds')
            data['snap_covered'] = details.get('snap_covered', False)
            if data['snap_covered'] and 'fixed_individual_lower_seconds' in details:
                # Effective-source order, as in routing_groups. Noncritical
                # routes need not be individually certified for minimax.
                data['fixed_individual_lower_seconds'] = list(details['fixed_individual_lower_seconds'])
            if 'snap_clearance_m' in details:
                data['snap_clearance_m'] = details['snap_clearance_m']
            upper=result['travel_seconds']
            lower=result['lower_bound_seconds']
            data['upper_bound_seconds']=upper
            preserve_proof_publication(data,result)
            data['optimization_tolerance_seconds']=self.settings['optimization_tolerance']
            data['bound_scope']='osm_merged_tile_model' if self.cache.get('tile_snapshot_mixed') else 'osm_snapshot_model'
            self.detail('BOUNDS lower_s=%s upper_s=%s gap_s=%s tolerance_s=%s held=%s certified=%s',data.get('lower_bound_seconds'),data.get('upper_bound_seconds'),data.get('optimality_gap_seconds'),data['optimization_tolerance_seconds'],result['held_previous_point'],checked)
        return data

    def queue_prepared_snapshot(self,data):
        """Best-effort background persistence, never blocks route publication."""
        disk=getattr(self,'prepared_disk',None)
        if (disk is None or data.get('calculation_mode') not in ('network','grouped_network')
                or data.get('search_pending')
                or not (data.get('within_tolerance') or (any(self.physical_traffic()) and data.get('route_available')))
                or data.get('gps_snapshot_superseded') or self.graph is None
                or self.map_conflicting() or not self.active_records):
            return
        task=getattr(self,'_prepared_task',None)
        if task is not None and not task.done(): return
        kind='car' if self.car_only_graph() else 'mixed' if 'car' in self.physical_modes() else 'walking'
        graph=self.graph
        cached=getattr(self,'_profiles_cache',None)
        profiles=cached[1] if cached and cached[0] is self.graph else None
        if kind!='walking' and not profiles: return
        if kind=='car': graph=profiles['car'].graph
        total_edges=len(graph.edges)+(len(profiles['car'].graph.edges) if kind=='mixed' else 0)
        if not 5000<=total_edges<=500_000: return
        now=time.monotonic()
        # Defer the optional write until the graph has remained active for a
        # normal refresh interval. A quick mode switch should not compete
        # with compression of the previous graph.
        stable=getattr(self,'_prepared_stable',None)
        if stable is None or stable[0]() is not graph or stable[1]!=kind:
            self._prepared_stable=(weakref_ref(graph),kind,now)
            return
        if now-stable[2]<15.: return
        previous=getattr(self,'_prepared_last',{}).get(kind)
        if previous and ((previous[0]() is graph and len(previous)>2 and previous[2]) or now-previous[1]<300.): return
        records=dict(self.active_records);generation=disk.generation
        metadata=dict(getattr(self,'cache',None) or {}) or None
        async def save():
            ok=await self._executor_job(disk.save,records,kind,graph,profiles,generation,metadata)
            if disk.generation==generation:
                self._prepared_last[kind]=(weakref_ref(graph),now,ok)
            self.log('GRAPH prepared disk snapshot kind=%s saved=%s',kind,ok)
        schedule=getattr(self.config_entry,'async_create_background_task',None)
        if schedule is None: return
        coroutine=save()
        try:
            self._prepared_task=schedule(self.hass,coroutine,'Save prepared routing snapshot')
        except (RuntimeError,AttributeError):
            coroutine.close()
            return
        if not hasattr(self,'_prepared_last'): self._prepared_last={}
        self._prepared_last[kind]=(weakref_ref(graph),now,False)

    async def force_recalculate(self):
        """Ignore movement reuse, but never bypass network cooldown/budget."""
        async with self._maintenance_lock:
            self.last_points=None
            self.last_accuracy=None
            self._mode_result_memo={}
            self._mode_snapshots={}
            self._schedule_snapshot=None
        await self.async_request_refresh()

    async def clear_cached_maps(self):
        """Explicit user action; preserve the request budget across clearing."""
        async with self._maintenance_lock:
            self._http_generation=getattr(self,'_http_generation',0)+1
            disk=getattr(self,'prepared_disk',None)
            if disk is not None:
                await self._executor_job(disk.clear)
                self._prepared_last={}
                self._prepared_stable=None
            clear_for=getattr(self.tile_disk,"clear_for",None)
            if clear_for is not None:
                await self._executor_job(clear_for,self._tile_owner)
            else:
                await self._executor_job(self.tile_disk.clear)
            try:
                await self.store.async_remove()
            finally:
                self.cache=self.graph=self._coverage=None
                self._open_node_index=None
                self._profiles_cache=None
                self._traffic_matcher=None
                self._traffic_expiry=None
                self.active_records={}
                self._merge_builder=None
                self._walking_search_memo={}
                self._saved_active_index=None
                self._mode_windows={}
                self._saved_mode_windows={}
                self._mode_result_memo={}
                self._mode_snapshots={}
                self._reset_position_caches()
                self._local_recovery_memo=None
                self._cached_tile_return=None
                self.conflict_attempts={}
                self._http_errors={}
                self.uncertainty_key=self.uncertainty_result=None
                self.last_points=self.last_accuracy=self.last_result=None
                self._schedule_snapshot=None
                self.tile_progress={}
                self._routing_context=None
                self._local_window_anchor=self._local_window_peak_span=None
                self._fixed_progress={}
                self._snap_recovery=None
                self.boundary_details=None
                self.tile_stats=await self._executor_job(self.tile_disk.stats)
        await self.async_request_refresh()

    async def _async_update_data(self):
        async with self._maintenance_lock:
            if getattr(self,'_sources_stopped',False):
                raise asyncio.CancelledError
            from .slots import pending_slot_data
            controller=getattr(self,'slot_configuration',None)
            if controller is not None and hasattr(controller,'apply_ready'):controller.apply_ready()
            pending=pending_slot_data(self)
            if pending is not None:return pending
            self.apply_source_settings()
            self._search_cancel=Event()
            # Freeze the modes for every awaited step of this calculation.
            self._mode_snapshot = self.requested_modes()
            self._mode_generation_snapshot = getattr(self, "_mode_generation", 0)
            self._traffic_snapshot = self.requested_traffic()
            self._mixed_routing_snapshot=self.requested_mixed_routing()
            self._traffic_run = None
            if getattr(self,"traffic_client",None):
                if any(self._traffic_snapshot):
                    self._traffic_run=Run.for_refresh(self.traffic_client,self.settings)
                else: self.traffic_client.purge()
            if ((getattr(self, 'data', None) or {}).get('mode_change_pending') or
                    tuple((self.last_result or {}).get('travel_modes', ())) != self._mode_snapshot or
                    tuple((self.last_result or {}).get('traffic_enabled', (False,)*len(self._mode_snapshot))) != self._traffic_snapshot or
                    tuple((self.last_result or {}).get('mixed_routing_enabled',(False,)*len(self._mode_snapshot)))!=self._mixed_routing_snapshot):
                self.last_points = self.last_accuracy = None
                self._schedule_snapshot = None
                self.uncertainty_key = self.uncertainty_result = None
                self._layered_uncertainty_checkpoint=None
            try:
                result=await self._refresh_locked()
                return pending_slot_data(self) or result
            finally:
                self._mode_snapshot = None
                self._mode_generation_snapshot = None
                self._traffic_snapshot = None
                self._mixed_routing_snapshot=None
                # The sensitivity context holds references to pinned
                # traffic entries only until this refresh completes.
                ctx=getattr(self,'_layered_uncertainty_context',None)
                if ctx is not None and ctx[-2] is not None:self._layered_uncertainty_context=None
                self._traffic_run = None
                self._search_cancel.set()
                self._search_cancel = None

    def search_cancel_probe(self):
        cancel=getattr(self,'_search_cancel',None)
        return cancel.is_set if cancel is not None else None

    async def _refresh_locked(self):
        self.run_number += 1
        start = time.monotonic()
        token=RUN_CONTEXT.set((getattr(self,'entry_tag','meetup'),self.run_number))
        directories=getattr(self,'_slow_log_dirs',())
        capture=SlowRefreshCapture(getattr(self,'entry_tag','meetup'),self.run_number,VERSION,started=start,
                    secrets=(self.settings.get('traffic_api_key'),)) if directories else None
        capture_token=CAPTURE.set(capture)
        outcome='ok'
        def checkpoint(now):
            if capture is None:return
            payload=capture.checkpoint(now-start)
            if payload is None:return
            # The normal refresh continues while the single checkpoint is
            # saved in the executor. A completed log always wins any race.
            try:
                job=asyncio.ensure_future(self.hass.async_add_executor_job(save_slow_refresh,capture,payload,directories,False))
                def done(task):
                    if not task.cancelled():task.exception()
                job.add_done_callback(done)
            except Exception:
                pass  # final save retries; do not interrupt the watchdog
        self._refresh_trace=RefreshTrace(self,on_heartbeat=checkpoint) if debug_enabled(_LOGGER) else None
        self.detail('BEGIN refresh version=%s',VERSION)
        try:
            raw = await self._calculate_checked()
            if (getattr(self, '_mode_snapshot', None) is not None and
                    (self._mode_snapshot != self.requested_modes() or self._traffic_snapshot != self.requested_traffic()
                     or getattr(self, "_mode_generation_snapshot", None) != getattr(self, "_mode_generation", 0))):
                # The pending mode change will run another refresh. Never
                # publish a route calculated using a superseded mode.
                self._mode_snapshot = None
                self._traffic_snapshot = None
                self.invalidate_snapshot('initializing', 'Travel mode changed; recalculating')
                self._schedule_snapshot = None
                outcome='superseded'
                self.log('END refresh superseded elapsed=%.3fs reason=mode_changed',time.monotonic()-start)
                return self.pending_mode_data()
            if any(self.physical_traffic()) and getattr(self,'_traffic_expiry',None) is not None and self._traffic_expiry<=self.traffic_clock() and raw.get('car_model')=='osm_traffic_estimate':
                # The completed frozen model stays usable. This is only a
                # freshness diagnostic, never a failure or a solver blocker.
                run=getattr(self,'_traffic_run',None)
                now=self.traffic_clock()
                count=max(1,sum(t<=now for t in getattr(run,'used_expiries',())))
                meta=dict(traffic_refresh_due=True,traffic_tiles_past_ttl=count)
                raw={**raw,**meta}
                if self.last_result is not None: self.last_result.update(meta)
                self.detail('TRAFFIC completed pinned search; newer data due on next refresh')
            # Use the last calculated (not jittering live) source positions.
            snapshot = (tuple(map(tuple, self.last_points or ())), raw.get('latitude'),
                        raw.get('longitude'), tuple(tuple(g) for g in raw.get('routing_groups', ())), tuple(raw.get('travel_modes',())))
            data = add_schedule(raw, datetime.now(timezone.utc),
                                getattr(self, '_schedule_snapshot', None), snapshot=snapshot)
            self._schedule_snapshot = ({'individual_seconds': tuple(data['individual_seconds']),
                'speeds_kmh': tuple(data['speeds_kmh']), 'snapshot': snapshot,
                'schedule_reference_timestamp': data['schedule_reference_timestamp']}
                if 'schedule_reference_timestamp' in data else None)
            data = publication_data(data)
            self.queue_prepared_snapshot(data)
            elapsed=time.monotonic()-start
            if debug_enabled(_LOGGER):
                summary=refresh_summary_due(getattr(self,'_last_log_summary',None),data,elapsed,time.monotonic())
                if summary is not None:
                    self._last_log_summary=summary
                    self.log('END refresh elapsed=%.3fs status=%s mode=%s travel_s=%s gap_s=%s certified=%s traffic=%s traffic_reason=%s pending=%s gps=%s gps_missing=%s gps_stale=%s uncertainty=%s reason=%r',
                             elapsed,data.get('status'),data.get('calculation_mode'),data.get('travel_seconds'),
                             data.get('optimality_gap_seconds'),data.get('within_tolerance'),data.get('traffic_status'),
                             data.get('traffic_reason'),data.get('search_pending'),data.get('position_quality'),
                             data.get('gps_missing_sources'),data.get('gps_stale_sources'),data.get('uncertainty_status'),data.get('reason'))
            self.detail('RESULT data=%r', {k:v for k,v in data.items() if k!='route_geometry'})
            return data
        except asyncio.CancelledError:
            outcome='cancelled'
            self.log('END refresh cancelled after %.3fs', time.monotonic()-start)
            raise
        except Exception as exc:
            outcome=type(exc).__name__
            from traceback import format_exc
            capture_message(_LOGGER.name,'Unexpected refresh failure: %s',format_exc(),level='ERROR')
            _LOGGER.exception('[%s run=%04d] Unexpected refresh failure after %.3fs',getattr(self,'entry_tag','meetup'),self.run_number,time.monotonic()-start)
            raise
        finally:
            if self._refresh_trace is not None: self._refresh_trace.close()
            self._refresh_trace=None
            elapsed=time.monotonic()-start
            payload=capture.close(elapsed,outcome) if capture is not None else None
            CAPTURE.reset(capture_token)
            RUN_CONTEXT.reset(token)
            if payload is not None:
                try:
                    path=await self.hass.async_add_executor_job(save_slow_refresh,capture,payload,directories)
                    _LOGGER.info('Slow MeetUp refresh (%.3fs) saved to %s',elapsed,path)
                except Exception as exc:
                    # No logging failure may invalidate a successful route.
                    _LOGGER.warning('Could not save slow MeetUp refresh log (%s)',type(exc).__name__)

    def invalidate_snapshot(self, status, reason):
        """Discard a superseded plan, retaining durable maps and HTTP budget."""
        self.last_points = self.last_accuracy = self.last_result = None
        self.uncertainty_key = self.uncertainty_result = None
        self._layered_uncertainty_checkpoint=None
        self.reset_search_progress()
        return {**self.format_result(None, None, status, reason),
                'osm_data_status': 'not_required'}

    def snapshot_changed(self, data, points, accuracy):
        original, original_accuracy = self._refresh_input
        if (len(points) != len(original) or tuple(accuracy) != original_accuracy):
            return True
        if tuple(points) == original:
            return False  # the first calculation already checked this exact snapshot
        # Include the actual last calculated positions when reusing a result.
        for baseline in (original, self.last_points):
            if baseline is not None and not self.source_positions_unchanged(points,baseline):
                return True
        speeds = self.model_speeds()
        _, groups = self.make_groups(points, accuracy, speeds)
        if groups is None:
            return data.get('status') != 'stationary_conflict'
        if data.get('status') == 'stationary_conflict':
            return True
        members = data.get('routing_groups')
        if members is not None and groups.metadata()['routing_groups'] != members:
            return True
        if groups.mode != 'co_located':
            try:
                validate_points(groups.points)
            except ValueError:
                return data.get('osm_data_status') != 'not_required'
            return data.get('osm_data_status') == 'not_required'
        return False

    async def _calculate_checked(self):
        """Revalidate GPS after awaited work; at most one cache-only retry."""
        self._uncertainty_elapsed = 0.
        published_previous = self.last_result
        try:
            for attempt in range(2):
                self._refresh_input = None
                self._consumed_http_notices={}
                self._recheck_cache_only = bool(attempt)
                try:
                    data = await self._calculate()
                except SearchSuperseded:
                    self.restore_http_notices()
                    return self.pending_mode_data()
                generation=getattr(self,'_mode_generation_snapshot',None)
                if generation is not None and generation!=getattr(self,'_mode_generation',0):
                    self.restore_http_notices()
                    return data  # _refresh_locked discards the obsolete mode result
                if self._refresh_input is None:
                    return {**data, 'position_quality': 'unknown'}
                # Save metadata before positions() replaces the GPS sample.
                calculated_gps = self.gps_metadata()
                calculated_accuracy = tuple(self.last_accuracy if self.last_accuracy is not None
                                            else self._refresh_input[1])
                try:
                    self._quiet_gps_read = True
                    points = self.positions()
                except ValueError as exc:
                    self.restore_http_notices()
                    self.log('GPS invalid at publication: %s', exc)
                    return {**self.invalidate_snapshot('waiting_for_gps', str(exc)),
                            **self.gps_readiness(), 'position_quality': 'unknown'}
                finally:
                    self._quiet_gps_read = False
                # For a large graph or an alternate snap the sensitivity
                # calculation is intentionally unavailable. An accuracy-only
                # update with unchanged grouping does not change nominal
                # routing; check the same movement/group guards, then update
                # the accuracy metadata without another whole map search.
                original,old_accuracy=self._refresh_input
                if (getattr(self,'_pbf_ready',False) and tuple(self.gps_accuracy)!=old_accuracy
                        and data.get('uncertainty_status') in ('graph_too_large','alternative_snap')
                        and data.get('calculation_mode') in ('network','grouped_network')
                        and not any(self.physical_traffic()) and all(m=='walking' for m in self.physical_modes())
                        and data.get('individual_seconds') is not None):
                    self._refresh_input=(original,tuple(self.gps_accuracy))
                    _,new_groups=self.make_groups(points,self.gps_accuracy,self.model_speeds())
                    if (new_groups is not None and new_groups.mode==data['calculation_mode']
                            and new_groups.metadata()['routing_groups']==data.get('routing_groups')
                            and not self.snapshot_changed(data,points,self.gps_accuracy)):
                        data.update(input_gps_accuracy_m=list(self.gps_accuracy),effective_gps_accuracy_m=list(new_groups.accuracy))
                        self.last_accuracy=list(self.gps_accuracy)
                        self.log('GPS accuracy updated without nominal routing retry')
                    else:
                        self._refresh_input=(original,old_accuracy)
                if not self.snapshot_changed(data, points, self.gps_accuracy):
                    quality = position_quality(self.gps_accuracy)
                    meta = {**self.gps_metadata(), 'position_quality': quality, 'gps_snapshot_superseded': False}
                    # Do not lose the fresh timestamps on the next reuse.
                    if self.last_result is data:
                        self.last_result.update(meta)
                    if (data.get('calculation_mode') in ('network','grouped_network') and data.get('within_tolerance')
                            and tuple(map(tuple,points))==tuple(map(tuple,self.last_points or ()))
                            and tuple(self.gps_accuracy)==tuple(self.last_accuracy or ())
                            and getattr(self,'_mode_generation_snapshot',None)==getattr(self,'_mode_generation',None)):
                        # Store only a result whose exact source snapshot was rechecked.
                        _,memo_groups=self.make_groups(points,self.gps_accuracy,self.model_speeds())
                        if memo_groups is not None:
                            self.remember_static_mode_result(self.static_mode_key(points,self.gps_accuracy,memo_groups),data)
                    if data.get('car_start_snap') and data.get('individual_seconds') is not None:
                        self._car_snap_history=(tuple(self.trackers),tuple(self.physical_modes()),tuple(data['car_start_snap']),tuple(data.get('car_target_snap',())))
                    return {**data, **meta}
                self.detail('GPS recheck changed: points=%r accuracy=%r', points, self.gps_accuracy)
                fixed_changed=any(self.source_is_zone(i) and tuple(a)!=tuple(b)
                                  for i,(a,b) in enumerate(zip(points,original)))
                if attempt and not fixed_changed and plan_inputs(data) is not None:
                    # A bounded retry is still useful while trackers move.
                    # Preserve its actual baseline, grouping and certificate;
                    # never claim that the latest (unrouted) GPS fix was used.
                    quality = position_quality(calculated_accuracy)
                    meta = {**calculated_gps, 'position_quality': quality, 'gps_snapshot_superseded': True}
                    self.last_result = {**data, **meta}
                    self.log('GPS snapshot changed again; publishing last valid route and retrying next refresh')
                    return self.last_result
                self.restore_http_notices()
                self.log('GPS snapshot changed during calculation; %s', 'cache-only retry' if not attempt else 'no valid retry route')
                self.last_points = self.last_accuracy = None
                # An unpublished, superseded plan must not become the next
                # preferred point or the source of grouping hysteresis.
                self.last_result = published_previous
            return {**self.invalidate_snapshot('not_available', 'GPS changed during both calculation attempts; retrying next refresh'),
                    'position_quality': 'unknown'}
        finally:
            self._refresh_input = None
            self._consumed_http_notices=None
            self._recheck_cache_only = False
            self._uncertainty_elapsed = 0.

    async def check_boundary(self, points, result, candidates=None, *, graph_bounds=None):
        self.boundary_details = None
        coverage = self.coverage()
        if coverage is None:
            raise ValueError('No active tile coverage')
        speeds = self.routing_speeds(points)
        if candidates is None:
            candidates = await self._executor_job(coverage.candidates, points, speeds)
        graph_bounds = graph_bounds or {'skip_reason': 'not_evaluated'}
        self._frontier_scores=graph_bounds.get('frontier_scores',{})
        graph_checked = 'source_bounds' in graph_bounds
        diagnostics = dict(graph_checked=graph_checked,
                           graph_skip_reason=graph_bounds.get('skip_reason'),
                           graph_nodes=graph_bounds.get('nodes'),
                           graph_fixed_pair_checks=graph_bounds.get('fixed_pair_checks',0),
                           graph_sealed_walking_domains=graph_bounds.get('sealed_walking_domains',0),
                           graph_lower_seconds=graph_bounds.get('lower_seconds'),
                           graph_source_bounds=graph_bounds.get('source_bounds'),
                           graph_snap_radius_covered=(all(d > r + SAFETY_M for d,r in zip(graph_bounds['snap_clearance_m'],graph_bounds.get('snap_domain_m',(self.settings['max_snap'],)*len(points)))) if graph_checked else None),
                           geometric_escape_lower_seconds=min((c.lower_cost for c in candidates), default=inf))
        if result is None:
            # Nearest-snap proof alone is insufficient for abandoning the
            # radius-based recovery policy. Require the entire snap domain.
            no_route = (not any(getattr(self,'_fixed_progress',{}).get(k) for k in ('walking_snap_network_pending','gps_snap_network_pending')) and graph_checked and diagnostics['graph_snap_radius_covered']
                        and (graph_bounds['lower_seconds'] == inf or graph_bounds.get('fixed_unreachable_sealed',False)))
            recovery = getattr(self, '_snap_recovery', None)
            decisive = no_route and not (recovery and recovery.exhausted)
            self.boundary_details = dict(diagnostics, graph_no_route=no_route,
                                         graph_decisive=decisive, graph_avoids_expansion=decisive)
            self.detail('BOUNDARY no feasible result: %r', self.boundary_details)
            return False
        geometric = await self._executor_job(partial(coverage.certificate, points, result, candidates, speeds=speeds))
        detail = geometric
        if graph_checked:
            detail = await self._executor_job(partial(coverage.certificate, points, result, candidates, speeds=speeds, graph_bounds=graph_bounds))
        # Detect both exact certification and tolerance-based early stopping.
        old = select_time_result(result, points, geometric, self.tolerance_seconds(), speeds)
        new = select_time_result(result, points, detail, self.tolerance_seconds(), speeds)
        avoids_expansion = graph_checked and new['within_tolerance'] and not old['within_tolerance']
        decisive = graph_checked and ((detail['checked'] and not geometric['checked']) or avoids_expansion)
        self.boundary_details = dict(detail, **diagnostics, graph_decisive=decisive,
                                     graph_avoids_expansion=avoids_expansion)
        self.detail('BOUNDARY %s: upper_s=%.3f details=%r', 'geometric_and_graph' if graph_checked else 'ellipse', result['travel_seconds'], self.boundary_details)
        return detail['checked']

    def requested_modes(self):
        count = person_count(self.settings)
        trackers=self.requested_trackers()
        return tuple('stationary' if i<len(trackers) and is_zone_source(trackers[i]) else 'car' if car else 'stationary' if stationary else 'walking'
                     for i,(car, stationary) in enumerate(zip(getattr(self, 'car_modes', [False]*count),
                                                getattr(self, 'stationary_modes', [False]*count))))

    def travel_mode_preference(self,index):
        if self.car_modes[index]:
            return 'taxi' if getattr(self,'mixed_routing_modes',[False]*len(self.car_modes))[index] else 'car'
        return 'stationary' if self.stationary_modes[index] else 'walking'

    @callback
    def set_travel_mode(self,index,mode,*,restore=False):
        """Atomically map a UI selection to the existing routing flags."""
        if mode not in ('stationary','walking','car','taxi'):
            raise ValueError('Invalid travel mode')
        if restore and index in self._explicit_modes:return
        if not restore:
            if self.requested_source_is_zone(index):return
            self._explicit_modes.add(index)
        if not hasattr(self,'mixed_routing_modes'):
            self.mixed_routing_modes=[False]*len(self.car_modes)
            self._mixed_routing_explicit=set()
        before=(self.requested_modes(),self.requested_mixed_routing())
        self.car_modes[index]=mode in ('car','taxi')
        self.stationary_modes[index]=mode=='stationary'
        self.mixed_routing_modes[index]=mode=='taxi'
        if before!=(self.requested_modes(),self.requested_mixed_routing()):
            self._mode_changed()

    def physical_modes(self):
        return getattr(self, '_mode_snapshot', None) or self.requested_modes()

    def model_speeds(self):
        # Car cap is a GLOBAL model bound, never the actual driving speed.
        return tuple(CAR_CAP_KMH if mode=='car' else 0. if mode=='stationary' else speed
                     for mode,speed in zip(self.physical_modes(),configured_speeds(self.settings)))

    def make_groups(self, points, accuracy, speeds):
        prior=self.previous_groups()
        exact=frozenset(i for i in range(len(points)) if self.source_is_zone(i))
        proximity=group_positions(points,accuracy,prior,identities=self.trackers,exact=exact)
        groups=anchor_groups(points,accuracy,proximity,speeds,prior,identities=self.trackers,exact=exact)
        # Different profiles cannot share a single effective routed start.
        # Retain the map-free all-together case and a common stationary anchor.
        if groups is not None and groups.mode!='co_located' and 'car' in self.physical_modes():
            members=[]; ps=[]; radii=[]
            for p,a,g in zip(groups.points,groups.accuracy,groups.members):
                if all(speeds[i]==0 for i in g):
                    members.append(g); ps.append(p); radii.append(a)
                else:
                    for i in g:
                        members.append((i,)); ps.append(tuple(points[i])); radii.append(accuracy[i])
            order=sorted(range(len(members)),key=lambda i:members[i][0])
            groups=Groups(tuple(ps[i] for i in order),tuple(radii[i] for i in order),tuple(members[i] for i in order),groups.diameter_m)
        return proximity,groups

    def active_modes(self):
        physical=self.physical_modes()
        context=getattr(self,'_routing_context',None)
        return tuple(physical[g[0]] for g in context[0].members) if context else physical

    def requested_mixed_routing(self):
        modes=self.requested_modes()
        return tuple(m=='car' and t for m,t in zip(modes,getattr(self,'mixed_routing_modes',[False]*len(modes))))

    def physical_mixed_routing(self):
        snapshot=getattr(self,'_mixed_routing_snapshot',None)
        return self.requested_mixed_routing() if snapshot is None else snapshot

    @callback
    def set_mixed_routing(self,index,enabled,*,restore=False):
        if not hasattr(self,'mixed_routing_modes'):
            self.mixed_routing_modes=[False]*len(self.requested_modes())
            self._mixed_routing_explicit=set()
        if restore and index in self._mixed_routing_explicit: return
        if not restore:
            if self.requested_modes()[index]!='car' or self.requested_source_is_zone(index): return
            self._mixed_routing_explicit.add(index)
        if self.mixed_routing_modes[index]==bool(enabled): return
        self.mixed_routing_modes[index]=bool(enabled)
        if self.requested_modes()[index]=='car': self._mode_changed()

    def traffic_clock(self):
        return getattr(getattr(self,'traffic_client',None),'clock',time.monotonic)()

    def requested_traffic(self):
        modes=self.requested_modes()
        return tuple(m=='car' and t for m,t in zip(modes,getattr(self,'traffic_modes',[False]*len(modes))))

    def physical_traffic(self):
        snapshot=getattr(self,'_traffic_snapshot',None)
        return self.requested_traffic() if snapshot is None else snapshot

    def active_traffic(self):
        physical=self.physical_traffic()
        context=getattr(self,'_routing_context',None)
        active=tuple(physical[g[0]] for g in context[0].members) if context else physical
        return frozenset(i for i,v in enumerate(active) if v)

    def pending_mode_data(self):
        """A presentation-only payload, independent of an in-flight snapshot."""
        modes = self.requested_modes()
        return {'status': 'initializing', 'reason': 'Coordinate source changed; recalculating' if getattr(self,'_pending_source_settings',None) is not None else 'Travel mode changed; recalculating',
                'trackers': self.requested_trackers(),
                'mode_change_pending': True, 'route_available': False,
                'person_count': len(modes), 'travel_modes': list(modes),
                'traffic_enabled': list(self.requested_traffic()),
                'mixed_routing_enabled':list(self.requested_mixed_routing()),
                'traffic_status': 'pending' if any(self.requested_traffic()) else 'disabled',
                'stationary_persons': [i+1 for i,m in enumerate(modes) if m == 'stationary'],
                'speeds_kmh': [0 if m == 'stationary' else CAR_CAP_KMH if m == 'car' else v
                               for m,v in zip(modes,configured_speeds(getattr(self,'_pending_source_settings',None) or self.settings))]}

    @callback
    def _mode_changed(self):
        self._mode_generation += 1
        cancel=getattr(self,'_search_cancel',None)
        if cancel is not None: cancel.set()
        if self._mode_started:
            # Publish synchronously on the event loop, without resetting the
            # HA refresh interval or touching worker-thread solver inputs.
            self.data = self.pending_mode_data()
            notify = getattr(self, 'async_update_listeners', None)
            if notify is not None:
                notify()
        for listener in tuple(self._mode_listeners):
            listener()
        if self._mode_started:
            self._queue_mode_refresh()

    @callback
    def set_traffic(self,index,enabled,*,restore=False):
        if not restore and self.requested_source_is_zone(index): return
        if not hasattr(self,'traffic_modes'): self.traffic_modes=[False]*len(self.requested_modes());self._traffic_explicit=set()
        if restore and index in self._traffic_explicit: return
        if not restore:
            self._traffic_explicit.add(index)
            if enabled and self.requested_modes()[index]!='car': return
        if self.traffic_modes[index]==bool(enabled): return
        self.traffic_modes[index]=bool(enabled)
        if not self.requested_source_is_zone(index) and self.requested_modes()[index]=='car': self._mode_changed()

    def conflict_fields(self):
        fields=('tile_conflict_keys','tile_missing_ref_keys')
        return fields+('tile_car_conflict_keys','tile_car_missing_ref_keys') if 'car' in self.physical_modes() else fields

    def map_conflicting(self, data=None):
        data=(self.cache or {}) if data is None else data
        return bool(data.get('tile_conflicts') or data.get('tile_missing_refs') or
                    ('car' in self.physical_modes() and (data.get('tile_car_conflicts') or data.get('tile_car_missing_refs'))))

    @callback
    def add_mode_listener(self, listener):
        self._mode_listeners.add(listener)
        return lambda: self._mode_listeners.discard(listener)

    @callback
    def _select_mode(self, index, mode, *, restore=False):
        if not restore and self.requested_source_is_zone(index): return
        if (self.car_modes[index],self.stationary_modes[index]) == (mode=='car',mode=='stationary'):
            return
        self.car_modes[index] = mode == 'car'
        self.stationary_modes[index] = mode == 'stationary'
        if not self.requested_source_is_zone(index): self._mode_changed()

    @callback
    def restore_mode(self, index, mode, state):
        # Restore the pair independent of entity registration order. In the
        # event of inconsistent restored states, Stationary wins over Car.
        if index in self._explicit_modes:
            return
        values = self._restored_modes.setdefault(index, {})
        values[mode] = state
        stationary = values.get('stationary')
        car = values.get('car')
        selected = ('stationary' if stationary is True else 'car' if car is True
                    else 'stationary' if stationary is None and self._mode_defaults[index] else 'walking')
        self._select_mode(index, selected, restore=True)

    @callback
    def set_mode(self, index, mode, enabled):
        if mode not in ('car', 'stationary'):
            raise ValueError('Invalid travel mode')
        if self.requested_source_is_zone(index): return
        self._explicit_modes.add(index)
        current = self.requested_modes()[index]
        self._select_mode(index, mode if enabled else 'walking' if current == mode else current)

    @callback
    def _queue_mode_refresh(self):
        if not self._mode_started: return
        if self._mode_refresh_task is None or self._mode_refresh_task.done():
            self._mode_refresh_task = self.config_entry.async_create_background_task(
                self.hass, self._refresh_modes(), 'travel mode changed')

    async def _refresh_modes(self):
        # Coalesce rapid changes without mutating the in-flight solver inputs.
        # A change during a refresh requires another pass, even if no GPS moved.
        while self._mode_started:
            generation = self._mode_generation
            await self.async_refresh()
            if not self._mode_started or generation == self._mode_generation:
                return

    def speed_metadata(self):
        speeds = self.model_speeds()
        out={'person_count': len(speeds), 'speeds_kmh': list(speeds)}
        if any(self.source_is_zone(i) for i in range(len(speeds))):
            out['zone_sources']=[i+1 for i in range(len(speeds)) if self.source_is_zone(i)]
        if hasattr(self,'car_modes'):
            out.update(travel_modes=list(self.physical_modes()), mixed_routing_enabled=list(self.physical_mixed_routing()), walking_speeds_kmh=[None if self.source_is_zone(i) else v for i,v in enumerate(configured_speeds(self.settings))],
                       car_speed_cap_kmh=CAR_CAP_KMH, osm_tile_zoom=OSM_ZOOM, speed_semantics='walking_constant_or_car_upper_bound',
                       traffic_status='disabled', snap_connector_model='mapped_obstacle_filter')
            if any(self.physical_traffic()):
                out.update(traffic_enabled=list(self.physical_traffic()),traffic_status='pending')
            elif hasattr(self,'traffic_modes'):
                out['traffic_enabled']=list(self.physical_traffic())
        return out

    @logged_phase("traffic")
    async def _run_logged_traffic(self,*args,**kwargs):
        return await traffic_route(*args,**kwargs)

    @logged_phase("mixed_routing")
    async def run_mixed_solver(self, points, candidates=None):
        self._traffic_meta={};self._traffic_expiry=None
        self._gps_traffic_sensitivity=None
        witness_key=None;client=None
        current_run=getattr(self,'_traffic_run',None)
        if current_run is not None: current_run.witness_items=()
        speeds=self.routing_speeds(points); modes=self.active_modes(); coverage=self.coverage()
        cached=getattr(self,'_profiles_cache',None)
        car_only=self.car_only_graph()
        if cached is None or cached[0] is not self.graph or (not car_only and 'walking' not in cached[1]):
            cancel=self.search_cancel_probe()
            def build():
                check_cancelled(cancel)
                disk=getattr(self,'prepared_disk',None)
                if car_only and disk is not None and not self.map_conflicting():
                    restored=disk.load(self.active_records,'car')
                    if restored is not None:
                        graph,profiles=restored
                        return profiles,OpenNodeIndex.build(graph,coverage)
                raw=merge_records(self.active_records,coverage.bbox,self.settings['endpoint'])['raw']
                state=getattr(self.graph,'_osm_build_state',None)
                if state: raw=preserve_way_prefix(raw,state[1])
                return self.build_profiles(raw,self.graph,coverage,None,bool(state),car_only=car_only,cancel=cancel)
            profiles,index=await self._executor_job(build)
            self._profiles_cache=(self.graph,profiles,index)
        else:
            _,profiles,index=cached
        if candidates is None:
            candidates=await self._executor_job(coverage.candidates,points,speeds)
        if self.layered_taxi():
            from .multimodal_runtime import run_layered
            return await run_layered(self,profiles,index,coverage,points,candidates)
        self._fixed_progress={}; self._snap_recovery=None
        clean=not self.map_conflicting()
        previous=self.last_result or {}
        preferred=None
        if (0 not in speeds and self.tolerance_seconds()>0 and previous.get('calculation_mode')!='co_located'
                and tuple(previous.get('travel_modes',()))==self.physical_modes()
                and not self.mode_changed_since(previous)
                and previous.get('latitude') is not None and previous.get('longitude') is not None):
            preferred=(previous['latitude'],previous['longitude'])
        sources=self.active_traffic()
        lower_result=None;lower_bounds={}
        # Do not hold an unverified old meeting point in the traffic model.
        if sources: preferred=None
        normal=float(self.settings['max_snap'])
        context=getattr(self,'_routing_context',None)
        members=context[0].members if context else tuple((i,) for i in range(len(points)))
        accuracy=context[0].accuracy if context else (getattr(self,'gps_accuracy',None) or [0.]*len(points))
        foot=tuple((self.settings.get(f'speed_{g[0]+1}') or DEFAULT_SPEED)/3.6 for g in members)
        hints={}
        history=getattr(self,'_car_snap_history',None)
        if history and history[:2]==(tuple(self.trackers),tuple(self.physical_modes())):
            for i,g in enumerate(members):
                if modes[i]!='car': continue
                for target,values in ((False,history[2]),(True,history[3])):
                    # Strict Car uses a deterministic finite attachment domain.
                    # A former traffic-selected position must not add a candidate
                    # to its static target model or invalidate its memo.
                    if not self.physical_mixed_routing()[g[0]]: continue
                    if g[0]<len(values) and values[g[0]] is not None:
                        hints[i,target]=values[g[0]]
        mixed=tuple(self.physical_mixed_routing()[g[0]] for g in members)
        zone_target='stationary' in modes and self.source_is_zone(members[modes.index('stationary')][0])
        zone_walking_graph=None
        zone_approach_cache=None
        if not zone_target:
            self._zone_walk_graph_memo=None
            self._zone_local_walk_memo=None
        if zone_target:
            # Do not burden every car graph activation with a pedestrian
            # profile. Only a selected zone needs the auxiliary walking graph.
            # Reuse it and its reverse egress labels on the same OSM snapshot.
            zone_key=(tuple(points[modes.index('stationary')]),normal,max(normal,float(self.settings.get('car_target_recovery_m',500))))
            zone_memo=getattr(self,'_zone_walk_graph_memo',None)
            if zone_memo is None or zone_memo[0] is not self.graph or zone_memo[3]!=zone_key:
                if 'walking' in profiles:
                    zone_walking_graph=profiles['walking'].graph
                else:
                    # Capture immutable inputs in the event loop. The
                    # worker returns its cache update instead of mutating
                    # coordinator state while a calculation is in flight.
                    active_records=dict(self.active_records)
                    local_memo=getattr(self,'_zone_local_walk_memo',None)
                    endpoint=self.settings['endpoint']
                    cancel=self.search_cancel_probe()
                    def build_zone_walk():
                        from .zone_approach import get_approach,ZoneWalkingGraphs
                        target=zone_key[0]
                        key=point_tile(target)
                        def build_full(current_cancel):
                            check_cancelled(current_cancel)
                            raw=merge_records(active_records,coverage.bbox,endpoint)['raw']
                            return from_osm(raw,cancel=current_cancel)
                        local_records={k:v for k,v in active_records.items()
                                       if max(abs(k[0]-key[0]),abs(k[1]-key[1]))<=1}
                        updated_memo=None
                        if local_records and len(local_records)<len(active_records) and clean:
                            local_coverage=TileCoverage(frozenset(local_records))
                            signature=tuple((k,record_fingerprint(r)) for k,r in sorted(local_records.items()))
                            if local_memo is not None and local_memo[:2]==(zone_key,signature):
                                walking=local_memo[2]
                            else:
                                raw=merge_records(local_records,local_coverage.bbox,endpoint)['raw']
                                walking=from_osm(raw,cancel=cancel)
                            updated_memo=(zone_key,signature,walking)
                            cache={}
                            # Normal routing does not require the recovery
                            # radius to be covered. Prove each domain
                            # separately. If a wider recovery is actually
                            # attempted, construct its full graph then.
                            proved=set()
                            clearance=local_coverage.clearance(target)
                            for radius in sorted({zone_key[1],zone_key[2]}):
                                if clearance<=radius+SAFETY_M:continue
                                approach=get_approach(profiles['car'],walking,target,radius,cache,cancel=cancel)
                                if approach.choices(cancel=cancel) and approach.complete(local_coverage,cancel=cancel):
                                    proved.add(radius)
                            if normal in proved:
                                graph=walking if proved=={zone_key[1],zone_key[2]} else ZoneWalkingGraphs(walking,proved,build_full)
                                return graph,cache,updated_memo
                        return build_full(cancel),{},updated_memo
                    zone_walking_graph,zone_approach_cache,new_local_memo=await self._executor_job(build_zone_walk)
                    check_cancelled(cancel)
                    self._zone_local_walk_memo=new_local_memo
                zone_memo=self._zone_walk_graph_memo=(self.graph,zone_walking_graph,zone_approach_cache or {},zone_key)
            zone_walking_graph,zone_approach_cache=zone_memo[1:3]
        radii=tuple(normal for _ in points)
        # Expand only after no feasible normal-domain route. The configured
        # radius is never reduced. GPS uncertainty is not a free relocation.
        expanded=tuple(max(normal,float(self.settings.get('car_target_recovery_m',500))) if modes[i]=='stationary' else
                       normal+(min(float(self.settings.get('car_gps_recovery_m',500)),max(0.,float(accuracy[i] or 0.))) if mixed[i] else float(self.settings.get('car_gps_recovery_m',500))) if modes[i]=='car' else normal
                       for i in range(len(points)))
        solve_kwargs=dict(capture_route=True,cancel=self.search_cancel_probe(),profiles=profiles,points=points,modes=modes,speeds=speeds,max_snap=normal,index=index if clean else None,coverage=coverage,candidates=candidates,fixed_progress=self._fixed_progress,preferred=preferred,preference_extra_seconds=self.tolerance_seconds() if preferred is not None else 0.,optimize_car_snaps=True,connector_speeds=foot,snap_radii=radii,strict_comparison_radii=expanded,snap_hints=hints,car_start_walk=mixed,optimize_zone_target=zone_target,zone_walking_graph=zone_walking_graph,zone_approach_cache=zone_approach_cache)
        solve_started=time.monotonic()
        # Exact static result is independent of traffic TTL. Include all
        # modeled inputs and the exact profile and proof index identities.
        static_key=(tuple(map(tuple,points)),tuple(modes),tuple(speeds),normal,
                    radii,expanded,tuple(foot),mixed,zone_target,preferred,solve_kwargs['preference_extra_seconds'],
                    # Accuracy influences the modeled recovery radius above;
                    # strict GPS start history is not a routing candidate.
                    tuple(sorted((k,tuple(v)) for k,v in hints.items() if k[1] or mixed[k[0]])),
                    tuple(candidates),coverage.keys,clean)
        memo=getattr(self,'_static_mixed_memo',None)
        static_reused=bool(sources and clean and memo is not None and
                           memo[0] is profiles['car'] and memo[1] is index and memo[2]==static_key)
        if static_reused:
            check_cancelled(self.search_cancel_probe())
            exact,bounds,progress,domain,expanded,recover,walking_choices=deepcopy(memo[3])
            self._fixed_progress.update(progress)
            solve_kwargs.update(snap_radii=domain,recover_car_start=recover,walking_start_choices=walking_choices)
            error=None
        else:
            exact=None;bounds={};error=None
            stage2_pending=None
            # One multi-source directed search covers stages 1/2/4 together:
            # every local attachment competes on total time, even if nearest works.
            for stage in (2,5):
                domain=radii if stage==2 else expanded
                if stage==5 and expanded==radii: break
                solve_kwargs['recover_car_start']=stage==5
                solve_kwargs.pop('walking_start_choices',None)
                self._fixed_progress.clear()
                solve_kwargs['snap_radii']=domain
                try:
                    exact,bounds=await self._executor_job(partial(solve_profiles,**solve_kwargs))
                    error=None
                except SnapError as exc:
                    error=exc;exact=None;bounds={'skip_reason':'snap_failed','snap_domain_m':domain}
                self._fixed_progress['snap_m']=domain
                self._fixed_progress['recovery_stage']=stage
                snap_log=self.log if exact is None or stage==5 else self.detail
                snap_log('CAR SNAP stage=%d radii_m=%s candidates=%s targets=%s reached_states=%s history=%s found=%s error=%s',
                         stage,domain,self._fixed_progress.get('snap_candidate_counts'),self._fixed_progress.get('snap_target_candidate_counts'),
                         self._fixed_progress.get('reachable_states'),bool(hints),exact is not None,str(error) if error else None)
                if exact is None or self._fixed_progress.get('gps_snap_network_pending'):
                    for slot,diagnostic in self._fixed_progress.get('gps_snap_diagnostics',{}).items():
                        self.log('GPS SNAP source=%s projected=%s public=%s excluded=%s outside_main=%s nearest_m=%s selected_m=%s open_components=%s frontier_cells=%s',
                                 slot,diagnostic['projected'],diagnostic['public'],diagnostic['excluded'],diagnostic['outside_main'],
                                 diagnostic['nearest_public_m'],diagnostic['selected_m'],diagnostic['open_components'],diagnostic['frontier_cells'])
                if (clean and exact is None and 'walking' in modes and not self._fixed_progress.get('gps_snap_network_pending')
                        and error is None):
                    anchor=modes.index('stationary') if 'stationary' in modes else None
                    slots=[i for i,m in enumerate(modes) if m=='walking' and (anchor is None or points[i]!=points[anchor])]
                    domain=solve_kwargs['snap_radii']
                    reach=self._fixed_progress.pop('walking_car_reachability',None)
                    shared,possible,car_frontier=(await self._executor_job(partial(car_stop_reachability,
                        profiles['car'].graph,coverage,*reach,index.nodes,candidates,self.search_cancel_probe()))
                        if reach is not None else (set(),set(),()))
                    plan,pending,frontier=await self._executor_job(partial(walking_start_recovery,
                        profiles['walking'].graph,coverage,points,slots,normal,candidates,
                        target=points[anchor] if anchor is not None else None,
                        target_radius=domain[anchor] if anchor is not None else None,target_all=zone_target,
                        shared_nodes=shared,possible_shared_nodes=possible,car_frontier=car_frontier,cancel=self.search_cancel_probe()))
                    if plan:
                        solve_kwargs['walking_start_choices']=plan
                        self._fixed_progress.clear()
                        try:
                            exact,bounds=await self._executor_job(partial(solve_profiles,**solve_kwargs))
                            error=None
                        except SnapError as exc:
                            error=exc;exact=None;bounds={'skip_reason':'snap_failed'}
                        self._fixed_progress['snap_m']=domain
                        self._fixed_progress['recovery_stage']=5 if solve_kwargs['recover_car_start'] else 2
                        if exact is None:
                            # One geographic recovery assignment is not a proof
                            # that all alternative walking attachments fail.
                            bounds={'skip_reason':'walking_recovery_route_unproven'}
                        self.log('WALK SNAP recovery sources=%s offsets_m=%s found=%s',tuple(i+1 for i in plan),
                                 tuple(round(c[2],2) for c in plan.values()),exact is not None)
                    if pending:
                        self._fixed_progress.update(walking_snap_network_pending=True,gps_snap_frontier_keys=frontier)
                        bounds={'skip_reason':'walking_network_incomplete'}
                        self.log('WALK SNAP awaiting open network frontier_cells=%d',len(frontier))
                if stage==2:
                    # A wider car/zone attachment cannot repair a missing
                    # walking start. Keep the failed source's normal radius.
                    if error is not None and modes[error.index]=='walking':break
                    # A valid normal strict start remains the vehicle
                    # hypothesis. Only expand the radius for missing roots
                    # or the physical target domain, not for faster ETAs.
                    counts=self._fixed_progress.get('snap_candidate_counts',[0]*len(points))
                    expanded=tuple(normal if m=='car' and not mixed[i] and counts[i] else expanded[i]
                                   for i,m in enumerate(modes))
                    if self._fixed_progress.get('walking_snap_network_pending'):
                        if expanded==radii: break
                        # A wider legal car/zone domain may make the original
                        # pedestrian snap usable without expanding the map.
                        stage2_pending=dict(self._fixed_progress)
                        continue
                    if (exact is None and error is None and expanded!=radii
                            and getattr(self,'_defer_wide_snap',False) and bounds.get('lower_seconds')!=inf
                            and not self._fixed_progress.get('gps_snap_network_pending')):
                        self._fixed_progress['wide_snap_deferred']=True
                        bounds={'skip_reason':'wide_snap_deferred'}
                        self.detail('CAR SNAP defer wider radius until corridor expansion')
                        break
                if exact is not None: break
            if exact is None and stage2_pending is not None:
                # The wider stage did not establish a route. Do not lose the
                # unresolved normal-domain frontier or mark it exhausted.
                frontier=set(stage2_pending.get('gps_snap_frontier_keys',()))
                frontier.update(self._fixed_progress.get('gps_snap_frontier_keys',()))
                self._fixed_progress.update(walking_snap_network_pending=True,
                                            gps_snap_frontier_keys=tuple(sorted(frontier)))
                bounds={'skip_reason':'walking_network_incomplete'}
                error=None
            self._fixed_progress.pop('walking_car_reachability',None)
            if clean and exact is not None and not exact.get('gps_snap_network_pending'):
                self._static_mixed_memo=(profiles['car'],index,static_key,
                    deepcopy((exact,bounds,self._fixed_progress,solve_kwargs['snap_radii'],expanded,solve_kwargs['recover_car_start'],solve_kwargs.get('walking_start_choices'))))
            else:
                self._static_mixed_memo=None
        radii=solve_kwargs['snap_radii']
        recovery=tuple(radii)!=tuple(normal for _ in points)
        if exact is not None:
            exact.update(snap_recovery_stage=5 if recovery else 2,snap_recovery_expanded=recovery)
        elapsed=time.monotonic()-solve_started
        perf=getattr(self,'_search_perf',None)
        if perf is not None: perf['mixed_solver_seconds']+=elapsed
        self.log('MIXED solver elapsed=%.3fs reused=%s car_edges=%d walking_edges=%d settled=%s best_s=%s',
                 elapsed,static_reused,len(profiles['car'].graph.edges),len(profiles['walking'].graph.edges) if 'walking' in profiles else 0,
                 (exact or {}).get('settled'),(exact or {}).get('travel_seconds'))
        if not clean: bounds={'skip_reason':'incomplete_or_conflicting_osm'}
        full_snap_coverage=not (exact or {}).get('gps_snap_network_pending') and all(coverage.contains(p) and min((c.clearance_m[i] for c in candidates),default=inf)>radii[i]+SAFETY_M for i,p in enumerate(points))
        if error is not None:
            self._fixed_progress['snap_m']=radii
            raise error
        if sources and exact is not None:
            client=getattr(self,'traffic_client',None)
            if client is None:
                self._traffic_meta={'traffic_status':'unavailable','traffic_reason':'no_api_key','traffic_verified':False}
            else:
                if getattr(self,'_traffic_run',None) is None: self._traffic_run=Run.for_refresh(client,self.settings)
                self._traffic_run.pin(client,self.settings)
                static_exact,static_bounds=exact,bounds
                static_selected=None
                if getattr(self,'_traffic_map_first',False):
                    static_detail=await self._executor_job(partial(coverage.certificate,points,static_exact,candidates,speeds=speeds,graph_bounds=static_bounds))
                    static_selected=select_time_result(static_exact,points,static_detail,self.tolerance_seconds(),speeds)
                static_ready=static_selected is None or (clean and static_selected['within_tolerance'])
                normal_static_ready=static_selected is not None and static_ready
                if not static_ready and not self._traffic_run.snapshot:
                    # A cold cache cannot improve the map-first decision. Do not
                    # even construct a matcher while the graph is incomplete.
                    self._map_priority_result=static_selected
                    self._traffic_meta=dict(traffic_status='pending',traffic_reason='osm_first',traffic_verified=False,
                                            traffic_pending=True,traffic_model_complete=False)
                    self.detail('TRAFFIC scheduler static_map_ok=False action=osm_first (cold cache)')
                else:
                    cached_matcher=getattr(self,'_traffic_matcher',None)
                    graph_changed=cached_matcher is None or cached_matcher.profile is not profiles['car'] or cached_matcher.zoom!=self.settings.get('traffic_zoom',13)
                    if graph_changed:
                        previous_matcher=cached_matcher
                        cached_matcher=await self._executor_job(Matcher,profiles['car'],self.settings.get('traffic_zoom',13),previous_matcher,self.settings.get('traffic_geometry_cache_mib',32))
                        if previous_matcher is not None:
                            await self._executor_job(cached_matcher.transfer_vector_cache,
                                                                   previous_matcher,self._traffic_run.snapshot)
                        self._traffic_matcher=cached_matcher
                    async def before_fetch(candidate,candidate_bounds,observations,rasters):
                        if static_selected is None: return True
                        # First establish static coverage, then recheck the map
                        # against the current traffic candidate before EACH batch.
                        # Raster estimates and changed snaps are not graph proofs.
                        static_ok=static_ready
                        speculative=bool(candidate_bounds.get('traffic_gate_speculative'))
                        recovery_gate=bool(candidate_bounds.get('traffic_gate_recovery'))
                        if not static_ok and not speculative: self._map_priority_result=static_selected
                        # Recovery is a conditional hypothesis, not a global
                        # traffic proof. Once the static map and snap domain
                        # are ready, complete its traffic evidence locally.
                        if recovery_gate:
                            self.detail('TRAFFIC scheduler recovery static_map_ok=%s speculative=%s',static_ok,speculative)
                            return static_ok
                        stable_snaps=(candidate.get('traffic_snap_edges')==static_exact.get('traffic_snap_edges') and candidate.get('traffic_snap_positions')==static_exact.get('traffic_snap_positions') and candidate.get('snap_strategy') in ('nearest','time_optimized') and not any(o.estimate==inf for o in observations.values()))
                        verified_lower=candidate_bounds.get('traffic_optimistic_model') and full_snap_coverage
                        usable_bounds=candidate_bounds if verified_lower or (stable_snaps and not rasters) else None
                        if candidate_bounds.get('traffic_relaxed_snap_domain') and not full_snap_coverage:
                            # A lower search over the known snaps is not a
                            # proof over the full recovery radius. Expand map
                            # coverage before treating the candidate as sealed.
                            candidate={**candidate,'snap_domain_m':list(radii)}
                            usable_bounds=None
                        detail=await self._executor_job(partial(coverage.certificate,points,candidate,candidates,speeds=speeds,graph_bounds=usable_bounds))
                        current_selected=select_time_result(candidate,points,detail,self.tolerance_seconds(),speeds)
                        current_ok=current_selected['within_tolerance']
                        if static_ok and not current_ok and not speculative: self._map_priority_result=current_selected
                        self.detail('TRAFFIC scheduler static_map_ok=%s current_map_ok=%s action=%s',static_ok,current_ok,'traffic' if static_ok and current_ok else 'osm_first')
                        return static_ok and current_ok
                    witness=getattr(self,'_traffic_witness',None)
                    witness_key=(tuple(modes),tuple(sorted(sources)),self.settings.get('traffic_strategy','hybrid'),tuple(points[speeds.index(0)]) if 0 in speeds else None)
                    prior_items=witness[4] if (static_ready and clean and witness is not None
                        and witness[0] is profiles['car'] and witness[1] is index
                        and witness[2] is client and witness[3]==witness_key
                        and len(witness)>5 and len(witness[5])==len(points)
                        and all(distance(a,b)<=3000. for a,b in zip(witness[5],points))) else ()
                    async def evaluate_traffic():
                        return await self._run_logged_traffic(client,self.settings,self._traffic_run,cached_matcher,self._executor_job,solve_kwargs,exact,bounds,sources,cache_only=getattr(self,'_recheck_cache_only',False) or getattr(self,'_traffic_pause',False),full_snap_coverage=clean and full_snap_coverage,allow_network=lambda:self.requested_traffic()==self.physical_traffic() and self.requested_modes()==self.physical_modes() and (getattr(self, "_mode_generation_snapshot", None) is None or self._mode_generation_snapshot==self._mode_generation),before_fetch=before_fetch,prefer_missing_nominal=True,previous_witness=prior_items,gps_accuracy=accuracy,zone_recovery_radius=expanded[modes.index('stationary')] if zone_target else None)
                    exact,bounds,self._traffic_meta,self._traffic_expiry=await evaluate_traffic()
                    self._gps_traffic_sensitivity=bounds.get('gps_sensitivity_model')
                    if (exact is None and (self._traffic_meta.get('traffic_reason')=='traffic_no_route' or
                            (self._traffic_meta.get('traffic_closure_arcs',0)>0 and self._traffic_meta.get('traffic_reason')!='osm_first'))
                            and not recovery and expanded!=radii
                            and not self._traffic_meta.get('traffic_start_blocked_confirmed')):
                        # Confirmed closures can also disconnect the normal
                        # attachment domain. Re-use the same pinned Run and
                        # remaining quota; never silently ignore a closure.
                        solve_kwargs['snap_radii']=expanded
                        solve_kwargs['recover_car_start']=True
                        self._fixed_progress.clear()
                        recovery_key=(static_key,tuple(expanded))
                        recovery_memo=getattr(self,'_static_recovery_memo',None)
                        if clean and recovery_memo is not None and recovery_memo[0] is profiles['car'] and recovery_memo[1] is index and recovery_memo[2]==recovery_key:
                            new_static,new_bounds,recovery_progress=deepcopy(recovery_memo[3])
                            self._fixed_progress.update(recovery_progress)
                            self.detail('CAR SNAP reuse static closure recovery')
                        else:
                            try:
                                new_static,new_bounds=await self._executor_job(partial(solve_profiles,**solve_kwargs))
                            except SnapError:
                                new_static=None;new_bounds={}
                            if clean and new_static is not None and not new_static.get('gps_snap_network_pending'):
                                self._static_recovery_memo=(profiles['car'],index,recovery_key,deepcopy((new_static,new_bounds,self._fixed_progress)))
                        if new_static is not None:
                            radii=expanded;recovery=True
                            static_exact,static_bounds=new_static,new_bounds
                            exact,bounds=static_exact,static_bounds
                            full_snap_coverage=not new_static.get('gps_snap_network_pending') and all(coverage.contains(p) and min((c.clearance_m[i] for c in candidates),default=inf)>radii[i]+SAFETY_M for i,p in enumerate(points))
                            if static_selected is not None:
                                detail=await self._executor_job(partial(coverage.certificate,points,static_exact,candidates,speeds=speeds,graph_bounds=static_bounds))
                                static_selected=select_time_result(static_exact,points,detail,self.tolerance_seconds(),speeds)
                                static_ready=clean and static_selected['within_tolerance']
                            self.log('CAR SNAP traffic closure recovery radii_m=%s',radii)
                            exact,bounds,self._traffic_meta,self._traffic_expiry=await evaluate_traffic()
                            self._gps_traffic_sensitivity=bounds.get('gps_sensitivity_model')
                        else:
                            solve_kwargs['snap_radii']=radii
                            solve_kwargs['recover_car_start']=False
                    self._fixed_progress['snap_m']=radii
                    self._fixed_progress['recovery_stage']=5 if recovery else 2
                    lower_result=bounds.get('traffic_lower_result')
                    lower_bounds=bounds.get('traffic_lower_bounds',{})
                    if exact is None:
                        blocked=bool(self._traffic_meta.get('traffic_start_blocked_confirmed'))
                        bounds={'skip_reason':'traffic_strict_start_blocked' if blocked else 'traffic_no_route'}
                        # No finite traffic upper witness exists. Do not claim
                        # global impossibility or grow the map without a bound
                        # after the static attachment/corridor is already proven.
                        if ((normal_static_ready or blocked) and clean and full_snap_coverage
                                and self._traffic_meta.get('traffic_reason')=='traffic_no_route'):
                            self._traffic_meta['traffic_map_deferred']=True
                    elif (self._traffic_meta.get('traffic_snap_changed') or exact.get('snap_strategy') not in ('nearest','time_optimized')) and not (self._traffic_meta.get('traffic_incumbent_seconds') is not None and not self._traffic_meta.get('traffic_snap_relaxed') and full_snap_coverage):
                        # Nominal raster estimates or dynamic snap changes cannot
                        # justify an exact attachment certificate. Keep OSM geometric
                        # expansion active using the updated arrival estimate.
                        bounds={'skip_reason':'traffic_snap_domain_changed'}
                    if clean and exact is not None and lower_result is not None and self._traffic_meta.get('traffic_snap_relaxed') and not full_snap_coverage:
                        radius_candidate={**lower_result,'snap_domain_m':list(radii)}
                        radius_detail=await self._executor_job(partial(coverage.certificate,points,radius_candidate,candidates,speeds=speeds))
                        self._map_priority_result=select_time_result(radius_candidate,points,radius_detail,self.tolerance_seconds(),speeds)
                        self._traffic_meta['traffic_static_map_pending']=True
                    if not static_ready and exact is not None:
                        # Even if cached traffic needs no more requests, the
                        # static map phase must finish before we leave the map loop.
                        if self._map_priority_result is None: self._map_priority_result=static_selected
                        self._traffic_meta['traffic_static_map_pending']=True
        if exact is not None:
            exact.update(snap_recovery_stage=5 if recovery else 2,snap_recovery_expanded=recovery)
            exact['car_unsupported_restrictions']=profiles['car'].unsupported
            exact['car_model']='osm_traffic_estimate' if sources and self._traffic_meta.get('traffic_status') in ('vector_model','green_interval_model','partial') else 'osm_static_estimate'
            if sources: exact.update(self._traffic_meta)
        checked=await self.check_boundary(points,exact,candidates,graph_bounds=bounds)
        selected=select_time_result(exact,points,self.boundary_details or {},self.tolerance_seconds(),speeds)
        if selected is not None:
            selected['snap_recovery_uncertain']=bool(recovery and any(
                offset>normal+1e-6 and ((m=='car' and (mixed[i] or accuracy[i] is None or offset>float(accuracy[i])+1e-6))
                or (m=='stationary' and not self.source_is_zone(members[i][0])))
                for i,(m,offset) in enumerate(zip(modes,selected['snap_m']))))
            self.log('SNAP selected modes=%s offsets_m=%s radii_m=%s walking_recovery=%s',
                     tuple(modes),tuple(round(v,2) for v in selected['snap_m']),tuple(radii),
                     bool(selected.get('walking_snap_recovered')))
        if selected and sources:
            if selected.get('traffic_gps_recovery_assumed') or selected.get('traffic_zone_egress_radius_recovered'):
                # The primary location/domain did not yield a route. Never
                # promote a recovery hypothesis to a global certificate or
                # expand arbitrary distant OSM tiles to certify it.
                selected.update(within_tolerance=False,traffic_map_deferred=bool(clean and full_snap_coverage and static_ready and self._traffic_meta.get('traffic_reason')!='osm_first'),
                                traffic_joint_model_within_tolerance=False,snap_recovery_uncertain=bool(selected.get('traffic_gps_recovery_assumed')))
                checked=False
            if self._traffic_meta.get('traffic_reason')=='osm_first' or self._traffic_meta.get('traffic_static_map_pending'):
                selected['within_tolerance']=False
                checked=False
            self.detail('TRAFFIC OSM boundary updated: map_model_within_tolerance=%s arrival_s=%.3f local_gap_s=%.3f',selected['within_tolerance'],selected['travel_seconds'],selected['optimality_gap_seconds'])
            # Separate joint conditional proof from nominal map search. The
            # upper witness may be different from the optimistic minimizer.
            upper=self._traffic_meta.get('traffic_incumbent_seconds')
            if lower_result is not None and clean and full_snap_coverage:
                low_detail=await self._executor_job(partial(coverage.certificate,points,lower_result,candidates,speeds=speeds,graph_bounds=lower_bounds))
                joint=select_time_result(lower_result,points,low_detail,0.,speeds)['lower_bound_seconds']
                selected.update(traffic_lower_seconds=joint,traffic_joint_lower_seconds=joint,traffic_joint_model_within_tolerance=False,
                                traffic_optimistic_boundary_seconds=lower_bounds.get('lower_seconds'),
                                traffic_optimistic_boundary_scope='frozen_matched_costs' if 'source_bounds' in lower_bounds else 'geometric',
                                traffic_optimistic_boundary_relaxed=bool(self._traffic_meta.get('traffic_snap_relaxed')),
                                traffic_optimistic_boundary_reason=lower_bounds.get('skip_reason'),
                                traffic_rematch_lower_seconds=max(geometric_lower_seconds(points,speeds,lower_result),joint/lower_bounds.get('rematch_static_scale',inf)))
                self.detail('TRAFFIC optimistic boundary lower=%.3f escape=%.3f relaxed=%s scope=%s',joint,low_detail['escape_lower_seconds'],selected['traffic_optimistic_boundary_relaxed'],selected['traffic_optimistic_boundary_scope'])
                if (upper is not None and not self._traffic_meta.get('traffic_estimate_selected')
                        and not self._traffic_meta.get('traffic_snap_relaxed') and joint<=upper+1e-8):
                    gap=max(0.,upper-joint)
                    selected.update(traffic_lower_seconds=joint,traffic_joint_lower_seconds=joint,traffic_model_gap_seconds=gap,traffic_joint_model_within_tolerance=gap<=self.tolerance_seconds()+1e-8)
                    self.detail('TRAFFIC joint bounds upper=%.3f lower=%.3f gap=%.3f',upper,joint,gap)
                    # A cached, jointly proven witness needs neither map nor
                    # traffic downloads, even if static-only proof is looser.
                    if selected['traffic_joint_model_within_tolerance'] and self._traffic_meta.get('traffic_reason')!='osm_first':
                        selected.update(within_tolerance=True,lower_bound_seconds=joint,optimality_gap_seconds=gap)
                        selected['traffic_static_map_pending']=False
                        self._map_priority_result=None
            # If local evidence cannot be refined further, distinguish the
            # geographic problem from the ambiguity. A *static*, all-snaps
            # lower model survives rematching and closure-driven snap changes.
            # Never use the frozen traffic matching bound to seal geography
            # for a future expanded map.
            local_gap=selected.get('traffic_local_gap_seconds')
            if (clean and full_snap_coverage and upper is not None and local_gap is not None
                    and local_gap>self.tolerance_seconds()+1e-8
                    and selected.get('traffic_reason') in ('optimality_unproven','unobserved_or_ambiguous_path')
                    and not selected.get('within_tolerance')):
                outside=max(0.,min((candidate.lower_cost for candidate in candidates),default=inf)-max(gps_free_seconds(selected,speeds)))
                if (0 in speeds and outside<upper and all(m in ('car','stationary') for m in modes)
                        and not profiles['car'].speedup_floor_times):
                    relaxed_args={**solve_kwargs,'alternative':True,'optimistic_boundary':True,
                                  'preferred':None,'preference_extra_seconds':0.,'fixed_progress':None,
                                  'fixed_proof_horizon':upper}
                    outside_key=(static_key,tuple(radii))
                    outside_memo=getattr(self,'_static_outside_memo',None)
                    if (outside_memo is not None and outside_memo[0] is profiles['car'] and outside_memo[1] is index
                            and outside_memo[2]==outside_key and outside_memo[3]>=upper):
                        outside=max(outside,outside_memo[4])
                    elif not (static_selected is not None and static_ready and selected.get('traffic_path_model_complete')):
                        try:
                            _,outside_bounds=await self._executor_job(partial(solve_profiles,**relaxed_args))
                            if (outside_bounds.get('snap_domain')=='full_radius' and 'source_bounds' in outside_bounds):
                                static_outside=min(outside_bounds['source_bounds'])
                                self._static_outside_memo=(profiles['car'],index,outside_key,upper,static_outside)
                                outside=max(outside,static_outside)
                        except SnapError:
                            pass
                safety=SAFETY_M/min(v for v in speeds if v)
                outside=max(0.,outside-safety)
                sealed=outside>=upper-self.tolerance_seconds()
                selected.update(traffic_outside_lower_seconds=outside,traffic_geographic_sealed=sealed)
                if not sealed and static_selected is not None and static_ready and selected.get('traffic_path_model_complete'):
                    # A residual local evidence gap cannot be closed by arbitrary
                    # map downloads. This is a scheduling stop, NOT a global proof.
                    selected['traffic_map_deferred']=True
                self.detail('TRAFFIC geographic lower=%.3f local gap=%.3f incumbent=%.3f sealed=%s',outside,local_gap,upper,sealed)
        if sources:
            run=getattr(self,'_traffic_run',None)
            items=getattr(run,'witness_items',())
            if (selected and clean and items and witness_key is not None):
                self._traffic_witness=(profiles['car'],index,client,witness_key,items,tuple(map(tuple,points)))
            else:
                self._traffic_witness=None
        return selected,checked

    def routing_speeds(self, points):
        """Effective speeds in m/s for the current grouping snapshot."""
        context = getattr(self, '_routing_context', None)
        if context is None:
            # Ungrouped callers may use the complete physical speed list.
            values = tuple(v/3.6 for v in self.model_speeds())
        else:
            groups, values = context
            if tuple(points) != groups.points:
                raise ValueError('Routing positions do not match grouping snapshot')
        if len(values) != len(points):
            raise ValueError('Routing source/speed count mismatch')
        return values

    def tolerance_seconds(self):
        return self.settings['optimization_tolerance']

    @logged_phase("routing")
    async def run_solver(self, points, candidates=None):
        if 'car' in self.active_modes():
            return await self.run_mixed_solver(points,candidates)
        if getattr(self,'_graph_kind','walking')=='car':
            await self.activate(self.active_records)
        self.detail('ROUTING dispatch nodes=%d edges=%d sources=%d max_snap=%s',len(self.graph.nodes),len(self.graph.edges),len(points),self.settings['max_snap'])
        start = time.monotonic()
        previous=self.last_result or {}
        preferred=None
        if self.tolerance_seconds()>0 and previous.get('calculation_mode') != 'co_located' and previous.get('latitude') is not None and previous.get('longitude') is not None:
            preferred=(previous['latitude'],previous['longitude'])
        speeds = self.routing_speeds(points)
        self._fixed_progress = {}
        graph_bounds = {'skip_reason': 'incomplete_or_conflicting_osm'}
        probe = None
        proof_payload=None
        coverage = self.coverage()
        if coverage is not None and not (self.cache or {}).get('tile_conflicts') and not (self.cache or {}).get('tile_missing_refs'):
            if candidates is None:
                candidates = await self._executor_job(coverage.candidates, points, speeds)
            def probe(offsets, settled, cutoff):
                nonlocal proof_payload
                # Ownership remains with this calculation; no copies of the
                # settled maps and no expensive global index until needed.
                proof_payload=(offsets,settled,cutoff)
            async def finish_proof(exact, *, force=False, zone_domain=None, missing=()):
                nonlocal proof_payload
                payload,proof_payload=proof_payload,None
                if payload is None or self._fixed_progress.get('walking_snap_network_pending'):
                    return
                if exact is not None and not force:
                    geometric=await self._executor_job(partial(coverage.certificate,points,exact,candidates,speeds=speeds))
                    if geometric['checked']:
                        graph_bounds.clear()
                        graph_bounds['skip_reason']='geometric_certificate_sufficient'
                        return
                def evaluate():
                    check_cancelled(self.search_cancel_probe())
                    cached=getattr(self,'_open_node_index',None)
                    if cached is None or cached[0] is not self.graph or cached[1]!=coverage.keys:
                        started=time.monotonic()
                        index=OpenNodeIndex.build(self.graph,coverage)
                        cached=self._open_node_index=(self.graph,coverage.keys,index)
                        run_debug(_LOGGER,'WALK INDEX open_nodes=%d elapsed=%.3fs',len(index.nodes),time.monotonic()-started)
                    return evaluate_graph_bounds(cached[2],coverage,candidates,points,speeds,*payload)
                evaluated=await self._executor_job(evaluate)
                graph_bounds.clear()
                graph_bounds.update(evaluated)
                if zone_domain is not None:
                    graph_bounds['snap_domain_m']=zone_domain
                    if missing and 'source_bounds' in graph_bounds:
                        graph_bounds['fixed_unreachable_sealed']=any(graph_bounds['source_bounds'][i]==inf for i in missing)
        else:
            async def finish_proof(exact, **kwargs): pass
            if coverage is None: graph_bounds={'skip_reason':'no_coverage'}
        context=getattr(self,'_routing_context',None)
        members=context[0].members if context else tuple((i,) for i in range(len(points)))
        if 0 in speeds and self.source_is_zone(members[speeds.index(0)][0]):
            self._snap_recovery=None
            normal=float(self.settings['max_snap'])
            extended=max(normal,float(self.settings.get('car_target_recovery_m',500)))
            zone_domain=None;zone_missing=()
            def zone_probe(radii,settled,cutoff,missing):
                nonlocal zone_domain,zone_missing
                if probe is None: return
                clearance=tuple(min((c.clearance_m[i] for c in candidates),default=inf) if coverage.contains(p) else 0. for i,p in enumerate(points))
                graph_bounds.clear()
                if not all(d>r+SAFETY_M for d,r in zip(clearance,radii)):
                    graph_bounds['skip_reason']='snap_not_covered';return
                probe(tuple(0. for _ in points),settled,cutoff)
                zone_domain,zone_missing=radii,missing
            exact=None;error=None
            for radius,alternative in dict.fromkeys(((normal,False),(extended,False))):
                self._fixed_progress.clear();graph_bounds={'skip_reason':'not_evaluated'}
                proof_payload=None;zone_domain=None;zone_missing=()
                try:
                    exact=await self._executor_job(partial(solve_zone,self.graph,points,speeds,normal,radius,alternative=alternative,progress=self._fixed_progress,boundary_probe=zone_probe,cancel=self.search_cancel_probe(),capture_route=True,prefer_nearest_target=True))
                    error=None
                except SnapError as exc:
                    error=exc
                snap_log=self.log if exact is None or alternative else self.detail
                snap_log('ZONE SNAP radius_m=%s alternative=%s candidates=%s found=%s error=%s',radius,alternative,self._fixed_progress.get('zone_target_candidates'),exact is not None,str(error) if error else None)
                if exact is not None: break
                if error is not None and error.index!=speeds.index(0):break
                if (radius==normal and extended>normal and error is None and getattr(self,'_defer_wide_snap',False)):
                    self._fixed_progress['wide_snap_deferred']=True
                    graph_bounds={'skip_reason':'wide_snap_deferred'}
                    proof_payload=None
                    self.detail('ZONE SNAP defer wider radius until corridor expansion')
                    break
            if exact is None and error is None and coverage is not None and not self.map_conflicting() and not self._fixed_progress.get('wide_snap_deferred'):
                anchor=speeds.index(0)
                slots=[i for i,v in enumerate(speeds) if v and points[i]!=points[anchor]]
                plan,pending,frontier=await self._executor_job(partial(walking_start_recovery,
                    self.graph,coverage,points,slots,normal,candidates or (),target=points[anchor],
                    target_radius=extended,cancel=self.search_cancel_probe()))
                if plan:
                    self._fixed_progress.clear();graph_bounds={'skip_reason':'not_evaluated'}
                    proof_payload=None;zone_domain=None;zone_missing=()
                    try:
                        exact=await self._executor_job(partial(solve_zone,self.graph,points,speeds,
                            normal,extended,start_choices=plan,progress=self._fixed_progress,
                            boundary_probe=zone_probe,cancel=self.search_cancel_probe(),capture_route=True,prefer_nearest_target=True))
                        error=None
                    except SnapError as exc:error=exc
                    if exact is None:graph_bounds={'skip_reason':'walking_recovery_route_unproven'}
                    self.log('WALK ZONE SNAP recovery sources=%s offsets_m=%s found=%s',tuple(i+1 for i in plan),
                             tuple(round(c[2],2) for c in plan.values()),exact is not None)
                if pending:
                    self._fixed_progress.update(walking_snap_network_pending=True,gps_snap_frontier_keys=frontier)
                    graph_bounds={'skip_reason':'walking_network_incomplete'}
            if error is not None: raise error
            if exact is not None:
                self.log('WALK ZONE SNAP selected offsets_m=%s radii_m=%s recovery=%s',
                         tuple(round(v,2) for v in exact['snap_m']),tuple(exact['snap_domain_m']),
                         bool(exact.get('walking_snap_recovered')))
            if not (exact is None and graph_bounds.get('skip_reason')=='walking_recovery_route_unproven'):
                await finish_proof(exact,zone_domain=zone_domain,missing=zone_missing)
            checked=await self.check_boundary(points,exact,candidates,graph_bounds=graph_bounds)
            return select_time_result(exact,points,self.boundary_details or {},self.tolerance_seconds(),speeds),checked
        exact=None
        recovery=None
        self._snap_recovery=None
        # Use the earlier isolated-component finding as a hint only. On a
        # changed graph recompute the candidates unless we proved that the
        # selected alternative cannot change under any future attachment.
        local_clean=bool(coverage and getattr(self.graph,'_osm_token',None) is not None
                         and not self.map_conflicting() and 0 not in speeds)
        memo=getattr(self,'_local_recovery_memo',None) if local_clean else None
        key=(tuple(map(tuple,points)),tuple(speeds),self.settings['max_snap'])
        token=getattr(self.graph,'_osm_token',None)
        async def find_recovery():
            if local_clean:
                return await self._executor_job(partial(recover_local_snap,self.graph,coverage,points,speeds,self.settings['max_snap'],prove_stable=True,candidates=candidates or (),cancel=self.search_cancel_probe()))
            return await self._executor_job(partial(recover_local_snap,self.graph,coverage,points,speeds,self.settings['max_snap'],candidates=candidates or (),cancel=self.search_cancel_probe()))
        if memo and memo[3].isolated:
            old_token,old_key,old_coverage,old_recovery=memo
            if key==old_key and (token is old_token or
                    (old_recovery.stable and getattr(self.graph,'_osm_parent_token',None) is old_token and old_coverage<=coverage.keys)):
                recovery=old_recovery
                self.detail('SNAP RECOVERY reusing verified alternatives stable=%s',recovery.stable)
            else:
                recovery=await find_recovery()
        if recovery is None or recovery.choices is None:
            walking_memo=getattr(self,"_walking_search_memo",None)
            if walking_memo is None: walking_memo=self._walking_search_memo={}
            if not local_clean or preferred is not None: walking_memo.clear()
            exact = await self._executor_job(partial(solve, self.graph, points,
                self.settings['max_snap'], preferred, speeds=speeds,
                preference_extra_seconds=self.tolerance_seconds(),
                fixed_progress=self._fixed_progress, boundary_probe=probe,
                search_memo=walking_memo if local_clean else None,cancel=self.search_cancel_probe(),capture_route=True))
        else:
            # Distinct weak components already prove that the ordinary
            # assignment cannot reach a common point. No failed Dijkstra.
            self.log('SNAP RECOVERY skipping disconnected nearest-snap solve')
        if exact is None and coverage is not None and not (self.cache or {}).get('tile_conflicts') and not (self.cache or {}).get('tile_missing_refs'):
            if recovery is None: recovery=await find_recovery()
            self._snap_recovery=recovery
            if recovery.pending:
                self._fixed_progress.update(walking_snap_network_pending=True,gps_snap_frontier_keys=recovery.frontier)
                graph_bounds={'skip_reason':'walking_network_incomplete'}
                self.log('WALK SNAP awaiting open network frontier_cells=%d',len(recovery.frontier))
            if local_clean:
                self._local_recovery_memo=(token,key,coverage.keys,recovery)
            if recovery.isolated:
                self.log('SNAP RECOVERY isolated effective sources=%r sealed=%s stable=%s',
                         tuple(i+1 for i in recovery.isolated),recovery.exhausted,recovery.stable)
            if recovery.choices is not None:
                graph_bounds.clear();graph_bounds['skip_reason']='alternative_snap'
                self._fixed_progress={}
                # For a provably stable recovery selection, the attachment
                # proof applies to exactly the same selected connectors.
                # Other recoveries retain the conservative geometric proof.
                alt_probe=probe if local_clean and recovery.stable else None
                proof_payload=None
                exact=await self._executor_job(partial(solve,self.graph,points,
                    self.settings['max_snap'],preferred,speeds=speeds,
                    preference_extra_seconds=self.tolerance_seconds(),
                    fixed_progress=self._fixed_progress,snap_choices=recovery.choices,boundary_probe=alt_probe,cancel=self.search_cancel_probe(),capture_route=True))
                if exact is not None:
                    exact['snap_strategy']='alternative_local'
                    exact['snap_original_m']=[c[2] for c in recovery.original]
                    self.log('SNAP RECOVERY selected offsets_m=%r original_m=%r',exact['snap_m'],exact['snap_original_m'])
        elif local_clean:
            self._local_recovery_memo=None
        await finish_proof(exact,force=bool(recovery and recovery.choices))
        checked=await self.check_boundary(points,exact,candidates, graph_bounds=graph_bounds)
        selected=select_time_result(exact,points,self.boundary_details or {},self.tolerance_seconds(),speeds)
        self.log('ROUTING done elapsed=%.3fs found=%s travel_s=%s gap_s=%s certified=%s',
                 time.monotonic()-start,selected is not None,(selected or {}).get('travel_seconds'),
                 (selected or {}).get('optimality_gap_seconds'),checked)
        if selected:
            self.log('WALK SNAP selected offsets_m=%s recovery=%s',tuple(round(v,2) for v in selected['snap_m']),
                     selected.get('snap_strategy')=='alternative_local')
            self.detail('TOLERANCE gap_s=%.3f allowed_s=%.3f within=%s held_previous=%s exact_boundary=%s',selected['optimality_gap_seconds'],self.tolerance_seconds(),selected['within_tolerance'],selected['held_previous_point'],checked)
        return selected,checked

    @logged_phase("gps_uncertainty")
    async def uncertainty(self,points,result,accuracy=None):
        accuracy = self.gps_accuracy if accuracy is None else accuracy
        if result.get('multimodal_model'):
            from .multimodal_runtime import estimate_layered
            return await estimate_layered(self,points,result,accuracy)
        if 'car' in self.active_modes():
            speeds=self.routing_speeds(points)
            modes=self.active_modes()
            data=empty_estimate(accuracy,fixed=0 in speeds)
            profiles=getattr(self,'_profiles_cache',None)
            optimized=result.get('snap_strategy')=='time_optimized'
            traffic=any(self.physical_traffic())
            strict=optimized and any(m=='car' and not enabled for m,enabled in zip(modes,result.get('car_start_walk_enabled',())))
            if not profiles or profiles[0] is not self.graph or (traffic and not strict):
                data.update(uncertainty_status='car_profile_not_supported',uncertainty_method='not_evaluated')
                return data
            if result.get('walking_snap_recovered'):
                data.update(uncertainty_status='alternative_snap',uncertainty_method='not_evaluated')
                return data
            if result.get('gps_snap_network_pending'):
                data.update(uncertainty_status='incomplete_scenarios',uncertainty_method='gps_mixed_static_scenarios')
                return data
            zone_memo=getattr(self,'_zone_walk_graph_memo',None)
            zone_graph=zone_memo[1] if result.get('zone_target_mixed') and zone_memo is not None and zone_memo[0] is self.graph else None
            zone_cache=zone_memo[2] if zone_graph is not None else None
            traffic_model=getattr(self,'_gps_traffic_sensitivity',None) if traffic else None
            # Do not reuse a cost overlay for a different car graph.
            if traffic_model is not None and traffic_model[0] is not profiles[1]['car']:
                traffic_model=None
            overlay=traffic_model[1] if traffic_model is not None else None
            traffic_sources=traffic_model[2] if traffic_model is not None else ()
            connector_speeds=tuple((v or 0.)/3.6 for v in result.get('car_connector_speed_kmh',())) if optimized else None
            # GPS perturbations must compare the same public network
            # domain, not freeze the selected normal-radius projection.
            radii=tuple(result.get('gps_search_snap_domain_m',result.get('snap_domain_m',()))) if optimized else None
            key=('mixed',tuple(points),tuple(accuracy),modes,speeds,result['latitude'],result['longitude'],
                 result['travel_seconds'],result['optimal_latitude'],result['optimal_longitude'],result['optimal_travel_seconds'],connector_speeds,radii,tuple(result.get('car_start_walk_enabled',())),result.get('car_start_recovery'),traffic,overlay,traffic_sources)
            if self.uncertainty_key is not None and self.uncertainty_key[0] is self.graph and self.uncertainty_key[1]==key:
                return self.uncertainty_result
            data=mixed_preflight(profiles[1],points,accuracy,result,modes,speeds)
            if data['uncertainty_status']!='unknown':
                self.uncertainty_key=(self.graph,key)
                self.uncertainty_result=data
                return data
            if getattr(self,'_recheck_cache_only',False):
                data['uncertainty_status']='deferred_gps_change'
                return data
            started=time.monotonic()
            try:
                data=await self._executor_job(partial(estimate_mixed,cancel=self.search_cancel_probe(),optimize_car_snaps=optimized,connector_speeds=connector_speeds,snap_radii=radii,car_start_walk=result.get('car_start_walk_enabled'),recover_car_start=result.get('car_start_recovery',False),optimize_zone_target=result.get('zone_target_mixed',False),traffic_reference=traffic,traffic_overlay=overlay,traffic_sources=traffic_sources,zone_walking_graph=zone_graph,zone_approach_cache=zone_cache,open_node_index=profiles[2]),profiles[1],self.coverage(),points,accuracy,result,modes,speeds,self.settings['max_snap'])
            except SearchSuperseded: raise
            except Exception:
                _LOGGER.exception('Mixed GPS sensitivity failed; retaining nominal route')
                data.update(uncertainty_status='error',uncertainty_method='gps_mixed_static_scenarios')
            self._uncertainty_elapsed=time.monotonic()-started
            self.uncertainty_key=(self.graph,key)
            self.uncertainty_result=data
            self.log('UNCERTAINTY mixed elapsed=%.3fs status=%s',self._uncertainty_elapsed,data['uncertainty_status'])
            return data
        # Keep graph identity in the memo, not just id(graph), which can be reused.
        speeds = self.routing_speeds(points)
        key=(tuple(points),tuple(accuracy),speeds,result['latitude'],result['longitude'],result['travel_seconds'],result['optimal_latitude'],result['optimal_longitude'],result['optimal_travel_seconds'],result.get('snap_strategy'),tuple(result.get('snap_domain_m',())),result.get('zone_start_alternative'),not self.map_conflicting(),self.settings.get('car_target_recovery_m',500))
        if self.uncertainty_key is not None and self.uncertainty_key[0] is self.graph and self.uncertainty_key[1]==key:
            self.detail('UNCERTAINTY reusing estimate')
            return self.uncertainty_result
        fixed = 0 in speeds
        work = len(self.graph.edges) * (9 if fixed else len(points) * scenario_count(len(points)))
        # A new GPS snapshot may arrive before a large sensitivity run ends.
        # Do not spend that work twice in one refresh; do not cache a skipped
        # estimate, and explicitly retry it on the next normal refresh.
        if (getattr(self, '_recheck_cache_only', False)
                and (work > RETRY_SCENARIO_WORK or getattr(self, '_uncertainty_elapsed', 0.) > 1.)
                and len(self.graph.edges) <= scenario_edge_limit(len(points), fixed)
                and all(a is not None and a < 100000 for a in accuracy)):
            data = empty_estimate(accuracy, fixed=fixed)
            data['uncertainty_status'] = 'deferred_gps_change'
            if fixed:
                data['meeting_accuracy_m'] = ceil(accuracy[speeds.index(0)])
            self.log('UNCERTAINTY deferred after changed GPS snapshot; keeping nominal route')
            return data
        started=time.monotonic()
        self.detail('UNCERTAINTY begin: accuracy_m=%r',accuracy)
        try:
            data=await self._executor_job(partial(estimate,cancel=self.search_cancel_probe(),recovery_allowed=not self.map_conflicting(),
                zone_recovery_radius=self.settings.get('car_target_recovery_m',500)),self.graph,self.coverage(),points,accuracy,result,speeds,self.settings['max_snap'])
        except SearchSuperseded: raise
        except Exception:
            _LOGGER.exception('GPS uncertainty calculation failed; keeping valid nominal result')
            data=empty_estimate(accuracy, fixed=0 in speeds)
            data['uncertainty_status']='error'
        self._uncertainty_elapsed = time.monotonic()-started
        self.log('UNCERTAINTY done elapsed=%.3fs status=%s',self._uncertainty_elapsed,data.get('uncertainty_status'))
        self.uncertainty_key=(self.graph,key)
        self.uncertainty_result=data
        return data

    def reset_search_progress(self):
        """Clear per-search state, not the reusable map/cache diagnostics."""
        self.tile_progress = {'search_pending': False, 'search_exhausted': False,
                              'search_strategy': 'not_required',
                              'search_next_lower_seconds': None,
                              'search_next_relevant_lower_seconds': None}
        self.boundary_details = None
        self._fixed_progress = {}
        self._snap_recovery = None

    async def _calculate(self):
        # The routing context belongs to one calculation, not to the cache.
        self._routing_context = None
        self._traffic_meta={}
        self._traffic_was_paused=getattr(self,'_traffic_pause',False)
        self._traffic_pause=False
        try:
            return await self._calculate_snapshot()
        finally:
            self._routing_context = None
            self._snap_recovery = None
            self.reap_http_task()

    async def _calculate_snapshot(self):
        # Reap on every path; any failure survives as bounded tile metadata.
        # The worker has already committed any valid tile.
        self.reap_http_task()
        unassigned=[i for i,t in enumerate(self.trackers,1) if not t]
        if unassigned:
            self.reset_search_progress()
            self.last_points=self.last_result=self.last_accuracy=None
            return {**self.format_result(None,None,'waiting_for_sources','Select coordinate sources'),
                    'unassigned_source_slots':unassigned,'osm_data_status':'not_required'}
        try:
            points = self.positions()
        except ValueError as exc:
            self.reset_search_progress()
            self.last_points = None
            self.last_result = None
            self.last_accuracy=None
            ready = self.gps_readiness()
            self.detail('GPS waiting: %d/%d ready; %s', ready['gps_ready_count'], len(self.trackers), exc)
            return {**self.format_result(None, None, 'waiting_for_gps', str(exc)),
                    **ready, 'osm_data_status': 'not_required'}
        # Classify proximity before map loading or movement reuse: entry at
        # 10 m and exit beyond 15 m must not be hidden by the jitter filter.
        original_points = list(points)
        self._refresh_input = (tuple(original_points), tuple(self.gps_accuracy))
        original_speeds = self.model_speeds()
        if len(original_points) != len(original_speeds) or len(self.gps_accuracy) != len(original_points):
            raise ValueError('Physical source count mismatch')
        proximity, groups = self.make_groups(original_points,self.gps_accuracy,original_speeds)
        if groups is None:
            self.reset_search_progress()
            # Incompatible stationary locations cannot be solved by loading
            # more streets. Keep proximity membership for hysteresis only.
            self.last_points = original_points
            self.last_accuracy = list(self.gps_accuracy)
            self.boundary_details = None
            self.uncertainty_key = self.uncertainty_result = None
            try:
                await self.load_bookkeeping()
            except (OSError, ValueError, TypeError):
                _LOGGER.warning('Could not read cache diagnostics for stationary conflict', exc_info=True)
            data = {'trackers': self.trackers, **self.speed_metadata(), **proximity.metadata(),
                    **self.map_metadata(), **self.gps_metadata(),
                    'status': 'stationary_conflict', 'reason': 'No confirmed common stationary location (distance or GPS accuracy)',
                    'stationary_persons': [i+1 for i,v in enumerate(original_speeds) if not v],
                    'search_pending': False, 'search_exhausted': False, 'search_strategy': 'not_required',
                    'osm_data_status': 'not_required', 'input_gps_accuracy_m': list(self.gps_accuracy)}
            self.last_result = data
            return data
        # All members of an approximate shared start use the same route.
        # The slowest dominates the maximum arrival time; the faster members
        # still get their individual durations when the result is expanded.
        effective_speeds = tuple(min(original_speeds[i] for i in group) for group in groups.members)
        group_meta = {**groups.metadata(), 'effective_speeds_kmh':list(effective_speeds),
                      'stationary_persons': [i+1 for i,v in enumerate(original_speeds) if not v],
                      'fixed_target': 0 in effective_speeds}
        self.detail('PROXIMITY mode=%s physical_groups=%r max_pair_m=%.3f effective_accuracy=%r',
                 groups.mode, group_meta['routing_groups'], groups.diameter_m, groups.accuracy)
        movement = [distance(a, b) for a, b in zip(original_points, self.last_points)] if self.last_points is not None else None
        unchanged = movement is not None and self.source_positions_unchanged(original_points,self.last_points)
        accuracy_changed = self.gps_accuracy != self.last_accuracy
        same_groups = groups.members == self.previous_groups()
        same_speeds = ((self.last_result or {}).get('speeds_kmh') == list(original_speeds) and
                       (not hasattr(self,'car_modes') or (self.last_result or {}).get('travel_modes') == list(self.physical_modes())))
        unchanged = unchanged and not (self.last_result or {}).get('gps_snapshot_superseded')
        prev=self.last_result or {}
        same_traffic=tuple(prev.get('traffic_enabled',(False,)*len(original_speeds)))==self.physical_traffic()
        same_speeds=same_speeds and same_traffic and not self.mode_changed_since(prev)
        if any(self.physical_traffic()):
            expiry=getattr(self,'_traffic_expiry',None)
            due=expiry is not None and expiry<=self.traffic_clock()
            # Expiry requires a fresh calculation, not permission to download.
            # Once paused, stay cache-only until the routing inputs change.
            settled=(prev.get('traffic_reason') not in ('refresh_limit','snapshot_expired','osm_first')
                     and prev.get('traffic_status') not in ('pending','unavailable',None))
            self._traffic_pause=bool(unchanged and same_speeds and same_groups
                                     and not self.settings.get('traffic_refresh_stationary',False)
                                     and (getattr(self,'_traffic_was_paused',False) or settled))
            round_refresh=False
            round_state=getattr(self,'_layered_traffic_round',None)
            memo=getattr(self,'_layered_static_memo',None)
            if not self._traffic_pause and round_state is not None and memo is not None:
                from .multimodal_runtime import completed_traffic_round_needs_refresh
                round_refresh=completed_traffic_round_needs_refresh(round_state,memo[2],
                    getattr(self,'_traffic_run',None),getattr(self,'traffic_client',None),
                    self.settings,time.monotonic())
            # A completed comparison round owns its retry deadline.
            # Legacy traffic remains governed by its original reasons.
            round_wait=bool(round_state is not None and round_state.complete and not round_refresh)
            if due or (round_refresh and not self._traffic_pause):
                # Even in stationary cache-only mode expired observations
                # must be replaced by a current free-flow estimate, not
                # reused as if they were fresh. Permission remains paused.
                unchanged=False
            elif not self._traffic_pause and not round_wait and (prev.get('traffic_reason') in ('refresh_limit','snapshot_expired','osm_first') or (expiry is None and time.monotonic()-(self.last_compute or 0)>=60)):
                unchanged=False
        if groups.mode == 'co_located':
            self._traffic_expiry=None
            self.reset_search_progress()
            try:
                await self.load_bookkeeping()
            except (OSError, ValueError, TypeError):
                # Local GPS estimates remain available even if storage fails.
                _LOGGER.warning('Could not read cache diagnostics for local estimate', exc_info=True)
            if unchanged and not accuracy_changed and same_groups and same_speeds and (self.last_result or {}).get('status') != 'stationary_conflict':
                self.detail('PROXIMITY reusing local result (movement threshold)')
                data = {**self.last_result, **self.map_metadata(), **self.gps_metadata(),
                        'osm_data_status': 'not_required', 'search_pending': False,
                        'search_exhausted': False, 'search_strategy': 'not_required'}
                self.last_result = data
                return data
            data = {'trackers': self.trackers, **self.speed_metadata(), **group_meta,
                    **self.map_metadata(), **self.gps_metadata(), **local_result(original_points, self.gps_accuracy, groups,
                                                          tuple(CONNECTOR_KMH if mode=='car' else v for mode,v in zip(self.physical_modes(),original_speeds))),
                    'snap_connector_model':'not_required_local_estimate','traffic_status':'not_required' if any(self.physical_traffic()) else 'disabled'}
            self.last_points = original_points
            self.last_accuracy = list(self.gps_accuracy)
            self.last_compute = time.monotonic()
            self.last_result = data
            self.boundary_details = None
            self.uncertainty_key = self.uncertainty_result = None
            return data
        points = list(groups.points)
        try:
            validate_points(points)
        except ValueError as exc:
            self.reset_search_progress()
            self.last_points = self.last_accuracy = self.last_result = None
            return {**self.format_result(None,points,'not_available',str(exc)), **group_meta,
                    'input_gps_accuracy_m':list(self.gps_accuracy), 'osm_data_status': 'not_required'}
        self._routing_context = (groups, tuple(v/3.6 for v in effective_speeds))
        pbf_changed=await self.check_pbf_version()
        http_completed=getattr(self,'_http_ready_changed',False)
        self._http_ready_changed=False
        unchanged = unchanged and self.last_result is not None and not pbf_changed and not http_completed
        await self.load_cache(points)
        now = time.time()
        expired = self.map_expired(now)
        mode_key=self.static_mode_key(original_points,self.gps_accuracy,groups)
        memo=getattr(self,'_mode_result_memo',{}).get(mode_key)
        mode_switched=(self.mode_changed_since(self.last_result or {})
                       and not (self.last_result or {}).get('gps_snapshot_superseded'))
        if (mode_switched and not pbf_changed and not http_completed and not any(self.physical_traffic())
                and not expired and (not memo or memo[0] is not self.graph)):
            memo=self.restore_mode_snapshot(mode_key)
        if (mode_switched and memo and memo[0] is self.graph and not expired
                and not pbf_changed and not http_completed and not any(self.physical_traffic())
                and not self.map_conflicting() and not self.repair_pending(now)):
            self.last_points=original_points
            self.last_accuracy=list(self.gps_accuracy)
            self.last_compute=time.monotonic()
            self.last_result={**memo[1],**self.gps_metadata()}
            # Keep the original certificate/area, but refresh budget diagnostics.
            current=self.map_metadata()
            self.last_result.update({k:v for k,v in current.items() if k.startswith('overpass_') or k in ('fetch_failures','osm_pbf_status','map_age_hours','cache_age_hours','map_cache_expired','osm_data_age_hours','osm_data_status','tile_cache_total','tile_cache_size_bytes')})
            self.detail('DECISION exact static mode result reused')
            return self.last_result
        self.detail('DECISION accuracy_changed=%s current=%r previous=%r',accuracy_changed,self.gps_accuracy,self.last_accuracy)
        self.detail('DECISION movement_m=%r threshold=%s unchanged=%s cache_expired=%s prior_status=%s last_compute_age=%s', movement, self.settings['movement'], unchanged, expired, self.last_result.get('status') if self.last_result else None, 'not_calculated' if self.last_compute is None or self.last_compute == 0 else f'{max(0., time.monotonic()-self.last_compute):.1f}s')
        if unchanged and not accuracy_changed and same_groups and same_speeds and (self.last_result or {}).get('status') != 'stationary_conflict':
            # A successful request needs only the actual cooldown (15 s),
            # not an additional 30 s retry delay. Local step-limit work can
            # proceed even while HTTP is throttled.
            local_work = (str(self.last_result.get('reason', '')).startswith('Local search step limit')
                          or bool(self.last_result.get('multimodal_recovery_local_pending'))
                          or bool(self.last_result.get('multimodal_refinement_local_pending'))
                          or bool(self.last_result.get('joint_map_budget_deferred'))
                          or bool(self.last_result.get('uncertainty_local_pending')))
            provider=getattr(self,'pbf_provider',None)
            local_possible=provider is not None and getattr(provider,'status','') in ('available','ready','not_checked','tile_failed','outside_coverage') and getattr(self,'_pbf_ready',True)
            http_blocked=self.http_blocked(now)
            if http_blocked and not local_work and local_possible:
                local_possible=await self.local_retry_possible(points,provider)
            waiting_for_http = http_blocked and not local_work and not local_possible
            repair_pending = self.repair_pending(now)
            # A pending local search may still expand from disk without HTTP.
            pending_index=self.pbf_index_pending() and not self.last_result.get('within_tolerance')
            old_exhausted=pending_index and (self.last_result.get('search_exhausted') or self.last_result.get('status')=='search_area_exhausted')
            index_wait_reason=str(self.last_result.get('reason') or '').startswith('Waiting for local PBF index')
            waiting_for_index=pending_index and not repair_pending and not local_work and index_wait_reason
            # A failed/abandoned build may finish without changing readiness.
            # Do not retain a now-obsolete waiting-for-index reason.
            index_wait_ended=index_wait_reason and not pending_index
            stable = (not expired and not repair_pending and not local_work and not old_exhausted
                      and not self.last_result.get('search_pending')
                      and (self.last_result.get('within_tolerance') or self.last_result.get('traffic_map_model_within_tolerance') or self.last_result.get('traffic_geographic_sealed') or self.last_result.get('multimodal_search_satisfied') or self.last_result.get('multimodal_map_deferred') or self.last_result.get('traffic_map_deferred') or self.last_result.get('search_exhausted')))
            if (stable or ((waiting_for_http or waiting_for_index) and not old_exhausted)) and not index_wait_ended and self.last_result.get('uncertainty_status') != 'deferred_gps_change':
                self.detail('DECISION reusing previous result (movement/retry threshold)')
                data={**self.last_result,**self.map_metadata(),**self.gps_metadata()}
                if data.get('within_tolerance') and self.map_conflicting(data):
                    data['status']='provisional'
                    data['reason']=data.get('reason') or 'OSM tile versions conflict or references missing'
                if expired and self.cache:
                    data['search_pending'] = True
                    if data.get('within_tolerance') and not data.get('reason'):
                        data['reason'] = 'Map cache expired; using stored snapshot'
                # Retry a failed index write even when the route is reused.
                await self.save_active()
                if getattr(self,'_traffic_pause',False) and getattr(self,'_traffic_expiry',None) is not None and self._traffic_expiry<=self.traffic_clock():
                    # No new calculation or stale live ETA while stationary.
                    data.update(traffic_status='paused_or_cache_only',traffic_reason='cache_only',traffic_snapshot_expired=True,traffic_refresh_due=True)
                self.last_result=data
                return data
        self.last_points = original_points
        self.last_accuracy=list(self.gps_accuracy)
        self.last_compute = time.monotonic()
        self.tile_progress = {}
        result = None
        reason = None
        self.boundary_details=None
        try:
            result, checked, reason = await self.search_tiles(points, members=groups.members)
            if not self.cache or not self.covers(points):
                raise FetchDeferred(reason or 'Waiting for mandatory start tiles')
            fresh = not self.map_expired(time.time())
            if result is None:
                status = ('search_area_exhausted' if self.tile_progress.get('search_exhausted') and str(reason or '').startswith('Search area limit') else 'no_common_path')
                reason = reason or 'No common reachable point in loaded network (search limited)'
                if 'car' in self.physical_modes():
                    if getattr(self,'_traffic_meta',{}).get('traffic_reason')=='traffic_no_route' and (self.tile_progress.get('search_exhausted') or getattr(self,'_traffic_meta',{}).get('traffic_map_deferred')):
                        status='traffic_route_unavailable'
                    elif self.tile_progress.get('search_exhausted') and (self.tile_progress.get('snap_failed_sources') or self.tile_progress.get('gps_snap_network_pending')):
                        status='snap_unresolved'
                    elif self.tile_progress.get('joint_map_budget_deferred'):
                        status='provisional'
                    elif not (self.boundary_details or {}).get('graph_no_route') and status=='no_common_path':
                        status='provisional' if self.tile_progress.get('search_pending') else 'osm_search_incomplete'
            elif result['within_tolerance'] and self.map_conflicting():
                status = 'provisional'
                reason = reason or 'OSM tile versions conflict or references missing'
            elif result['within_tolerance']:
                status = 'optimal_model' if checked and result['optimality_gap_seconds']<=1e-8 else 'within_tolerance'
                # Optimality concerns the loaded snapshot, not its age.
                # Keep maintenance information independent of mathematical status.
                if not fresh:
                    reason = reason or 'Map cache expired; using stored snapshot'
                elif not self.tile_progress.get('search_pending'):
                    reason = None
            else:
                status = 'provisional'
                reason = reason or ('Map cache expired' if not fresh else 'Traffic matching limits local optimality' if result.get('traffic_geographic_sealed') else 'Search region needs expansion')
            self.detail('RESULT classification: has_result=%s boundary_checked=%s fresh=%s status=%s reason=%r', result is not None, checked, fresh, status, reason)
            data = self.format_result(result,points,status,reason)
            if any(self.physical_traffic()):
                if result is None: data.update(getattr(self,'_traffic_meta',{}))
                if result is not None:
                    # Model uses heuristic matching and asynchronous observations;
                    # never present map-model certification as live certainty.
                    if data.get('traffic_gps_recovery_assumed'):
                        data['within_tolerance']=False
                        data['traffic_joint_model_within_tolerance']=False
                        data['traffic_model_complete']=False
                        data['reason']='Alternative GPS projection; actual vehicle position uncertain'
                    data['traffic_map_model_within_tolerance']=data.get('within_tolerance',False)
                    data['traffic_model_within_tolerance']=bool(data.get('traffic_joint_model_within_tolerance') and not self.map_conflicting())
                    data['status']='provisional'
                    data['within_tolerance']=False
                    data['boundary_checked']=False
                    air=geometric_lower_seconds(points,self.routing_speeds(points),result)
                    rematch=data.get('traffic_rematch_lower_seconds')
                    global_lower=max(air,rematch) if rematch is not None and isfinite(rematch) and rematch<=data['travel_seconds']+1e-8 else air
                    if result.get('multimodal_joint_domain'):
                        global_lower=result['multimodal_global_lower_seconds']
                        chosen=None
                        data['traffic_bound_scope']='joint_recovery_continuous_geometric'
                    else:
                        joint=data.get('traffic_joint_lower_seconds')
                        local=data.get('traffic_local_lower_seconds')
                        chosen=None if data.get('traffic_gps_recovery_assumed') else max((v for v in (joint,local) if v is not None and isfinite(v) and 0<=v<=data['travel_seconds']+1e-8),default=None)
                        data['traffic_bound_scope']='frozen_matched_model' if chosen is not None else 'global_static_or_geometric'
                    data['traffic_global_lower_seconds']=min(data['travel_seconds'],global_lower)
                    data['lower_bound_seconds']=min(data['travel_seconds'],chosen if chosen is not None else global_lower)
                    data['optimality_gap_seconds']=max(0.,data['travel_seconds']-data['lower_bound_seconds'])
                    preserve_proof_publication(data,result)
                    data['reason']='Alternative GPS projection; actual vehicle position uncertain' if data.get('traffic_gps_recovery_assumed') else reason or 'Traffic estimates; live optimality not certified'
                    data['held_previous_point']=False
            if result is not None:
                if 'traffic_green_nominal_individual_seconds' in result:
                    apply_green_eta(data,result,groups)
                if result.get('snap_strategy') == 'time_optimized':
                    data['bound_scope'] += '_joint_recovery_continuous_geometric' if result.get('multimodal_joint_domain') else '_finite_attachment_domain'
                    if result.get('snap_recovery_uncertain'):
                        data['reason']='Expanded mobile GPS snap recovery; position and connector uncertain'
                        data['status']='provisional'
                        data['within_tolerance']=False
                        data['boundary_checked']=False
                        data['traffic_model_within_tolerance']=False
                        data['traffic_joint_model_within_tolerance']=False
                    for key in ('car_start_snap','car_target_snap','car_start_walk_seconds','car_target_walk_seconds','car_start_snap_correction_seconds','car_start_walk_enabled','car_drive_seconds','snap_domain_m','gps_search_snap_domain_m','gps_free_snap_m','snap_candidate_counts','snap_target_candidate_counts','car_connector_speed_kmh'):
                        if key in data: data[key]=groups.expand(data[key])
                    if result.get('multimodal_joint_domain'):
                        for key in ('multimodal_reference_modes','multimodal_selected_snap_domain_m','multimodal_search_snap_domain_m',
                                    'multimodal_position_hypothesis','multimodal_assumed_gps_correction_m'):
                            if key in data:data[key]=groups.expand(data[key])
                    if 'car_drive_seconds' in data:
                        data['car_drive_seconds']=[max(0.,t-a-b-c) if m=='car' else 0. for t,a,b,c,m in zip(groups.expand(data['individual_seconds']),data['car_start_walk_seconds'],data['car_target_walk_seconds'],data.get('car_start_snap_correction_seconds',[0.]*len(self.trackers)),self.physical_modes())]
                if result.get('snap_strategy')=='zone_target_optimized':
                    data['bound_scope']+='_finite_zone_attachment_domain'
                    for key in ('zone_target_walk_seconds','snap_domain_m'):
                        if key in data: data[key]=groups.expand(data[key])
                if result.get('snap_strategy') == 'alternative_local':
                    data['bound_scope'] += '_selected_snaps'
                    data['reason'] = data.get('reason') or 'Nearest snap disconnected; alternative within configured snap radius selected'
                if result.get('walking_snap_recovered'):
                    data['bound_scope']+='_selected_walking_snaps'
                    data['reason']=data.get('reason') or 'Nearest walking snap disconnected; alternative selected'
                data.update(await self.uncertainty(points,result,groups.accuracy))
                if 'uncertainty_hypothesis_seconds' in data:
                    data['uncertainty_hypothesis_seconds']=groups.expand(data['uncertainty_hypothesis_seconds'])
                # The solver works with effective sources; HA exposes all physical
                # individuals. Members of a group share the route length.
                for key in ('individual_m', 'snap_m', 'snap_clearance_m', 'route_geometry'):
                    if key in data:
                        data[key] = groups.expand(data[key])
                if 'car' in self.physical_modes():
                    data['individual_seconds']=groups.expand(data['individual_seconds'])
                    data['bound_scope'] += ('_layered_finite_transfer_model' if result.get('multimodal_model') else
                                            '_car_traffic_estimate' if any(self.physical_traffic()) else '_car_static_shared_road_model')
                else:
                    data['individual_seconds'] = [d/(v/3.6) if v else 0. for d,v in zip(data['individual_m'],original_speeds)]
                data['individual_minutes'] = [round(t/60,2) for t in data['individual_seconds']]
                if groups.mode == 'grouped_network':
                    data['bound_scope'] += '_grouped'
                if 0 in effective_speeds:
                    data['bound_scope'] += '_fixed_target'
        except SearchSuperseded:
            raise
        except ValueError as exc:
            self.detail('Calculation unavailable: %s',exc)
            data = self.format_result(None,points,'not_available',str(exc))
        if 0 in effective_speeds:
            anchor = effective_speeds.index(0)
            data.update(latitude=points[anchor][0], longitude=points[anchor][1],
                        meeting_accuracy_m=ceil(groups.accuracy[anchor]) if groups.accuracy[anchor] is not None else None)
        data.update(group_meta)
        data['input_gps_accuracy_m'] = list(self.gps_accuracy)
        self.last_result = data
        return data
