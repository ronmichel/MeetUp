# MeetUp — Home Assistant integration

![MeetUp](custom_components/meetup/brand/icon.png)

MeetUp calculates a time-optimal common meeting point for two to four Home Assistant
`person`, `device_tracker` or `zone` entities on pedestrian paths or car-accessible roads from OpenStreetMap. Each
person has a native Stationary / Walking / Car / Taxi select, plus an optional per-car/taxi
Use traffic information switch. Routing stays local on OSM; optional TomTom Flow observations
modify directed car travel time estimates.
Routes are computed locally. Missing map tiles are generated from an optional
local OSM PBF extract or fetched from Overpass, then stored in a shared
permanent compressed cache shared by compatible map source configurations.

## Installation

### Install with HACS (custom repository)

1. Open HACS in Home Assistant and select the three-dot menu → **Custom repositories**.
2. Enter `https://github.com/ronmichel/MeetUp` and select **Integration** as the category.
3. Add the repository, open MeetUp in HACS and select **Download**. Prefer a published release over the development branch.
4. Restart Home Assistant, then go to **Settings → Devices & services → Add integration** and search for **MeetUp**.

[![Open MeetUp in HACS](https://my.home-assistant.io/badges/hacs_repository.svg)](https://my.home-assistant.io/redirect/hacs_repository/?owner=ronmichel&repository=MeetUp&category=integration)

No credentials or local map data are bundled. Updates through HACS preserve the integration's configuration and persistent caches unless explicitly removed. This is a custom repository, not a claim of inclusion in the default HACS catalog.

### Manual installation

The integration domain is `meetup`. Version 0.6.1 supports 2, 3 or 4 coordinate sources.
Version 0.4.0 is intended for a fresh configuration. No migration of older
entries is provided. Follow the clean-install steps below.

1. For a clean install only: if installed, remove the old MeetUp or Treffpunkt OSM config entry in Home
   Assistant (Settings → Devices & services) before replacing its component
   folder. Save any desired configuration or history first. Removing an entry
   also deletes its stored tile cache and budget. Do not use deletion as a
   means of bypassing public Overpass usage limits.
2. Copy `custom_components/meetup/` from the archive into your Home Assistant
   configuration directory's `custom_components/` folder.
3. Restart Home Assistant. Add the integration by searching for **MeetUp**.
4. Choose a name and configure all general routing settings on one page.
   No source needs to be selected during setup. The initial count is two; change it with the native count entity.
5. Open the MeetUp device and assign each **Coordinate source** select entity to a
   distinct `person.*`, `device_tracker.*` or `zone.*`. The `__unassigned__` option
   clears a slot. MeetUp waits until all configured sources are available.
   The options form changes tolerances, intervals, cache and network limits. Set individual walking speeds with the native number entities.

Local branding is supported by Home Assistant 2026.3 and later: the included
`brand/icon.png` (256×256) and `brand/icon@2x.png` (512×512) are transparent PNGs
and need no extra frontend code, web server, or separate brands repository.
Entity icons remain native Material Design icons. On earlier HA versions the
brand icon may not appear. See
https://contributors.home-assistant.io/blog/2026/02/24/brands-proxy-api/.

## v0.6.1 — Routing regression hotfix

Restores modeled traffic speed ceilings (except explicitly unrestricted motorways), distinguishes evaluated OSM fallback from missing traffic evidence, and preserves actionable traffic errors. Restores strict Car selection of the longest local public network within the configured comparison radius. Strengthens the Taxi walking-egress heuristic and limits speculative map expansion without claiming global optimality. See [release notes](RELEASE_NOTES_0.6.1.md).

## v0.6.0 — Routing semantics and production readiness

Car assumes an existing vehicle position on a suitable public road, with an uncharged GPS correction. Taxi compares walking and vehicle occupancy hypotheses, including pure-mode references and optional access/egress walking. Missing traffic observations use free-flow ETA costs and are explicitly marked incomplete; verified bounds remain separate. Regional recovery, continuous transfer refinement and GPS sensitivity can continue over bounded refresh slices. Loaded-model and conditional map-extension bounds do not certify an unrestricted global optimum. See [release notes](RELEASE_NOTES_0.6.0.md).

## Multimodal Taxi routing (0.5.0 — field-test release)

Taxi now optimizes a pedestrian-network access leg, a directed car leg and a pedestrian-network egress leg jointly, and may choose a walking-only itinerary. Longer walks can be preferable when they save more driving time. The existing walking-only and strict Car-only solvers are retained. The layered model uses finite legal transfer candidates and continuous terminal optimization where supported, with staged GPS recovery, frozen traffic observations, adaptive coverage and GPS sensitivity. Unverified traffic estimates remain provisional or hidden; local traffic optimality does not imply a globally certified optimum under map rematching. No public transit routing is included yet. This release is intended for controlled Home Assistant field testing. See [development notes](docs/multimodal-development.md) and [release notes](RELEASE_NOTES_0.5.0.md).

The following older snap-recovery section describes the pre-0.5.0 Taxi model and remains relevant to legacy strict Car behavior where applicable.

## Time-optimized car snap recovery (0.3.32)

The per-source **Taxi** mode enables the former mixed-routing behavior. In Taxi mode, car routes minimize walking access time plus directed driving and fixed-target walking egress time. In Car mode, the closest eligible public road projection in the largest connected public car-road component of the loaded graph is used, independently of destination, traffic and travel time. Private driveways and parking aisles are not GPS start candidates. The GPS correction contributes neither time nor route distance; the offset remains diagnostic and GPS sensitivity re-snaps perturbed positions. For a strict GPS driver with traffic enabled, sensitivity uses the pinned nominal matched costs without further API calls (or a labeled static delta if no overlay is available). Only the GPS-time difference from the nominal center is applied to the published ETA. If no eligible road is found in the normal radius, the configured GPS recovery cap may extend the search even if the reported accuracy is smaller. Competing open components prevent certification until resolved. This is a loaded-OSM network model, not a guarantee about unmapped private roads or the true road occupied by the driver. Target attachment remains independent of the Car/Taxi selection. For a fixed zone, every applicable profile compares legal target attachments; walking-only groups use one reverse search seeded with all eligible target connectors. Mixed mobile meetings still use shared eligible roads, not arbitrary pedestrian-only meeting points. Walking connectors are modeled using the driver's
configured walking speed for both connectors. The target coordinate remains
unchanged. Every permitted normal-radius attachment competes on total time.
The finite candidate domain comprises mapped edge projections, endpoints,
applicable closure boundaries and independently revalidated previous successful
attachments. This is a model of unobstructed mapped straight-distance walking
connectors, not a separate pedestrian-network itinerary or a guarantee of
parking or the continuous optimum at every point along a road.

If the normal-domain route is infeasible, the mobile radius is increased by
reported GPS accuracy, capped by `car_gps_recovery_m` (default 500 m,
range 0–1000 m). The independent fixed-target radius can grow to
`car_target_recovery_m` (default 500 m, range 0–3000 m); zero disables that
extension and the normal radius is never reduced. Both are integration-wide settings.
Recovery also applies when traffic closures disconnect the normal model, with
the same pinned traffic observations and quota. Unreachable normal snaps do
not by themselves prove disconnection. Geographic certification covers the
entire modeled snap domain; the traffic upper witness uses the actual chosen
attachments. An expanded mobile attachment is an estimate, whereas an exact
fixed zone with an extended target domain can still be model-certified.

The status sensor exposes `car_start_snap`, `car_target_snap`,
`car_start_walk_seconds`, `car_drive_seconds`,
`car_target_walk_seconds`, `car_connector_speed_kmh`,
`snap_domain_m`, `snap_recovery_expanded`, `snap_recovery_uncertain`
and candidate/reachable-state counts. Coordinates are not included in exported
safe diagnostics. Larger domains can require additional map and traffic work.

## Source lifecycle hardening (0.3.31)

Mobile walking speeds and car/stationary/traffic preferences survive unassigned
slots and fixed zones, including HA restarts. The actual speed of a zone is
always zero. A new selection cannot assign every slot to a zone. Incomplete
source assignments have a slot-specific diagnostic. Native selects use the
config-entry update listener as the single source-change path.

Unload stops the source/mode refresh loop, invalidates the HTTP generation
and cancels and drains outstanding HTTP, prepared-snapshot and mode tasks
before returning. A cancelled HTTP request can finish persisting its budget.
Removing the final configured entry also removes unused shared raw tile data;
unloading or changing sources does not clear it. The original PBF is untouched.
Graph construction and GPS sensitivity scenarios support cooperative cancellation
at checkpoints. Large individual noninterruptible operations may still finish.

New setups default to `raster_first`. Existing explicit `hybrid` selections
are preserved; change Traffic strategy in advanced options to use raster-first.
Already-valid vector observations may be reused without a new raster request.
No configuration or cache migration is required.

## Dynamic sources and traffic performance (0.3.30)

Each coordinate slot has a native Home Assistant `select` entity, not a separate
`input_select` helper. The selected value is an entity ID, and the source's friendly
name is exposed as an attribute. Source assignments survive restarts and may be
changed in either the device UI or an automation using `select.select_option`.
Switching between zones, people and device trackers does not reload the entry.
Existing selections are retained when upgrading; no configuration migration is needed.

Sensor and switch unique IDs remain tied to the slot, rather than the selected source.
Their integration-provided names follow the selected source's friendly name; a
user-defined name or entity ID is not overwritten. Since 0.3.41, newly registered
sensors and switches have generic, language-independent default entity IDs:

| Entity | Default ID (slot 1) |
| --- | --- |
| Individual travel time | `sensor.meetup_travel_time_1` |
| Route distance | `sensor.meetup_route_distance_1` |
| Departure status | `sensor.meetup_departure_status_1` |
| Departure delay | `sensor.meetup_departure_delay_1` |
| Departure time (optional) | `sensor.meetup_departure_time_1` |
| Source mirror | `device_tracker.meetup_coordinate_source_1` |
| Coordinate source | `select.meetup_coordinate_source_1` |
| Travel mode | `select.meetup_travel_mode_1` |
| Traffic mode | `switch.meetup_traffic_mode_1` |

Slot numbers run from 1 to the configured source count. The shared sensors use
`sensor.meetup_meeting_time`, `sensor.meetup_meeting_time_uncertainty`,
`sensor.meetup_status` and `sensor.meetup_meeting_timestamp`. Existing registered
entity IDs remain unchanged (including custom names and dashboard references).
Rename existing IDs once in the HA entity settings if desired, or use these
defaults on a fresh setup. HA adds collision suffixes if necessary for multiple
configurations. Unique IDs, stored preferences and cache formats are unchanged.
 A zone always represents its
exact centre and is stationary, regardless of the saved mobile mode. Returning to
a mobile source restores the slot's mobile preferences. Duplicate sources and
MeetUp's own generated positions are excluded; unassigned or unavailable sources
cannot produce a misleading meeting result.

A source or speed change invalidates the current route, schedule and proof, but
retains usable map tiles, compiled profiles, shared traffic data and compatible
geometric matching. Worker loops check a cancellation token. Partially evaluated
traffic overlays are not published. Completed exact segment assignments may be
reused; new observations still respect their HTTP TTL and closure/speed values.

The configurable geometry cache defaults to 32 MiB (0 disables it; maximum
128 MiB), with a separate 65,536-entry cap. These are estimated cache bytes, not
a process-wide RAM limit. Compact records preserve full floating-point fractions.
Only segments with an unchanged candidate domain and exact directed OSM edges
transfer across graph rebuilds. Existing batch hits are protected from eviction
during matching. New diagnostics report cache hits, misses, evictions, transferred
segments, nominal and upper/lower proof solve times.

Up to three already-required first-choice traffic tiles can overlap their HTTP
requests. The shared account lock, durable quota reservation, 250 ms request-start
spacing, per-search request cap and aggregate network-time accounting are retained.
Low remaining budgets and fallback formats use sequential requests; the pipeline
does not authorize extra tiles. Real-world acceleration depends on latency,
cache reuse and graph size.

## Reliability and performance audit (0.3.26)

Partially closed roads now include reachable closure boundaries in the snap
candidate domain. Fresh Traffic responses stay pinned through decoding and the
current search; the shared cache still respects HTTP TTL. HTTP deadline and
network time accounting are separate from decoding and solver CPU. Long road
segments have a conservative matching fallback. Invalid or incomplete PBF
extents cannot certify map coverage. Runtime person-source feedback is rejected.

Append-only clean OSM merges, selected mobile walking distance labels and
vector observations can be reused. Unsafe changes fall back to full rebuilding
or solving. Continuous minimax uses exact lower envelopes when beneficial.
Prepared static graphs may be saved even when Traffic is enabled; verified
record fingerprints and merge metadata accelerate warm restores. Slotted
records and byte limits reduce optional cache/payload growth. These are not a
hard process-wide memory cap. No additional runtime packages are required.

Compatible raw map tiles are now stored under `.storage/meetup.shared.tiles/`.
Public Overpass providers can share; custom endpoint pools and distinct local
PBF sources are isolated. Clearing a cache protects the active keys of other
loaded entries. Per-entry graph snapshots and budgets remain separate. No old
per-entry raw-cache migration is performed. The derived PBF index is rebuilt
on demand (schema 3); the original extract is unchanged. Expect initial
re-extraction/downloads when upgrading. Existing config entries need no migration.

The offline audit and its limitations are documented in
[DEVELOPMENT_AUDIT_0326.md](DEVELOPMENT_AUDIT_0326.md). Dynamic car/mixed
shortest paths, comprehensive RAM accounting and live HA/TomTom/long-duration
validation remain future work. Synthetic benchmarks do not show a speedup in
every scenario; the release is not a guarantee of real-world optimality.

## Fixed-target performance (0.3.24, development)

Static car-only searches construct only the driving graph on map expansion;
walking and traffic routes reconstruct the necessary profiles before solving.
Provisional fixed-target routes retain the exact target and stationary ETA.
A consistent geodesic A* heuristic accelerates static fixed-target routing,
with a conservative unsettled-state attachment bound and the unchanged
map-coverage certificate. Traffic and alternative-snap searches retain the
reference Dijkstra path. A conservative two-sided attachment bound uses the
known prefix and a turn-relaxed known suffix, with spherical box distances
for the unknown middle. It only strengthens the global bound and never
eliminates cells by heuristic rank. Spatial index append uses a balanced
immutable forest; large fixed-target expansions may batch up to 16 local cells.
Two independent certified local PBF mode snapshots can be restored when all
input coordinates, accuracy, mode and the source version still match, within
a bounded RAM budget. Certified static maps with at least 5,000 edges may
also produce a background compiled graph snapshot in a separate disposable
`prepared-v1` cache (one file each for walking/car/mixed, at most 32 MiB per
file). It includes exact directed arcs, restrictions, obstacle geometry and
already-built spatial trees. The exact raw record SHA-256 and integration
version select the snapshot; a payload checksum and bounded explicit binary
reader detect corruption. A miss always rebuilds from ordinary OSM tiles.
Writes are throttled, require a stable graph, and do not delay route publication.
Only bounded snapshots (at most 500,000 graph edges) are prepared. Unchanged
walking edges and mapped obstacle geometry are reused exactly on append;
missing prior obstacle references force a rebuild. No migration is performed
and no PBF re-indexing is required.

## Retry and sensitivity hardening (0.3.23)

Static mixed GPS sensitivity uses a shared eligibility check, so a skipped
large-map or invalid-accuracy estimate never schedules a pointless retry.
Identical scenario tuples reuse their solved costs, while logical scenario
counts remain unchanged. A running PBF index build no longer causes repeated
unchanged blocked searches; completion, failed builds and changed inputs
still allow a new evaluation. A superseded mode aborts before the GPS retry.
Held-point results are not cached across mode changes. Intermediate static
car routes show unknown sensitivity until evaluated. Omitted fallback fields
preserve the saved choice (automatic for new configurations); enter `off`
or explicitly submit an empty value to disable fallback. All-zone configurations
remain valid, with distinct fixed targets reported as conflicts.

## Fixed zone sources (0.3.21–0.3.22)

Choose a Home Assistant `zone.*` alongside `person.*` or `device_tracker.*`.
The configured centre is a fixed target, regardless of occupancy, radius,
or time since the last zone update. As of 0.3.30 the native source selects change these assignments live.
The walking speed number is available only for active mobile or unassigned sources. Zone mode controls
are unavailable and cannot change the fixed mode; their IDs are retained
for compatibility if a mobile source is selected later. Even sub-threshold
zone-centre edits trigger a new calculation. If the centre changes again during
a bounded retry, the superseded fixed target is not published. Distinct configured zone centres
cannot be merged into one stationary target. All guarantees are for the
configured coordinates and routing model, not the real-world zone boundary.

## Consistent proximity and departure advice (0.3.20)

Only a co-located result may publish `already_together` for mobile sources.
A short network route still says `leave_now` with zero delay; no absolute
timestamps are generated for routes up to 60 seconds. Stationary conflicts
mean that a shared stationary anchor cannot be established under the existing
distance and GPS-accuracy rules, not necessarily that people are physically
apart. No change to grouping thresholds, route costs or certificates.

## Car-mode performance (0.3.19)

Keep existing XYZ13 OSM cells and independent TomTom traffic zoom. Static mixed
routes can publish a provisional result immediately; certification continues.
Clean unchanged mixed-source map snapshots can extend walking and car profiles
using exact old-object checks. Turn restrictions are rebuilt and changed
exclusions force a cold car rebuild. Spatial geometry and profile indexes reuse
only verified prefixes. Mode generation is checked between expansion steps.
The graph-ranked frontier may use smaller batches; no candidate is excluded by
a heuristic. In static mixed routing, a sealed walking source restricts the
possible meeting domain to conservative spherical boxes of its reachable known
road portions. A first-unknown-attachment bound for cars may then be tightened,
without excluding any possible improvement. The new bound requires full snap
radius coverage and is disabled for traffic overlays and alternative snaps.
Previously certified per-mode cell sets are persisted as warm-start hints;
every reused area must still be re-evaluated for current sources and costs.
SQLite way/node lookups are batched in bounded groups; adjacent requested
cells share a single read transaction while retaining their own coverage and
response limits. Static mixed GPS sensitivity is evaluated only on small maps
within a separate work budget; large maps keep the nominal route without an
expensive sensitivity run. At that release, traffic uncertainty was explicitly unsupported; current strict-GPS car traffic sensitivity is described above. Exact static results can be
reused across a mode toggle only when the graph, source positions, accuracies,
groups and speeds still match and the final GPS snapshot was verified. The CI
also compares a synthetic residential-grid car switch against the PR base. New timing/counter attributes distinguish graph construction,
mixed solving, disk-cache reuse and PBF generation.

## Additional production hardening (0.3.19)

Accept quantized zero-length flow segments without inventing a road observation;
reject malformed commands and out-of-range coordinates. Near-unity relative
speed overshoot (up to 0.0001) is capped to the existing free-flow model;
grossly invalid observations remain errors. Failed setup releases the shared
traffic registration. PBF index metadata is synchronized without locking the
long index build, and successful rebuilds reset obsolete tile-failure cooldowns.
Current-version PBF tiles do not need periodic recompression; actual OSM
snapshot freshness remains independently reported. Optional expert fields may
be cleared. GPS retry preserves unpublished HTTP failure notices. Large
certified graphs release raw comparison indexes (cold rebuild on later
expansion); walking/car profiles share raw reference indexes on smaller maps.

## Repository and release hardening (0.3.18)

No routing, traffic, cache-format or configuration-schema changes. The project is
distributed under the [MIT license](LICENSE). Automated checks cover the
published test fixtures, Python 3.12–3.14, version consistency, HACS, Hassfest,
and credential scanning. See [Actions](https://github.com/ronmichel/MeetUp/actions)
for actual results; successful offline tests are not a guarantee of live HA compatibility.

Report reproducible issues using the issue templates. Read [SECURITY.md](SECURITY.md)
before reporting vulnerabilities or sharing diagnostic output.

## Production hardening and offline fault simulation (0.3.17)

* PBF source readiness is cleared when the source or coverage sidecar becomes
  invalid. Transient SQLite failures never delete an index; confirmed SQLite
  corruption permits removal only if the file identity still matches.
* The shared TomTom budget owner remains registered while an outstanding
  request finishes during an unload/reload, preventing a second concurrent
  ledger for the same key.
* Malformed MVT fields, geometry and invalid traffic values and malformed PNG
  chunk structures are rejected, not treated as valid missing traffic coverage.
  Valid empty MVT and partial vector coverage still use the existing OSM fallback.
* Deep malformed JSON is handled as invalid input; Overpass server-controlled
  response text and exception URLs are no longer echoed in error messages.
  Debug logs still contain actual routing coordinates and may contain local
  filesystem details; treat them as private.
* Added reproducible randomized mathematical tests, corruption tests and I/O
  fault injection in `tests/test_production_audit_0317.py`.

No PBF index rebuild, tile migration or configuration change is required.

The offline tests do not replace live Home Assistant acceptance testing.

## HTTP notice expiry and local PBF precedence (0.3.16)

* A background HTTP failure notice expires at `max(now + 60, next_fetch)`
  when reaped. Returning to the same tile after expiry can retry immediately;
  the separate per-tile one-hour conflict repair cooldown is unchanged.
* A usable local PBF tile (or eligible newer cached Overpass tile) takes
  precedence over a prior HTTP failure. Successfully resolved local notices
  are discarded, including after successful local batch writes. An explicit
  Overpass repair still bypasses local extraction. When no local result is
  usable, an unexpired notice is delivered before network deferral checks.
* No cache migration, index rebuild or settings change is needed.

## Background HTTP completion and regional retry reuse (0.3.15)

* A completed background HTTP task is released at the start/end of a calculation
  (and before a download), independently of error delivery. One-shot notices
  are keyed by tile, contain only error text and small metadata, and are capped
  at 32 entries. Since 0.3.16, notices expire at the later of 60 seconds after reaping or the Overpass pool retry deadline. Old cache generations are
  discarded; explicit clear-cache also clears the notices. A download for a
  different tile cannot consume the original error.
* Actual failed conflict repairs enter the existing per-tile 3600-second
  cooldown even if a subsequent calculation does not request that tile.
  Ordinary budget/cooldown deferrals retain their `FetchDeferred` semantics
  and do not start a conflict cooldown. The original error is reported when
  the affected tile is relevant again. `osm_download_failed` takes priority
  over the cooldown caused by a reported failure, with the retry deadline
  still available in the existing diagnostics.
* All `Search area limit...` exhaustion reasons classify as
  `search_area_exhausted` when there is no common route in the loaded map.
* When HTTP is blocked and inputs are unchanged, the decision to resume local
  work checks geographic PBF coverage of the seed cells and the reusable
  working set/frontier, in the executor. A remote region entirely outside the
  extract can reuse its previous result; nearby border searches can still
  proceed locally. This is a conservative coverage check, not a new proof of
  routing optimality. The provider's global readiness is unchanged.

No PBF index rebuild, cache migration or config entry changes are required.

## Worker/cache consistency and stable car working sets (0.3.14)

* Background Overpass tasks commit the durable tile and replace any active RAM
  record under the maintenance lock. The graph is rebuilt on the next refresh
  if its tile signature changed. Completed tasks contain only completion
  metadata (not raw OSM objects) and are reaped at the start of every snapshot,
  including map-free and GPS-unavailable snapshots. Cache clear generation
  checks remain in place.
* The HTTP worker reserves its own in-flight slot. Pool cooldowns reflect real
  response/retry deadlines, not in-flight HTTP timeout estimates. The new
  `overpass_download_pending` field distinguishes pending downloads from real
  cooldown/budget blocks; request and byte accounting remain unchanged.
* Offline local batches compare cached Overpass data with the ready PBF index's
  actual OSM timestamp before extracting a tile. Fresher cached Overpass data
  is reused within the online area cap, and skipped when it cannot fit. It is
  not repeatedly extracted from the older PBF. Older cached data may be replaced
  by a newer local snapshot. Batch counters include offline disk cache hits.
* Provisional walking progress is published only if no route is currently
  available; it includes relative departure status/delay for every source but
  no absolute schedule timestamps until the final result is revalidated.
* An active car window is not trimmed just because starts move 1.5 km. A live
  trim requires a reduction of the maximum inter-source distance to at most
  half its peak since the last trim, by at least 3 km, in addition to the
  existing movement and retained-cell/coverage checks. Cold-start trimming,
  distant-region handling and hard area limits remain unchanged.
* PBF path resolution and media mount probing happen in the executor. Existing
  index path hashes remain compatible. A tile outside the polygon no longer
  changes the provider's global availability. Performance counters and the
  download-pending flag are available in the diagnostic export.

No PBF rebuild, cache migration or setting changes are required. The exact
append-only graph prefix check is retained: reordering fails closed to a cold
build so barrier terminal IDs and routing tie-breaking remain deterministic.

## Consistent vector/OSM fallback (0.3.13)

When every vector tile touching a directed OSM edge has been decoded, absent
traffic observations are assigned the static directional OSM cost, whether
there is no match at all (`unmonitored`) or only part of the edge is matched.
All accepted measured rates and confirmed closed fractions are preserved.
Large gaps are labeled `vector_fallback`; `vector` retains the historical
label for fully observed edges and small explicit gaps. Neither gap length
nor coverage percentage limits admission to the conditional model anymore.
`traffic_path_vector_observed_m` excludes fallback fractions;
`traffic_path_osm_gap_fallback_m` includes all traversed vector gaps, not just
small ones. Entire unmonitored stretches are reported separately in
`traffic_path_m_by_state`. `partial_vector` remains unresolved evidence, not
an absent observation (e.g. some required vector tiles are missing). Genuine
matching conflicts or unusable reports are not converted to fallback.

Both the optimistic and feasible route use the same defined fallback costs.
No extra raster download is needed to complete a fully evaluated vector
edge. Raster-first/hybrid still use green intervals when vector tiles are not
available and refine real uncertainties. Actual traversals and valid snap/stop
support determine path completeness, not unused reverse directions. The
conditional joint map/traffic certificate and its tolerance are unchanged;
`traffic_verified` remains false. No PBF index or OSM cache changes required.

## Traffic refinement and local working sets (0.3.12)

* `traffic_path_model_complete` describes the selected path (including its
  chosen snap/stop support) separately from the strict optimality certificate.
  `traffic_optimality_unproven` is used when that route is modeled but the
  joint bound is not established. API, expiry and map blockers retain priority.
* In 0.3.12 the optimistic route directed extra raster requests to gaps in
  vector coverage. Since 0.3.13, fully evaluated vector edges instead use
  explicit OSM fallback for all gaps. Verified green raster can still bound
  missing-vector-tile evidence, retaining observed rates and directions.
* The DEBUG log includes a bounded list of uncertain arcs on the optimistic
  witness (OSM way, edge, direction, fractions, aggregate arc cost bounds).
  The status sensor and diagnostics export aggregate witness states and
  coverage, not route geometry or OSM IDs.
* With a ready PBF and fully covered seed cells, a disproportionately large old
  active footprint may be reduced to cached corridor cells plus a one-cell
  halo before disk reads/graph construction. This does not delete any tile;
  regular frontier expansion and proofs remain in effect. A 1.5 km movement
  hysteresis prevents repeated shrinking on minor GPS changes (0.3.14 also requires
  substantial trip-scale contraction for live car trimming). No shrink on
  outside/border seeds or when the provider is unavailable.
* Car/traffic map expansion uses the existing local 4–8 tile batch mechanism;
  adaptive batch size now follows the actual map-priority witness. Car profile
  reconstruction is still full when the graph changes. The startup log now
  includes the version and the search log includes PBF readiness and modes.

No PBF index rebuild or cache migration is required.

## Local search performance (0.3.11)

Existing PBF indexes and tile caches remain compatible. No re-indexing is required
for this upgrade. The local search uses a speculative connecting corridor and
adaptive batches of four to eight local tiles, rather than rebuilding and solving
a graph after each tile. The corridor is a priority heuristic, never an exclusion
or optimality certificate. The configured area limits, OSM access filters and
mathematical stopping conditions still apply. HTTP fallback remains budgeted and
sequential. Cache-only GPS rechecks may generate local tiles but do not fetch HTTP.

For consistent append-only PBF snapshots the walking graph can reuse prior edges,
geometry and spatial subtrees. Changed or conflicting source objects fall back
to a full reconstruction. Alternative snaps can be reused after a conservative
stability proof; otherwise recovery is re-evaluated. Static walking refreshes
can publish a revalidated provisional meeting point while certification continues;
since 0.3.14 this is only done if no route is published and includes relative
departure advice, but not absolute timestamps. The car profile is still rebuilt
and traffic certification remains unchanged. See `search_evaluations`,
`local_search_batches`, `local_search_tiles_added` and `search_strategy` in diagnostics.

Offline benchmark (prepared PBF index, cold tile cache): 156,602 source nodes,
44,701 ways, 21.24 km separation: 12.05 s (0.3.10: 242.65 s, identical reported meeting point and travel time); 225,722 source nodes, 64,441 ways,
21.19 km separation: 19.70 s. Both certified within the configured 10 s tolerance;
warm direct search: 0.50 / 0.72 s. Synthetic networks are not measurements of a
real regional extract or Home Assistant hardware. Reproduce with:

```sh
python scripts/benchmark_local_search.py --fixture /tmp/meetup-bench --side 150
python scripts/benchmark_local_search.py --fixture /tmp/meetup-bench-large --side 180
```

The benchmark reports index preparation separately; `solver_calls` counts coordinator
routing dispatches, not all internal recovery solver calls.

## Local OSM PBF, shared tiles and Overpass fallback (0.3.10)

Version 0.3.10 addresses the PBF storage, search area and concurrency issues in 0.3.9.

Existing v0.3.8 and v0.3.9 entries can be upgraded in place. Do not delete the entry.
The same `xyz13-safety1` tile schema and routing/traffic algorithms are retained.

### Optional offline map data

For a Geofabrik regional extract, download both files from
https://download.geofabrik.de/ and place them in the
same directory accessible to HA, for example:

```
/config/osm/region-latest.osm.pbf
/config/osm/region.geojson  # or region.poly
```

In the MeetUp integration options, open **Advanced settings** and enter
`osm/region-latest.osm.pbf` (relative to the HA config directory) or the
absolute `/config/osm/region-latest.osm.pbf` in **Local OSM PBF file**.
An empty field disables local generation. The matching `.geojson` or `.poly` file is found by name automatically
(e.g. `region-latest.geojson` or `region.geojson`; GeoJSON preferred). A PBF header
bounding box alone does not establish coverage; a missing, malformed, or
inapplicable polygon causes online fallback. Use the polygon distributed with
the exact geographic extract, not an arbitrary outline. Geofabrik documents
its clipping boundary and complete-way extraction at
https://download.geofabrik.de/technical.html. Tiles touching the polygon
boundary or an exclusion ring are downloaded online.

The compact SQLite R-tree index is built in a separate HA background task,
without holding the map maintenance lock. Overpass remains available during
construction. The first pass retains every highway way, relevant line
barriers, and turn restrictions, and collects referenced node IDs in a
disk-backed temporary table. The second pass retains the referenced nodes
and standalone routing-relevant barrier nodes. All retained way geometry is
preserved, without simplification. Node references use delta-varint binary
encoding, standard coordinates are stored losslessly as scaled integers,
and larger JSON values may be compressed. A large extract still requires CPU,
free disk space and temporary working storage. The index is separate from the
compressed tile-cache budget. No full-region graph is loaded into memory.
The standard-library reader supports raw and zlib snapshot PBF blocks;
compatible installed osmium remains optional. Incomplete ways are recorded in
an auxiliary spatial index; affected tiles fall back to Overpass rather than
invalidating the entire index. A missing way with no located nodes prevents
safe local coverage. Unsupported or unreadable files fall back to Overpass.

Local search has an independent **Local PBF search area** limit (default
1024 km², configurable 64–4096 km²). The normal online search area limit is
unchanged. Both retain the existing optimality checks and resource guards.
The PBF's own replication timestamp is used
for OSM age, not the time a local tile was generated; it remains unknown if
absent in the header.

When a new PBF is downloaded, use a temporary filename and atomically rename
it to the configured filename after completion. MeetUp detects inode, size,
mtime/ctime, path and polygon digest changes automatically on map refresh;
it does not hash the entire large file every 20 seconds. The index is rebuilt
lazily and old PBF-derived tiles are regenerated on demand. Unchanged online
cache records are retained. If the configured source is temporarily absent,
previous complete tiles can still be used with their original data timestamps.

### Server-independent storage and fallback

For each configuration entry:

```
.storage/meetup.<entry_id>.tiles/
    xyz13-safety1/<y>_<x>.json.gz
    .xyz13-safety1-migration-done
```

All compatible old endpoint-hash namespaces are imported once. For duplicate
cells, newer OSM base timestamp wins (download timestamp breaks ties); malformed
or incomplete records are skipped. Legacy directories are removed only after
the migration completion marker is written. Back up `.storage` if you need to
downgrade to a pre-0.3.9 release. Clearing the tile cache preserves the PBF
index and network budgets; removing the entry deletes the entire entry store.
This describes the historical 0.3.10 layout; see the v0.3.26 section below for the current shared cache.
The reproducible PBF index is shared across entries using the same resolved PBF
path, at `<index directory>/<path hash>/pbf-index-v2.sqlite`. The default index
directory is `/media/meetup` if `/media` exists, otherwise
`/config/meetup_cache`. **PBF index directory** can select a persistent mount
outside backed-up locations. Media may still be included in backups if selected;
choose backup contents accordingly. The legacy per-entry PBF index is removed
when a valid source is detected; the original PBF and compatible cached tiles
are retained. The first upgrade rebuilds the index once.

Under **Advanced settings**, `Overpass fallback servers` accepts:

- `auto` (default): `overpass-api.de` and `overpass.private.coffee` are paired;
  a custom/private primary is not automatically sent to public servers.
- `off` (case-insensitive): primary only. An omitted field keeps the existing choice.
- A comma/space-separated list of explicit HTTP(S) interpreter URLs, up to
  ten fallbacks. Use providers with suitable geographic coverage and policies.

HTTP downloads run independently of the maintenance lock. With a fallback pool,
each attempt is capped at 90 seconds and the pool at 180 seconds.
On failure, try another available provider, at most three HTTP attempts per
logical tile request. All attempts and received bytes share the existing rolling
24-hour budgets; server-specific retry times are persisted, and the normal
15-second gap after a successful download applies across the pool. The normal
search still accepts at most one successful online tile per refresh; local tile
steps do not consume HTTP quota and remain bounded by the existing search step
limit. Local generation is attempted before network cooldown or budget checks.
Conflict repairs may prefer Overpass over an already-used PBF snapshot.

New safe diagnostic fields: `osm_pbf_status`, `osm_pbf_tiles`,
`osm_overpass_tiles`. The tile counts refer to the active routing snapshot;
status describes the last local-provider operation, not every individual tile.

### Verification and real-data comparison

The test suite includes a hand-encoded
binary PBF and an independently specified expected Overpass-style response.
A live regional PBF/Overpass comparison is not bundled or claimed. The included
`scripts/compare_pbf_overpass.py` compares object IDs, complete object fields,
source timestamps and graph edge counts. For example, on a machine with the
project and downloaded extract:

```
python scripts/compare_pbf_overpass.py /config/osm/region-latest.osm.pbf LATITUDE LONGITUDE --index /tmp/region-compare.sqlite --overpass-json /tmp/tile.json
```

Alternatively supply `--endpoint https://overpass-api.de/api/interpreter`
(instead of `--overpass-json`) to explicitly send one online tile request.
`--historical` requests the local source date on a server supporting attic data.
The standalone script does not use the HA budget store; it is for manual
verification only. Differences may be due to distinct OSM snapshot dates,
extract clipping, or geometric selection semantics; do not assume they are
all code defects or all benign. Return code 1 indicates differing objects.

## New in 0.3.8 — critical vector paths and green interval alternatives

- At the time of v0.3.8, `hybrid` was the default and used the green interval model. After
  static map coverage is established (or Overpass is blocked), classify
  traffic-enabled drivers within the configured time tolerance of the static
  minimax duration as critical. The full road and snap tiles of those paths
  form the initial vector-first set, frozen for this refresh when the first
  network batch is authorized. Newly relevant tiles after an OSM expansion
  remain alternatives; cached traffic may render original tiles unnecessary.
- Request missing, still-relevant primary tiles as vectors first; re-solve
  before requesting other tiles. Existing valid vectors or rasters are reused.
  Shared primary/noncritical tiles prefer vector. If no traffic-enabled driver
  is critical, raster is the first format for the remaining traffic paths.
- Noncritical and alternative tiles use raster first, then vector only if
  the conditional green interval proof needs more information. Non-green or
  ambiguous colours never change nominal costs in either interval strategy.
  The earlier quota/TTL-driven hybrid point estimates are retired. A failed
  first format can fall back to the other within the existing caps.
- `vector`, `raster_first` and legacy `raster` remain separate strategies.
  Snapshot pinning, joint map/traffic bounds, map-first gate, closure handling,
  request caps and cache namespaces are unchanged. On mixed-format seams,
  incomplete raster evidence may still require a vector request.
- Existing `hybrid` settings automatically use the new policy; no migration.
  Logs identify the initial set (`TRAFFIC hybrid primary`) and each allocation.

## New in 0.3.7 — real raster PNGs, junctions and refinement

- Decode both 256 and 512 px PNGs at native resolution; requests still prefer
  `style=light&tileSize=512`. No upsampling creates fake visual lane evidence.
- Recognize the documented green core/outline blend and bounded alpha rounding.
  Other colours, uncertain mixtures and transparent-only samples are not green.
  The original supplied 256 px TomTom PNG decodes byte-identically to Pillow;
  see the offline probe and tests. No provider PNG is bundled or retained by HA.
- At a shared junction, do not treat a connected different-way ID as a parallel
  road within 25 m of the junction. Other nearby roads remain ambiguity checks;
  inspect coloured pixels at the endpoints as before. Both sides are required.
- For an otherwise green corridor cut off solely by a missing neighbouring
  raster tile, request the necessary raster halo only when relevant to the
  witness, then reevaluate. Until then it is unknown. A failed halo or mixed
  pixel dimensions fall back to vector refinement; vector observations win.
- Batch required non-green/unknown vector tiles within the existing limits;
  refine a green-only uncertain tile individually. The OSM-first gate remains.
- Successful green results are classified `osm_traffic_estimate`, including
  the pre-publication expiry check. Partial green path results can be published
  as estimates. Individual upper endpoints round outward to milliseconds.
- The lazy work deadline uses the same injected monotonic clock as the client.
  No new dependencies, cache schema or budget changes.

Optional offline probe: `python scripts/probe_raster_png.py /path/1346.png 12 2103 1346`.
Pillow is optional for an independent byte comparison, not an HA requirement.

## New in 0.3.6 — optimistic graph bounds, small matching gaps and partial closures

- The optimistic traffic solve computes open-node attachment bounds directly
  from its existing settled Dijkstra labels, including relaxed GPS snaps.
  No additional Dijkstra pass is needed for this calculation. All source and
  target snap radii plus the existing 2 m safety margin must be covered.
  Conflicting/incomplete graph data still disables graph certificates.
  A missing radius takes priority in the map scheduler even if the selected
  projection is already covered. The optimistic candidate is evaluated by
  the download gate even if a finite incumbent has not yet been found.
- The strong joint lower bound and scheduling decisions are **conditional on
  frozen matched costs and the consistent OSM attachment model**. New OSM
  geometry or buffered traffic can change matching, including lowering a
  previously assigned cost. Every graph/tile generation is re-evaluated.
  `traffic_optimistic_boundary_seconds` is the raw attachment bound;
  `traffic_optimistic_boundary_scope` distinguishes the frozen matched model
  from geometry. `traffic_rematch_lower_seconds` is a separate, conservative
  diagnostic: when the entire snap domain has been relaxed and closures
  reopened, divide the conditional lower bound by the maximum optimistic
  piece-rate/static-rate ratio and combine it with the geometric bound.
  Otherwise use geometry only. This protects against removal of traffic
  penalties, not changes to the underlying OSM network or snap model. The
  strong conditional scheduler is not a proof across arbitrary rematching;
  real-world `traffic_verified` remains false.
- Since 0.3.13 a directed vector edge uses explicit OSM fallback for all
  unobserved portions once all relevant vector tiles have been evaluated
  without ambiguity. The earlier 80%/3 m/5 m limits now distinguish only the
  diagnostic label, not whether the route is a valid model witness.
  `traffic_path_osm_gap_fallback_m` measures traversed fallback separately
  from observed vector metres. This is a model assumption, not measured flow.
- A confirmed directional closure is stored as infinite cost only on the
  matched fraction(s). Full edge traversal is impossible, but finite partial
  start, destination and continuous meeting paths remain possible on either
  open side. Neither the turn-state search nor the continuous minimax solver
  may cross an infinite interval. Stops and snap eligibility are checked
  at the actual fraction. A closure that covers the nearest projection may
  permit another eligible road or original OSM endpoint; arbitrary new GPS
  projections onto closure boundaries are not introduced. Closure geometry
  is still heuristic: a tiny accepted overlap still blocks crossing that
  exact interval, even if the overlap might be a matching error.
- `traffic_closure_arcs` and `traffic_partial_closure_arcs` count affected
  directed edges. Known open pieces of fully modeled closed edges can serve
  as a verified model witness; unknown larger gaps elsewhere on a partial
  edge can still prevent an incumbent. Snap changes compare fractions as
  well as edge indices, and internal snap positions are not published.
- Existing caches, budgets, settings, entity IDs, raster strategy and pinned
  TTL snapshot behavior remain unchanged; no new dependencies or migration.

## New in 0.3.5 — traffic review corrections

- The 160 km/h validation allows a relative numerical margin of 1e-12;
  materially faster overlay costs remain invalid.
- Overlapping accepted vector observations use the slower factor, with an
  accepted closure taking precedence. Genuine ambiguous geometries are still
  not matched by proximity alone. This is a conservative snapshot model,
  not a guarantee that the older/slower report reflects current conditions.
- The original small uncovered-end fallback was extended to all unobserved
  vector fractions in 0.3.13 (see above). Compatible open-flow road classes
  include residential/unclassified/street and primary/trunk; closure class
  matching is not relaxed.
- The legacy raster estimate is disabled on two-way roads without directional
  evidence. `raster_first` retains the conditional green interval model, now
  requiring visible green cores on both sides as well as the non-green-free
  corridor; this remains visual evidence, not individual direction identity.
- PNG grayscale types 0 (1/2/4/8 bit, optional tRNS) and 4 (8 bit alpha) are
  supported. Signed MVT int64 is decoded correctly. No compiled dependencies.
- Shared clients track live entry settings. Strictest active budget wins;
  conflicting active reset days block new requests until reconciled, and a
  changed reset day preserves usage until the next reset boundary. Explicit
  reload permits retry after auth failure. HTTP freshness is calculated
  before the local cap; RAM cache uses at most 300 seconds of remaining HTTP
  freshness, and each entry applies its own shorter TTL on access.
- Hidden static results no longer expose minute bounds; small GPS movement
  uses the traffic map-model stability flag. Advanced configuration opens on
  traffic validation errors; selector values are translated.
- Snapshot expiry, OSM/traffic coordination, and the green interval
  assumption are unchanged. Real TomTom mapping/coverage and HA UI still
  require live validation.

## New in 0.3.4 — green-only raster-first interval strategy

Select **`raster_first`** in the advanced traffic settings to enable this
strategy. Since v0.3.8 `hybrid` also uses these intervals, but starts
with vectors for critical static paths. The `vector` and legacy `raster` modes
remain independent.

- Explicit conditional model: TomTom free-flow speed equals the directed OSM
  base speed. An unambiguously green raster edge has travel-time interval
  `[base, base / 0.75]`. Its nominal ETA uses `base`. Non-green, transparent,
  unrecognized, ambiguous or incompletely covered raster edges have no finite
  upper cost; no direction or closure is inferred from red/yellow pixels.
- Raster sampling examines both sides of each road, using half-pixel spacing,
  known green palette colors, an opaque green core, geometry checks, and
  neighbouring tiles at seams. Uncertain matches are rejected. The matching
  remains heuristic; a rendered green stroke cannot prove hidden-direction
  coverage or the actual free-flow speed.
- First use the static OSM optimum and any valid cached vectors. On relevant
  uncovered paths, fetch rasters before vectors. Solve the optimistic model
  and a feasible pessimistic witness with finite upper costs. With tolerance
  `epsilon`, stop refinement when the joint local/map lower bound is within
  `epsilon` of the pessimistic witness. This bounds the objective regret in
  the assumed model, not the identity of every optimal path or meeting point.
- Otherwise refine necessary unknown raster tiles in a batch, or one
  green-only uncertain tile, then reevaluate. Prioritize unresolved
  observations and the time-critical routes/interval widths. The existing OSM-first gate runs before further network batches.
  Missing/unusable raster responses can fall back to vectors. Cached vectors
  have precedence. If bounds cannot be established within limits, report
  incomplete coverage; do not label a static-only result as live traffic.
- The pessimistic witness determines the selected meeting location and route.
  Published ETAs on those same paths use the nominal OSM costs for green
  segments, with separate pessimistic and nominal individual times exposed.
  The individual departure times may have wider uncertainty than the common
  minimax objective. Vectors retain the existing absolute-speed-capped model.
- `traffic_status: green_interval_model` identifies a locally bounded green
  witness. `traffic_raster_freeflow_model: osm_assumed_equal`,
  `traffic_green_tiles_used`, `traffic_green_upper_seconds`,
  `traffic_green_nominal_individual_seconds` and
  `traffic_green_upper_individual_seconds` make the assumption and interval
  explicit. The joint proof is still reported separately, and
  `traffic_verified` remains false. See `TRAFFIC green refinement`,
  `TRAFFIC green interval` and `TRAFFIC joint local` debug messages.
- Raster row masks and existing overlay caches are tied to the in-memory
  HTTP tile version and graph; no persistent traffic storage or new
  dependencies. The pinned snapshot may finish after expiry and then be
  refreshed in the next computation, as in previous versions.

## New in 0.3.3 — mode-safe result publication and actionable statuses

- A stationary person's Departure delay is `unavailable`, not `unknown` or zero.
- On any effective Car/Stationary/Traffic switch change, immediately publish
  a minimal pending payload. Route sensors (including optional timestamps)
  are available with a null native value (`unknown`); the meeting tracker
  also clears its coordinates and state. Stationary Departure delay remains
  unavailable. The status sensor is unknown during the mode transition.
- Generation checks prevent publishing an old calculation even after rapid
  A→B→A changes. Repeated no-op switch commands do not clear the result.
- Do not publish a static-only ETA when Traffic is requested. If no relevant
  traffic observations are usable, show unknown route values and a concrete
  status/reason. The internal static result remains usable for map expansion.
  A fully evaluated unmonitored path (no observations reported by TomTom) is
  still a valid model fallback. Partial results with relevant traffic data
  remain visible, with explicit coverage and uncertainty diagnostics. Local
  co-location needs no traffic query.
- The status sensor uses localized, stable enum states for the actual reason
  (map budget, cooldown, tile expansion, area limit, traffic matching,
  authentication, etc.), rather than generic `provisional`. `model_status`
  retains the underlying classification whenever it differs from the public
  state. `reason`, `traffic_reason` and `route_available` remain independent.
  Automations testing `status == provisional` must use `model_status` or
  the new specific states. Multiple simultaneous issues are represented by
  a primary actionable state plus their existing diagnostic attributes.
- No changes to solver mathematics, budgets, cache namespaces, or the
  expiry-during-calculation snapshot rule.

## New in 0.3.2 — coordinated OSM and traffic search

- Prefer a statically certified OSM solution before requesting new traffic
  tiles. Reuse cached observations immediately. If OSM downloads are actually
  blocked or the search area is exhausted, traffic can improve a provisional
  route; the map certificate is not fabricated.
- Before each new traffic download batch, reconsider geographic coverage
  against the current optimistic candidate. If necessary, yield to OSM
  expansion, then reuse the pinned traffic observations on the new graph.
  Comparing against the optimistic candidate rather than only a slow incumbent
  avoids premature expansion while a better local candidate is available.
- Maintain a separate optimistic lower-cost solution and a fully evaluated
  feasible incumbent in the conditional traffic model. Unknown edges do not
  provide a finite upper bound. Explicitly unmonitored streets use OSM costs
  by model definition. A verified nearest snap fixes the snap domain; otherwise
  a conservative radius relaxation avoids overestimating the lower bound.
- Stop fetching when the incumbent is within tolerance of both the local and
  geographical lower bounds. An unchanged certified static time is an
  immediate special case. For fixed targets the existing per-source boundary
  combination is preserved. No claim of verified real-world traffic optimality.
- Separate relative raster palette intervals are used to prioritize refinement;
  they are not absolute cost bounds without validated free-flow and direction
  information. Raster-only edges have a conservative base-cost lower bound
  and no finite certified upper bound.
- Preserve the 20-request, six-iteration, 15-second traffic-work limits across
  OSM expansion. Time spent waiting for OSM is not charged as traffic work.
  Failed tile requests are not repeated within the same refresh. Snapshot expiry
  remains publish-first, refresh-next-cycle.
- New status attributes: `traffic_incumbent_seconds`, `traffic_local_lower_seconds`,
  `traffic_local_gap_seconds`, `traffic_snap_relaxed`, `traffic_static_map_pending`,
  `traffic_joint_lower_seconds`, `traffic_joint_model_within_tolerance`, and
  relative raster interval counts. Logs include `TRAFFIC joint local` and OSM
  priority decisions. Live estimates remain provisional and `traffic_verified`
  remains false. No settings, entity, cache-schema or dependency changes.

## New in 0.3.1 — first live-test hardening

- **Pinned traffic snapshots.** Expiry during matching, routing, a bounded
  cache-only GPS retry or publication is not a reason to replace the current
  result with a static estimate. The next regular refresh starts fresh, even
  if Overpass is blocked. No expired tile is selected into a new snapshot.
- Matching intervals and the combined overlay are cached in RAM on the HTTP
  tile generation and keyed by the exact Matcher/OSM graph. Limited TTL views
  share the same tile generation. The combined overlay is owned by its
  shortest-lived tile. Replacing a tile recomputes only its matching; replacing
  the graph invalidates the matching. No traffic cache is written to disk.
- Separate `TRAFFIC matching`, `TRAFFIC solver`, `TRAFFIC allocation`, and
  `TRAFFIC closure` debug entries. Closure logs contain hashed provider
  references, accepted/ambiguous arc counts, cross-track error, and a bounded
  list of affected OSM way IDs, directions and covered fractions. No API key or
  raw provider reference is logged. Existing logs contain location data.
- `traffic_path_m_by_state` and `traffic_path_seconds_by_state` count only
  actually travelled fractions of car arcs (sum over enabled car sources,
  excluding GPS connectors). The `traffic_path_vector_observed_m` and
  `traffic_path_vector_observed_seconds` fields count the actually matched
  portions, not the entire partially covered edges. These are matching metrics,
  not ground-truth coverage or accuracy guarantees.
- Existing global graph/geometry certificates remain unchanged. Known directed
  attachment times now also rank eligible OSM frontier tiles. This is only a
  heuristic ordering, never a per-tile proof or pruning rule: a full OSM way can
  overhang query boundaries. Unknown cells remain eligible. Snap repair and
  critical fixed-target source priority remain first.
- Hybrid allocation considers observed RAM-only format TTL estimates and quota
  pressure. Critical routes still favor vector; raster remains an estimate.
  No routine duplicate downloads, no new provider endpoints or dependencies.
- `search_area_exhausted` distinguishes an exhausted area search without a route
  from a graph-proven no-route outcome. Existing OSM cache and budgets remain.

Run the offline cache benchmark with
`python tests/benchmark_traffic_cache.py`.

## New in 0.3.0 — optional live traffic (first field-test release)

1. In Settings → Devices & services → MeetUp → Configure, open the advanced
   settings and enter your TomTom API key (password selector). Check that the
   applicable TomTom terms permit local non-display processing and OSM matching.
   This has not been confirmed for the free plan. No key is required for static routing.
2. Choose `raster_first` (default; green interval strategy), `hybrid`, `vector` or `raster`. Set the separate monthly
   limits (default 190,000 each; zero disables that format), account reset day
   in UTC (1–28; verify against your account), maximum cache age (60–300 s),
   traffic zoom (12–14, default 13), and whether to refresh without GPS movement
   (default false). Enter `!clear` to explicitly remove the saved API key, PBF
   path or PBF index directory; omitted expert fields are preserved. Use a
   dedicated key and account for requests outside MeetUp.
3. Enable Car mode for a person, then **Use traffic information** for that
   person. The traffic switch is unavailable in Walking or Stationary mode;
   its preference is remembered when Car is toggled off and on. A new switch
   defaults to off. Other cars can continue using static OSM estimates.
4. For the first real test, enable debug logging from the MeetUp integration
   menu in HA, reproduce a route, then disable debug logging and collect the log.
   Look for `TRAFFIC HTTP`, `TRAFFIC vector summary`, `TRAFFIC lazy iteration`,
   `TRAFFIC result`, `TRAFFIC individual_seconds` and `TRAFFIC OSM boundary updated`.
   They show requests, HTTP result, tile coordinates, bytes, TTL, matching counts,
   static versus traffic travel times and budget counters. No raw key, request
   headers, provider response payloads or exception text are printed by the
   traffic client. Existing routing debug logs may contain personal locations;
   inspect or redact them before sharing.

Only TomTom Orbis v2 Traffic Flow Vector and Raster Tiles are requested. No
TomTom map, routing, geocoding, snap-to-roads, separate incidents or segment APIs
are used. `hybrid` starts with vectors for the critical static paths and uses
raster first for noncritical and newly relevant alternatives. `raster_first`
starts with raster for all uncovered paths. Both use conditional green intervals
under OSM = TomTom free-flow, and refine with vector only when needed. Red,
yellow, transparent or mixed pixels are unknown, not speed penalties. The
legacy `raster` mode alone uses approximate one-way raster point estimates.
Raster matching does not establish actual directional coverage or live-world
certification. No routine dual downloads on primary paths.

The pure-Python decoders introduce no manifest dependencies. Geometric matching
uses direction, class, projected coverage and ambiguity checks. OpenLR is requested
and counted in logs, not decoded. Absolute speeds are capped by OSM model speeds;
relative speed is fallback. Unmonitored streets explicitly use OSM costs. Finite
partial traffic coverage uses piecewise travel times, including internal snaps.
Reported closures block the matched directed intervals; open portions remain
usable as starts, destinations and meeting points.

Lazy loading starts with winning path and snap edges and repeats after changing
weights. Only the corresponding Traffic tiles are requested; the complete edge
extent is included conservatively. Traffic-dependent OSM boundary checks can
request additional OSM data, within the existing Overpass limits. Each refresh
has a shared limit of 20 traffic requests, 6 fetch iterations and 15 seconds
of network fetch time (not a CPU or total refresh deadline). HTTP requests
have a maximum 8-second timeout and start at most four per second.
GPS cache-only retries never initiate traffic requests. Each HA refresh pins
traffic observations that are valid at its beginning, plus new tiles obtained by
its bounded lazy loader. HTTP TTL expiry never invalidates or interrupts that
frozen search. If the TTL passes before publication, `traffic_refresh_due`
and `traffic_tiles_past_ttl` report the scheduling event without replacing the
actual traffic result classification. The next normal refresh starts with
fresh tiles only. With stationary refresh disabled, an unchanged, previously
settled search stays cache-only, even when
its OSM graph is rebuilt. If fresh traffic is unavailable, the route is hidden
and the cache-only status is reported. Movement beyond the configured threshold,
a change of routing group or travel mode, or enabling stationary refresh permits
new requests. An initial incomplete search can still acquire relevant data, even if previously downloaded observations have expired.
A superseding travel-mode change still discards the calculation. These rules
apply from v0.3.28.


The ledger and RAM cache are shared across entries with the same API key. The
ledger reserves before HTTP, counts failures and persists over restart. It does
not know the provider-side consumption by other applications/keys. The reset day
can be changed without clearing consumed quota. No traffic tiles are written to
disk. HTTP max-age, Age, Date and the configured TTL constrain cache validity.
A response with no usable cache lifetime is not retained or used. No conditional
304 refresh of expired payloads is implemented. OSM cache `xyz13-safety1` remains.

Since v0.3.29 the public optimization status uses the same model semantics for
static and traffic routing: `optimal_model` for zero gap (within numerical
precision), `within_tolerance` for a certified joint gap within the configured
tolerance, and `estimate` for an available but uncertified route. Actionable
waiting/error states remain visible in `status`; `model_status` reports the
optimization classification for an available route. `estimate` and
`within_tolerance` are mutually exclusive in the published result.
`traffic_model_complete` refers to the conditional local model;
`traffic_model_within_tolerance` requires a valid combined map/traffic
certificate. The published bounds then use the joint lower bound and the
feasible upper witness, including pessimistic raster costs. `traffic_estimated`
now means an available traffic route without that certificate; the separate
`traffic_live_estimate` and `traffic_verified: false` describe real-world
uncertainty even when the frozen model is certified. The true live traffic
optimum is not guaranteed. `traffic_path_states` distinguishes vector, vector_fallback,
unmonitored, unresolved partial, ambiguous and raster observations. Static map-model tolerance is not a live
traffic certificate. Traffic mode does not hold an old preferred meeting point.

Optional diagnostic: `python scripts/probe_tomtom.py --lat LATITUDE --lon LONGITUDE`
asks for the key without echo and prints summaries for three vector tiles at
z12/z13/z14. It does not save tiles or print the key. These requests are external
to MeetUp's local ledger. Run only under the applicable license. The script's
CLI was checked, but no authenticated probe or actual HA live test was run here.

## New in 0.2.12 — independent stationary control

- Configure **walking speed 1–12 km/h**, including fractional values. Each
  person has two native switches, **Car mode {tracker}** and **Stationary
  {tracker}**. Turning either on turns the other off; both off means walking.
  Turning an inactive switch off is a no-op. The stored walking speed is
  not changed when either switch is selected. Stationary fixes the meeting
  target and keeps a zero internal travel speed, not a zero walking setting.
- Both switches restore their HA state independently; conflicting restored
  on states resolve to Stationary. Fresh entries start with both off. For an
  existing zero-speed entry only, the runtime walking default becomes 5 km/h
  and the new Stationary switch defaults to on unless a restored state takes
  precedence. The options form displays 5 km/h for the old zero value; save
  the desired positive speed there. No config-entry migration is required.
- Both switch states update immediately, even during an Overpass request.
  Mode changes schedule a coalesced refresh in the background. The selected
  modes are frozen for each computation; a superseded route is discarded.
  Since v0.3.3, route sensors become unknown immediately until a result for
  the new mode is available; automations must not assume a route is ready
  when the switch service returns. Mode and route timestamps remain separate.
- Compact the exceptional-node Overpass query using one anchored key regex,
  preserve all original key types (including conditional access), and keep
  the existing `xyz13-safety1` cache. Remove obsolete active indices only
  during explicit config-entry removal. Snap diagnostics are expanded once
  into physical-person order; redundant barrier branches are removed without
  changing their access semantics.
- No traffic requests, new dependencies or map-cache migration.

## New in 0.2.11 — pre-traffic hardening

- Correct motorway support-node snapping, without allowing a connector to cross a different carriageway or barrier.
- Fixed-target progress for mixed profiles identifies unreachable physical sources. A fully covered, sealed necessary source can stop further expansion even if other sources have finite graph bounds.
- Internal XYZ seams are excluded from the open-node index and from local component boundary checks only when the entire numerical margin is covered.
- Reuse one OSM merge for both profiles whenever a graph is activated with car mode enabled. A later first activation of car mode may need one lazy merge.
- Preserve a previous valid mixed-mode meeting point only within the existing global tolerance, including consistent route witnesses. No extra Dijkstra run is used; the existing search may expand its cutoff by the preference allowance.
- Filter non-routing barrier ways in the Overpass query. Road nodes and standalone kerbs/entrances with access-relevant tags remain included. Existing `xyz13-safety1` tiles are a sufficient superset and remain usable.
- The frozen directional cost overlay rejects fully closed snap edges, includes endpoints of dynamically one-way edges during local recovery, and excludes closed stopping roads from the meeting domain. No HTTP traffic client or live traffic fetching yet.
- For longer car routes consider increasing maximum search area to 256–1000 km². Explicit configured limits and the default 64/128 km² remain unchanged; a larger area may consume more RAM and requests.

Future Lazy-Path verification must not assume monotonic route costs if snap selection changes when a road closes. Use a fixed certified snap domain or an admissible optimistic relaxation of all admissible snap choices; preserve the exact solver witness before optional hysteresis, and freeze each traffic snapshot. Merely fetching the tile is not proof of coverage of every directed road. The traffic fixpoint loop is intentionally not implemented in this static release.

## New in 0.2.10 — access and GPS connector hardening

- Car starts and car target snaps are selected exclusively from the car
  profile; pedestrians use their own graph. Motorways, motorway links and
  `motorroad=yes` are excluded from walking even with contradictory foot tags.
  Ordinary motor-vehicle one-way tags do not constrain pedestrians. Explicit
  directional foot access is supported; unknown/reversible and conditional
  access is handled conservatively, not evaluated against a clock.
- A separate spatial index of mapped motorroads, linear barriers (including
  walls, fences and guard rails) and blocked point obstacles checks off-network
  GPS connectors in both profiles. A blocked perpendicular projection can
  fall back to a safe endpoint of the same edge or another accessible road,
  within the configured radius. The same checks apply to alternative snaps,
  fixed targets and pedestrian sensitivity scenarios. Actual mapped bridges
  and underpasses remain usable along the graph. No artificial crossing is
  inferred from GPS proximity. Geometry is spherical; a gnomonic projection
  is used for short connector/obstacle intersection tests.
- Locked gates and physical wall/fence barriers take precedence over conflicting
  access permissions. Unknown access, unconfirmed driveways and unsupported
  restrictions are handled conservatively. Motorway links are assumed one-way
  if unspecified; explicit `oneway=no` is respected. Vehicle-specific turn
  restriction relations are now requested and interpreted.
- The Overpass query includes barrier ways and standalone barrier nodes.
  Cache conflict/missing-reference checks include obstacle geometry and nodes.
  The new **`xyz13-safety1`** data namespace prevents old highway-only records
  being mistaken for the expanded data set. The old cache is not read or
  migrated; the existing rolling request and byte budget is retained. New
  downloads are necessary, with the existing limits still enforced.
- Status attributes: `snap_connector_model`, `snap_failed_sources` (one-based
  physical tracker numbers) and `snap_failure_reason`. They are separate from
  server/budget reasons. A snap failure with fully covered radius does not
  trigger irrelevant tile downloads. A failed optional previous meeting point
  no longer prevents computing a new solution.
- This is a mapped-obstacle **filter**, not a navigation guarantee. Missing
  barriers, long objects not returned by a node-based bbox query, GPS height,
  heading, lanes, width, complex legal restrictions and actual parking access
  are not known. A connector without a detected intersection is still an
  approximate straight-line connector. The existing map-free co-located
  shortcut remains a local geometric estimate (`not_required_local_estimate`),
  not a verified route. Traffic and car GPS sensitivity were not implemented in that release; see the current limitations below.

## New in 0.2.9 — shared XYZ raster and per-person car mode

- The Car switch selects the car profile independently of walking speed.
  Since 0.2.12, stationary is selected using its own mutually exclusive switch.
  Both controls work even without valid GPS or a calculated route.
- Cars use direction-specific OSM `maxspeed` / `maxspeed:forward` /
  `maxspeed:backward`, otherwise estimated speeds by road class. The
  160 km/h cap is a model-wide admissible speed ceiling for bounds, not an
  assigned driving speed. Off-road connectors use 5 km/h for car sources.
- Cars and pedestrians have independent access graphs and can meet on
  common physical local-road segments and eligible nodes. Motorways,
  primary roads and other unsuitable roads can be used for travel but not
  for a mobile meeting. A fixed stationary target retains its original GPS
  location with an approximate connector. Legal stopping/parking and actual
  connector accessibility are not guaranteed. Separate nearby mobile sources
  are not grouped in mixed/car network mode.
- The Overpass query includes turn restriction relations and motor access
  tags. Basic via-node `no_*` / `only_*` rules are modeled with directed
  approach states. Complex via-way/conditional restrictions and restricted
  access (including destination-only roads) are conservatively excluded.
- Static directed costs are expressed in seconds, and the solver retains
  path witnesses as original edge IDs, direction and traversed fractions.
  The reusable tile-grid helper returns the XYZ tiles intersected by a path.
  These are internal preparations for later lazy traffic verification; no
  TomTom client, traffic requests, credentials or live traffic are included.
- The OSM cache now uses fixed z13, a separate `xyz13` namespace and no
  migration or import from the previous grid. Existing configuration and
  rolling HTTP budget records remain intact. Old cache files are not used;
  required new tiles are fetched under the existing budget. Re-downloads
  after upgrade are expected. Old files are not automatically deleted.
- Existing sensor unique IDs remain stable; Home Assistant can retain an
  older `walking_time` entity ID even though the translated name is now
  Travel time. `traffic_status: disabled` and `car_model: osm_static_estimate`
  describe the model. `travel_modes`, `walking_speeds_kmh`, `car_speed_cap_kmh`,
  `meeting_candidate_model` and `car_unsupported_restrictions` provide live
  diagnostics. `uncertainty_status: car_profile_not_supported` indicates no
  car GPS sensitivity estimate, not a missing nominal route.

## Features and settings

- Continuous minimax routing on a directed graph: minimizes the maximum of
  all configured individual arrival times, including approximate GPS connectors.
  Internal travel costs and optimization tolerance are expressed in seconds;
  physical distances and accuracy radii are expressed in metres.
- Per-person walking speed: 1–12 km/h. The Stationary switch fixes the
  target and uses zero internal routing speed. Separate incompatible stationary locations produce `stationary_conflict`.
- Nearby sources may be grouped using the 10 m entrance / 15 m exit hysteresis
  and accuracy <35 m. The pair radius is `max(a_i,a_j) + d/2`. All co-located
  persons use a map-free local estimate. Intact old groups have priority over reducing the number of groups. When an
  old group breaks, prefer fewer and then more compact groups, with retained
  companions as a tie-breaker; do not reward broken triples merely for their
  greater number of pairs. All pairs in each group must
  satisfy the threshold; no transitive chain merging. Larger groups use the
  maximum reported accuracy plus the farthest member's distance to the
  spherical centroid. Stationary anchors and mobile groups remain separate
  outside the co-located mode. Grouped/local estimates are approximations.
- Sparse fixed-zoom Web Mercator XYZ tiles (z13, approximately 3.27 km per
  side at 48° latitude, at most 4.89 km at the equator), a persistent gzip cache,
  source freshness and conflict repair, per-source time bounds and
  best-first expansion. Default area setting 64 km² for two/three persons and
  128 km² for four persons, configurable up to
  1,000 km²; mandatory starting cells can exceed a smaller configured budget.
- HTTP limits and persistent rolling request/byte budgets. Defaults: 24
  requests/24h, 10 MiB/24h, 32 MiB maximum response, 7-day cache age,
  20-second polling, 5 m movement threshold, 10-second optimization tolerance.
  All previous settings remain available except the obsolete common `speed`.
- GPS sensitivity estimates (32 / 56 / 88 scenarios with 2 / 3 / 4 effective
  sources). The mobile work budget limits four-source uncertainty to 47,727
  edges; two/three-source and fixed-target limits stay at 100,000 edges.
  This is a work estimate, not a wall-clock timeout, and never limits the
  nominal route. Fixed targets reuse at most nine reverse Dijkstra searches. The incoming-arc
  index is lazy and shares forward adjacency for entirely bidirectional graphs;
  only directed graphs need a separate index.
  Accuracy values are scenario estimates, not statistical confidence bounds.
- 14 / 19 / 24 enabled entities for 2 / 3 / 4 people: meeting location,
  status, meeting duration, time uncertainty, and per-person travel duration,
  departure status, departure delay, Car and Stationary switches. In addition, 3 / 4 / 5 optional native
  timestamp entities are registered disabled by default. All individual sensor
  names use the source friendly name, with registry/device/ID fallbacks. Reload
  after renaming a source. Existing unique IDs remain stable; new departure
  status and delay sensors have their own IDs.
- `walking_speeds_kmh` preserves the configured walking speeds; `speeds_kmh`
  and `effective_speeds_kmh` use the walking speed, zero for stationary, or the car model upper
  speed bound (160 km/h), not the actual driving speed. The individual
  duration sensor includes `source_tracker`, `travel_mode` and `speed_kmh`
  (null for car).
- A valid fixed target can remain visible without a route; check
  `route_available` and, for certified results, `within_tolerance` or the status.
  `optimal_model` certifies the model's minimax time, not necessarily every
  individual noncritical route or actual real-world travel time.

## Native departure advice and history (0.2.4)

No custom dashboard card, JavaScript, Markdown template or Recorder YAML is
required. Use the new native per-person **Departure status** and **Departure
delay** sensors. Their German/English labels are provided by HA translations.
The sensor state is relative advice for a hypothetical start now, not an
appointment or a countdown. It remains unchanged when the calculated route
and speeds remain unchanged.

The meeting/walking duration sensors publish integer seconds (rounded at the
entity boundary); the precise model, bounds and uncertainty calculations are
unchanged. HA display-unit preferences may affect how durations look. The
unrounded-to-whole-seconds published route diagnostics remain on MeetingStatus.

The fixed presentation threshold is 60 seconds, applied to raw durations
before display rounding. With `U = max(individual_seconds)` and
`delay_i = max(0, U - individual_seconds[i])`:

| Condition (in priority order) | Departure status | Delay |
| --- | --- | --- |
| No valid plan | unavailable | unavailable |
| Stationary (speed zero) | stationary | unknown |
| Co-located result | already_together | 0 |
| Individual delay <= 60 seconds | leave_now | 0 |
| Individual delay > 60 seconds | wait | rounded delay |

`already_together` requires the same co-located classification as the meeting
status. A short network route (for example 8 seconds) says `leave_now` with
zero delay, without absolute timestamps. The proximity classification is
still a GPS-based approximation, not proof of physical presence. Poor GPS
accuracy cannot be overridden by a short ETA. Stationary sources retain
`stationary` when a valid route or local estimate exists.

For example, a 25-minute meeting with walking durations 15, 25, 24.5 and 0
minutes (last person stationary) gives advice wait/now/now/stationary and
waits 600/0/0/unknown seconds. The 600 seconds is relative to a fresh immediate
start of the slowest route: it does not count down while everyone stays still.

### Optional absolute timestamps

The meeting and departure timestamp entities remain native, timezone-aware
UTC sensors, **disabled by default in new entity registry entries**. They have
no state machine entity or Recorder state history while disabled. Existing
registry choices are respected: when upgrading from 0.2.3, disable previously
enabled timestamp entities via the HA entity settings if you no longer want
those states. No config-entry migration or registry editing is performed.

There are no absolute timestamps in co-located or <=60-second plans. Stationary
persons and mobile persons with relative delay <=60 seconds have unavailable
optional departure timestamps. The meeting timestamp is unavailable for short or
map-free plans. For longer valid plans, one shared time reference
is renewed at the first ordinary refresh after 300 seconds **or the earliest
emitted timestamp expires**, whichever occurs first, or immediately when the
calculated positions, target, groups, travel times or speeds change. Every
emitted timestamp has an offset greater than 60 seconds, so unchanged plans
cannot trigger sub-minute renewals. All timestamps share the same reference.
Normal clock rollback and manual recalculation handling are retained. Between
refreshes a timestamp can temporarily refer to the past, but an unchanged valid
long plan no longer alternates between a timestamp and a missing value. These sensors
are opt-in forecasts, not
reliable one-shot scheduled appointments. Use the native status and delay
sensors for the default dashboard.

### Recorder behavior

No configuration.yaml editing, private Recorder hooks or additional timers.
The per-entity change filter compares availability, the native value and actual
published attributes; coordinates and zone state are also compared for the
tracker. Duration sensors no longer expose redundant fractional route values,
rolling timestamps or diagnostic ages. The map tracker keeps live location,
accuracy, links and a small route-status set. Detailed model information is
concentrated on MeetingStatus. Numeric age counters and periodically updated
GPS report timestamps do not appear on any entity; age summaries remain in the
redacted diagnostic download and report timestamps in debug logs. Fixed map
fetch/source timestamps remain on MeetingStatus. GPS freshness status and real
changes to budgets, maps, accuracy and routing remain observable.

All MeetUp entities mark custom attributes unrecorded using HA's `MATCH_ALL`
class constant; essential HA metadata such as device class, unit and friendly
name is retained by HA. This alone does not suppress state history. The change
filter and static states are what avoid routine writes. In stable-route tests,
no default entity publishes again after its initial state. Genuine state or
attribute changes, freshness transitions, map maintenance, restart and entity
availability can still produce records. Enabled status, delay, uncertainty and
tracker states can still be recorded; complete per-entity exclusion requires
HA's Recorder filter, which MeetUp does not modify. Old history is not deleted.
The optional timestamps produce state history if enabled. No zero-row guarantee
is made for an entire running HA database.

## Local snap recovery (0.2.7)

Normal routing still uses the geographically nearest edge projection for each
source. Only if those starts yield no common route and at least one lies in a
closed, disconnected weak component does MeetUp look for alternative snaps
within the existing `max_snap` setting. No additional Overpass call is needed
for the recovery itself. An entire closed component is detected from its
vertices being strictly inside downloaded cells (with complete references and
no known tile conflicts). An open component is not assumed disconnected from
unloaded territory. The radius query reuses the spherical BVH and considers
nearest projections per edge and in-range endpoints of one-way edges.

The recovery prefers keeping non-isolated sources' nearest snaps, then keeping
as many original snaps as possible, then minimizing total and maximum connector
distance. Bidirectional components permit a direct connector selection;
directed components use shared split-node reachability, not a product of all
candidate combinations. The original minimax or reverse Dijkstra solver then
runs with one selected snap per source and pays the full connector lengths.
The fixed stationary target remains its original GPS coordinate. This does not
assume that a straight connector is physically walkable across fences, walls
or water; `max_snap` still defines the approximate connector model. It is not
an exhaustive continuous or unrestricted multi-snap time optimization.

When a necessary source's complete snap radius is covered and all its candidate
components are closed, a failed recovery stops outward tile expansion. Otherwise
the normal search can still investigate genuine coverage gaps. Valid recovered
routes undergo the existing boundary/tolerance checks for the selected snaps;
necessary route expansion and ordinary map maintenance are not disabled.
The live status attributes include `snap_strategy`, `snap_isolated_sources`,
`snap_recovery_sources`, `snap_original_m`, and `snap_recovery_exhausted`.
A successful recovery appends `_selected_snaps` to `bound_scope`. A failed
closed recovery reports `no_common_path`, with a concrete reason and no pending
expansion. GPS sensitivity scenarios are deliberately not computed for a
recovered snap assignment (`uncertainty_status: alternative_snap`), because the
ordinary nearest-snap scenario model would not match it. No new configuration,
cache formats, entities, or recorder changes are required.

## Budget and startup diagnostics (0.2.6)

The default is 24 HTTP attempts per rolling 24 hours. Explicitly saved limits
are respected, including an existing setting of 12. Change the limit in the
expert options if desired; the cache and budget records are retained.

The Status sensor distinguishes `waiting_for_request_budget`,
`waiting_for_download_budget` and `waiting_for_overpass` when a required map
request is blocked and no usable route exists. A usable route keeps its
mathematical status, even if subsequent map work is blocked. `reason` contains
the actual calculation or download failure; the new live diagnostic fields
include configured request/byte limits, remaining budget, `overpass_block_reason`
(the constraint with the latest release time), `overpass_block_reasons` (all
active constraints), `overpass_next_fetch_at` (UTC timestamp when all known
constraints clear), and `tiles_missing_start` (missing mandatory start cells).
The earliest permitted attempt is not a promise of HTTP success or enough
remaining bytes for a tile of unknown size. Polling resumes pending work after
budget release. No quota is reset at midnight or on reload. The absolute retry
timestamp remains unchanged between state changes; no countdown is published.
These diagnostics do not prevent local routing or cache use. The internal solver
classification and its certificate are unchanged. Automations checking the
former generic `not_available` state should also consider the new waiting states.

When waiting for GPS, `gps_ready_count`, `gps_missing_sources` and
`gps_stale_sources` identify readiness (one-based tracker indices, in `trackers`
order). Expected missing GPS produces a concise debug message, not a traceback.
The last valid source triggers an immediate refresh when no calculation is in
flight; duplicate startup requests are coalesced and normal movement events
retain Home Assistant's debouncing. Age-only recovery without a state-change
event is detected on the regular poll. The publication-time GPS validation
remains in place, with duplicate per-source logging suppressed.

## GPS revalidation and logging

GPS coordinates, accuracy and state-report age are read again immediately
before publication. A missing/expired GPS source invalidates the plan, not the
stored map. A material position change, accuracy change or group transition
triggers at most one additional cache-only calculation, retaining the HTTP
budget (never a second HTTP attempt in the refresh). Changes below the existing
movement threshold with identical groups/accuracy are still filtered. If the
second snapshot also changes materially, publish its complete valid route with
`gps_snapshot_superseded: true` (visible on MeetingStatus and in the redacted
diagnostic export). Its computed positions, groups, accuracy and certificate
remain associated with that route, not with the newer unrouted fixes. A new
refresh recalculates even if movement is below threshold or the original
positions return. Missing or expired current GPS and incomplete routes still
cannot produce a valid schedule. In an expensive retry, optional uncertainty can be
reported as `deferred_gps_change` (work proxy >1,000,000 edge-source-scenarios or
first sensitivity run >1 s); the nominal route and its certificate are unaffected.
The next regular refresh retries the uncertainty even for unchanged inputs;
changed-position events also bypass the jitter suppression while uncertainty
is deferred or a superseded snapshot needs replacement. This protects latency,
not a hard CPU timeout. During continuous movement, the route may describe a
slightly older GPS sample; the nominal model certificate applies only to that
sample. `position_quality` describes only reported
GPS accuracy: low if any radius >=35 m, unknown if missing and no low radius,
otherwise good. `gps_age_status` and routing status remain independent; HA
last_reported is not necessarily the actual GNSS fix time.

For compact debugging, merge this into your existing `logger:` configuration:

```yaml
logger:
  logs:
    custom_components.meetup: debug
    custom_components.meetup.coordinator.detail: info
    custom_components.meetup.uncertainty.scenarios: info
```

Set either detail child back to `debug` for full GPS/result dictionaries or
individual uncertainty scenarios. Debug logs may contain coordinates and
tracker names. Main logs keep summary, fetch, solver, certificate and failures.
Physical group indices are 1-based; `SNAP source` is an effective routing source.
The first computation age is `not_calculated`, later durations use a monotonic
clock. Intermediate OSM freshness logs omit stale disk totals; final statistics
are collected normally.

### Services

```yaml
action: meetup.recalculate
data:
  config_entry_id: YOUR_CONFIG_ENTRY_ID
```

`meetup.clear_cache` (admin) clears the selected entry's active and permanent
map cache, retaining its rolling download budget. Both services refresh the
schedule reference. The `meetup` domain has its own new storage namespace.

### Status

The sensor uses the stable, translated enum values in `const.STATUSES`.
Examples include `waiting_for_osm_tiles`, `waiting_for_overpass`,
`waiting_for_request_budget`, `waiting_for_download_budget`,
`search_area_exhausted`, `traffic_matching_incomplete`, `traffic_optimality_unproven`,
`traffic_api_key_missing`, `estimate`, `within_tolerance`,
`optimal_model`, `co_located`, and `stationary_conflict`. A mode transition
publishes an unknown status. For an available route, `model_status` reports
`optimal_model`, `within_tolerance` or `estimate`, while `status` may show an
actionable waiting/error condition. `route_available` must be checked
independently of the reason-specific state.

## Implementation

`routing.py` implements continuous weighted routing, graph overlays and a
spherical spatial index. `bounds.py` and `search.py` implement conservative
geometric time bounds over the actual union of cached cells. `graph_bounds.py`
adds global attachment bounds from the existing settled Dijkstra distances. `tiles.py`
handles atomic persistent storage and merges OSM versions. `proximity.py`
handles grouping and fixed targets. `uncertainty.py` evaluates GPS scenarios.
`coordinator.py` orchestrates the lifecycle and all HTTP/cache work.

The active index stores only a cache-schema marker (in the legacy `endpoint` field) and tile keys. Graph, coverage,
freshness and conflict metadata are reconstructed from validated tile records
on restart. A distant saved footprint is skipped before reading or rebuilding
its graph, using the same start-cell adjacency rule as the normal search.
The permanent tiles are retained (subject to the configured cache limit).
The active index is rewritten only after a change to its schema marker or key set;
failed saves are retried on subsequent network-mode refreshes. Conflict retry
records expire after their one-hour cooldown. No additional dependencies.

### Global graph-based attachment bounds (0.2.8)

Full highway ways and all referenced nodes are returned by each Overpass
query. A node strictly inside a downloaded query box is assumed to have all
its incident highway ways in the current OSM snapshot. Nodes outside the
active sparse union, near query box edges (including internal seams), or
outside the supported geographic region are treated as potentially open.
The conservative interior margin is 2 microdegrees. The index is cached per
active graph and coverage, invalidated on graph replacement or map clearing,
and never persisted. It includes possible barrier-terminal nodes rather than
assuming a connection impossible from their IDs alone.

For ordinary, certified nearest snaps, every route that uses a newly added
edge must first reach an open base-graph node through known edges. The
forward minimax solver already has settled travel times from every source,
including the GPS connector. For a mobile source `i` and open node `x`,
with known-graph time `t_i(x)`, a solution using a new edge must satisfy
`T >= max(t_i(x), max_j ((v_i*t_i(x)+d(x,p_j))/(v_i+v_j)))`, where `j != i`.
The minimum over open nodes and crossing sources is a global attachment bound.
Known full ways may already cross or reenter missing tiles; this is not a
bound on first geographic crossings. If the search was cut short, an
unsettled node uses the finite common-vertex upper bound as its conservative
distance floor, not infinity or a tentative heap label. If no common vertex
was found, the forward search was unpruned and an unreachable node may use
infinity. The floor is captured before continuous edge optimization.

For a fixed anchor, use the reverse distances of the known suffix following
the LAST new edge, add the target connector once, and bound the source prefix
by air distance to the attachment. Divide by that source's speed. If reverse
search stopped after reaching all requested starts, unsettled nodes use the
last settled distance (or zero if there were no requested starts); otherwise
an exhausted heap establishes unreachability. No extra Dijkstra run is
introduced, and GPS uncertainty scenarios do not request the optional probe.
Only a compact bound summary is returned from the executor, not the distance
maps.

Combine mobile global bounds as `max(geo, graph)`. For fixed targets combine
per-source global minima using `max(geo_i, graph_i)`, then use the existing
per-source loaded-route cap and safety margin to obtain the minimax lower
bound. The existing 2 m spatial safety margin and optimization tolerance are
unchanged. Geometric and graph bounds are not added. No global graph bound is
assigned to an individual missing tile. If the combined certificate does not
establish the requested tolerance, the previous geometric best-first order
continues unchanged. This avoids incorrect per-cell pruning, including cases
where routes leave and return via different tiles.

The graph enhancement is skipped for missing node references, known tile
conflicts, insufficient nearest-snap coverage, failed snapping, and recovered
alternative snaps. When no common route exists and the attachment bound is
infinite, outward expansion can be stopped only if the full configured snap
radius is covered for every source, after existing local snap recovery has
been attempted. Known repairs, expired tile maintenance, mandatory start
cells, HTTP cooldown and budgets remain unchanged. This is a guarantee within
the static attachment model, not proof that a newer OSM snapshot cannot add
or change an interior way. Mixed nonconflicting tile versions are still the
existing `osm_merged_tile_model`; unknown map edits, silent omissions and
real-world access restrictions are not certified. The implementation does
not classify water or invent connections across barriers.

New status/diagnostic fields:

- `boundary_method`: `geometric_and_graph` or `geometric`.
- `boundary_graph_checked`, `boundary_graph_skip_reason`: whether the graph
  bound is usable, or why it was skipped.
- `boundary_graph_nodes`: count of indexed potentially open base nodes.
- `boundary_geometric_lower_seconds`, `boundary_graph_lower_seconds`:
  separate raw escape/attachment bounds, before the existing safety margin.
- `boundary_graph_source_lower_seconds`: effective-source order, as in
  `routing_groups`; in fixed mode the stationary entry is null (inapplicable).
- `boundary_graph_infinite`: true if the global graph attachment bound is
  infinite; published infinite values are null, never nonstandard JSON.
- `boundary_graph_decisive`: the graph bound adds an exact or tolerance
  certificate, or newly proves no need for outward expansion of a failed route.
- `boundary_graph_avoids_expansion`: the requested tolerance is met only with
  the graph bound, or a failed route now proves expansion unnecessary. It is
  a decision indicator, not a measured count of HTTP requests prevented;
  area limits or maintenance can independently affect actual downloads.
- `boundary_graph_snap_radius_covered`, `boundary_graph_no_route`: full-radius
  coverage and the additional no-route expansion-stop proof.

`boundary_escape_lower_seconds` is the combined escape/attachment bound when
there is a feasible result. The published global solution interval continues
to use `lower_bound_seconds` and `upper_bound_seconds`, not the escape bound.
All new diagnostic values are static for a reused route; no timers, entity
IDs, Recorder configuration or persistent cache format change.

### Search diagnostics (0.1.17)

- `search_next_lower_seconds`: minimum of the raw open-frontier bounds.
- `search_next_relevant_lower_seconds`: source bound of the first ranked,
  area-eligible expansion candidate. In fixed-target mode this is the bound
  of the source that determines that candidate's bottleneck rank, or the raw
  bound for a snap-only candidate. It is `null` when there is no such candidate,
  including after meeting the optimization tolerance. It is not a lower bound
  on the entire rendezvous problem, and is not a promise of the next HTTP
  request (cache hits and repair work may intervene).
- `lower_bound_seconds` / `upper_bound_seconds` retain their global model
  interpretation; minute display bounds are derived once at publication.

## Tests

From the unpacked archive: `python -m pytest -q` (or
`python -m unittest discover -s tests -q`). Install the test dependencies first with `python -m pip install -r requirements-test.txt`. The tests use simulated HA classes
and synthetic Overpass responses, not a live HA installation or network.
`python tests/benchmark_routing.py` runs the local CPU benchmark.
`python tests/benchmark_graph_bounds.py` measures the open-node index and
solver-side evaluation separately.
Historical internal audit reports are not distributed.

## Model limitations

Map data can be incomplete or stale. GPS snap connectors are estimates, not
verified routes. Grouping, spatial GPS uncertainty and assumed walking speed
are approximations. Polar regions and antimeridian-crossing routes are not
supported by the current grid. If the map budget prevents further search,
results can be provisional. Car routing is an estimated model, not legal navigation or a parking guarantee.
Optional traffic observations are heuristic, not a future travel-time prediction.
Time-dependent access/speed limits, acceleration, signal delay and full via-way
turn handling are not included. Complex/conditional turn and access rules are conservatively
excluded rather than assumed passable. GPS sensitivity is supported for small static mixed/car graphs and selected strict-GPS car traffic scenarios, subject to the existing work and coverage limits. Mixed-routing-only traffic scenarios and recovered pedestrian snaps may have no estimate. GPS sensitivity is an estimate, not a certificate.
Previous-point hysteresis is supported for static car routing but disabled during
traffic estimation.

Map data © OpenStreetMap contributors — https://www.openstreetmap.org/copyright.

## Privacy and reporting

Never commit or share raw Home Assistant logs, configuration, `.storage`, local OSM extracts, caches, traffic responses, API keys, or GPS histories. Debug logs and diagnostic scripts may expose coordinates, tile IDs, entity names and local paths. Review and redact any shared output. Test fixtures are synthetic and do not require live credentials.

## Traffic snapshot lifetime (0.3.25)
A search freezes the traffic tile versions it acquires, even if their HTTP TTL expires while matching, routing or expanding the map. Expiry of the shared HTTP cache is unchanged. `traffic_refresh_due` and `traffic_tiles_past_ttl` describe scheduling, not an invalid route or a loss of conditional model quality. The next refresh can reuse only currently fresh entries. New requests respect the stationary-refresh setting as described above (v0.3.28). No artificial TTL extension or persistent traffic cache is introduced.

Vector matching is reused after a graph change only when every candidate grid cell, candidate geometry, road class and directed arc is exactly unchanged. A newly added competing road invalidates the affected tile. Raster matching and aggregate overlays are rebuilt. Car-only/zone scenarios also avoid building unused walking profiles with traffic enabled.

The traffic network time budget counts time spent in fetches, not CPU matching/route solving; request and iteration limits still apply. A useful intermediate traffic route may be published without absolute schedule timestamps while local or online map expansion continues.

Static all-snap, closure-free attachment bounds are used to distinguish a geographically sealed search from an unresolved local matching gap. Only when the outside lower bound excludes a route improving the verified incumbent by the requested tolerance may map expansion stop on this basis. The local result remains provisional. Fixed-target A* accepts validated frozen traffic costs, including closed and piecewise arcs, and uses the same conservative speed cap.

Finite ambiguous vector hypotheses on fully evaluated edge tiles use a conservative interval from static cost to the worst plausible observed whole-edge rate. No speed is assigned to the ambiguous road. Unknown speeds and possible closures retain an unbounded upper cost. An upper witness may traverse a bounded ambiguous edge at its pessimistic cost, explicitly reported by `traffic_ambiguity_upper_used`. This is conditional on the existing geometric/OSM model, not an OpenLR decode or a guarantee about real traffic. Matcher grid cells are also reused with copy-on-write after an exact geometry-prefix check.


### Incomplete local PBF extracts (v0.3.28)

If a way references a missing node whose position is unknown, the index cannot certify the extent of that way. A globally uncertain extract reports `osm_pbf_status: incomplete_extract` and logs a warning once per source version. Local tile extraction is skipped and Overpass remains the fallback. Use an extract containing complete ways (or repair the missing references) to restore certified local coverage. No configuration or index migration is necessary.


### Geometry-only matching cache (v0.3.29)

Vector matching has a separate, bounded per-profile RAM LRU (8 MiB estimated
object footprint, at most 16,384 feature entries). Exact ordered geometry,
road category, directional metadata and closure-matching policy identify an
assignment. Speed values, raw provider polylines, OpenLR references, HTTP tiles
and traffic cost overlays are not retained in this geometry cache. Each fresh
response supplies its own speeds and closure state. Identical reconstructed
profiles can reuse the assignments; a changed graph does not reuse this cache.
Existing exact candidate-domain checks still govern reuse of pinned tile
intervals on graph expansion. No expired traffic observations are promoted
into a new search, no HTTP TTL is extended, and no geometry cache is written to
disk. Use this derived-data reuse only under applicable provider terms that
permit it. Debug `TRAFFIC geometry cache` reports hits, misses and estimated
memory; the final `MODEL` log reports the published proof and bounds.


### Debug logging

For normal troubleshooting, enable only the integration logger:

```yaml
logger:
  logs:
    custom_components.meetup: debug
```

Normal debug output uses compact refresh, map, solver and traffic summaries. Identical fast refreshes are suppressed until a state change or a 60-second heartbeat. A refresh still running emits a WAIT line every 15 seconds with its current phase; slow phases report elapsed time. Overpass logs separate response-header, body and parsing time. PBF indexing reports phase progress at most every 30 seconds plus transitions.

For a short targeted investigation, explicitly enable `custom_components.meetup.detail: debug` (or a specific module's `.detail` logger). This is opt-in even when the parent integration is set to debug. Detailed diagnostics may include coordinates, entity identifiers and tile indices; remove that setting again before sharing logs.


Certified vector traffic refreshes may request previously used missing tiles before solving, and coalesce nearby expirations within at most 30 seconds (25% of configured TTL). Early refreshes count toward the existing traffic budget, keep still-valid pinned data on failure, and never replace data after model evaluation begins. All updated bounds are recomputed. The compact debug log reports exclusive phase time, snap-component diagnostics and the uncertainty status; redundant fast successful Home Assistant coordinator lines are filtered.

## Route visualization (0.3.40)

Each configured slot has a Route distance sensor (km), available only for mobile sources with a published route. Its `geojson` attribute is the complete GeoJSON FeatureCollection; `geojson_foot`, `geojson_car`, and `geojson_snap` contain the respective network paths and straight-line access/egress/GPS correction lines. Strict GPS correction has `charged: false` and is not included in the route distance. The map-free local estimate is marked as a straight-line estimate. Grouped walkers share the modeled group start and route; `grouped_start` indicates this approximation. No path is invented if a witness is unavailable. Route geometry follows the chosen nominal/upper witness, including a retained preferred point, and is not an independent navigation recommendation. GeoJSON is excluded from Recorder attributes and diagnostic exports; it is available in live entity state. The route sensor uses the solver's modeled distance, not GPS history.

Example for [ha-map-card](https://github.com/nathan-gs/ha-map-card) (substitute your actual entity IDs):

```yaml
type: custom:map-card
entities:
  - entity: sensor.meetup_route_distance_1
    geojson:
      attribute: geojson
      color: '#3388ff'
      weight: 4
      hide_marker: true
  - entity: sensor.meetup_route_distance_2
    geojson:
      attribute: geojson
      color: '#e67e22'
      weight: 4
      hide_marker: true
```

## Walking GPS sensitivity recovery (0.3.42)

Every covered pedestrian GPS scenario retains its original coordinates and is
first evaluated with the ordinary routing model. If the nearest attachment
fails, the same local snap recovery used by the nominal walking solver is tried;
fixed zones also use their ordinary target-radius expansion and start recovery.
Connector distances remain charged, and no water or land classification is used.
As of 0.3.44, calculation stops at a definitive failure; a numerical estimate
is withheld if any scenario cannot be solved on the available graph. `uncertainty_recovered_scenarios` counts
successful fallback routes. Scenario recovery is offline; it does not initiate
additional map downloads. Open or inconsistent map components are not assumed
closed. Existing mixed/car sensitivity limits are unchanged.

## Coordinate mirrors and travel mode select (0.3.43)

Each configured slot has a read-only `device_tracker.meetup_coordinate_source_N`
that follows the selected source's original coordinates, GPS accuracy, name and
entity picture independently of the routing calculation. It updates on every
source state change, including movements below the routing threshold. A zone
uses its exact centre with zero GPS error. Invalid or unassigned sources have no
location. MeetUp-generated trackers remain excluded as routing inputs.

`select.meetup_travel_mode_N` exposes the four options `stationary`, `walking`,
`car`, and `taxi`. Taxi is exactly the previous Car + Mixed Routing combination;
Car is the previous strict GPS model. The selection updates the existing routing
flags atomically. The existing `switch.meetup_traffic_mode_N` is available in
Car and Taxi; its preference survives other modes. Zones force Stationary while
preserving the latent mobile selection. A fresh setup defaults to Walking for
mobile sources. No migration of old mode switches is included; use a fresh setup
and update dashboard references. All underlying routing/traffic algorithms remain
unchanged.

Example map markers for two slots:

```yaml
type: custom:map-card
title: MeetUp
entities:
  - entity: device_tracker.meetup_meeting_point
    color: '#e53935'
  - entity: device_tracker.meetup_coordinate_source_1
    color: '#1976d2'
  - entity: device_tracker.meetup_coordinate_source_2
    color: '#e65100'
```

## GPS sensitivity and mode cache audit (0.3.44)

Walking GPS sensitivity stops after preflight or an unrecoverable sample; all
samples still use ordinary snap recovery before rejection. Planned sample count
is distinct from completed and failed samples. Expanded nominal zones use their
actual attachment radius in the reverse-search batch. Car and Taxi have separate
mode snapshots and persisted warm map windows. No water-specific rules.


## Reload-free source configuration (0.4.2)

All four slot entities are loaded once, hidden when inactive and unavailable outside the applied dimension (optional departure timestamps remain independently opt-in). The source selects follow the draft count. Use `number.meetup_coordinate_source_count` (2–4, step 1), and `number.meetup_walking_speed_1` through `_4` (1–12 km/h). Draft source IDs are stored separately from applied IDs; only complete, validated configurations are committed together. Count changes are debounced for 0.5 seconds and applied under the maintenance lock, retaining the coordinator, graph, PBF provider, tile and traffic caches. No HA reload or 30-second registry delay is required. Same-count edits are staged immediately; routing waits for all sources. Global configuration settings still use the normal HA reload. Fresh setup required; no migration is supplied.

Version 0.4.3 makes invalid or incomplete draft controls unavailable when their
source no longer matches the applied source. Source changes show one continuous
initializing status until the new calculation publishes. The source catalog is
started before entity setup; source identity changes reset local PBF window hints,
not the graph or permanent cache. Walking speed edits do not reset those hints.

### v0.5.2: Car routing audit

The geographic centre of a selected zone is the destination. Its Home Assistant radius does not terminate routing. Strict Car starts retain uncharged GPS correction; at the destination, actual directed pedestrian egress and the final safe pedestrian snap are included in time and route geometry. Walking-only zone routing prefers the nearest safe pedestrian attachment before explicit recovery. Traffic evidence and global geographic bounds are separate; an incomplete local traffic model may defer map expansion without claiming global optimality. No migration or cache deletion is required for this patch.

### v0.5.3: Closure egress and blocked-start audit

The existing strict Car GPS projection can be the final stopping point with zero car travel and a mapped pedestrian leg to the exact zone centre, even when the road is closed to vehicles. If this is impossible, an explicitly uncertain, confirmed-open public-road GPS recovery is limited by the reported GPS accuracy, configured recovery limit and available map coverage. Tiny endpoint-only closure overhangs remain ambiguous rather than hard-closing adjacent roads. Graph bounding boxes and obstacle-filtered attachment geometry are cached by graph generation; oversized short-trip active windows are compacted once per seed/mode configuration without deleting persistent tiles. No migration or cache deletion is required.

### v0.5.4: Car audit follow-up

Zone egress completeness now uses two-sided boundary distances, minimum driving time, and sealed pedestrian components. Local walking graphs are reused by tile content. Tiny endpoint closure slivers are discarded only when the same feature supplies a genuine closure on a connected adjacent edge; isolated slivers remain ambiguous. Optional fixed-Car GPS sensitivity is work- and time-bounded, using the existing open-node index. Blocked starts are detected after preserving legal partial drives, including for mobile meetings. Graph-dependent memos are released on graph replacement and cache reset; prefetch tolerates 3 km of movement and unrelated closures. No migration or cache deletion required.

### v0.5.5: Traffic/map scheduler

A rejected speculative nominal gate now falls back to the real optimistic proof and cannot set map-expansion priority. Conditional GPS/zone egress recovery can fetch traffic evidence once static map coverage is ready; it remains uncertified, and an unfinished static map cannot be deferred. GPS recovery retains a strict coverage margin. Local zone walking graph fingerprints are checked in the worker and memo updates committed on the event loop; an uncovered wider recovery domain builds its full graph only when actually requested. No migration or cache deletion required.

### v0.5.6: Automatic slow-calculation logs

Every refresh captures detailed internal logs in memory, even without enabling Home Assistant DEBUG. Only refreshes taking strictly more than 30 seconds are written to `/media/meetup/meetup-slow-*.log` (fallback: `<config>/meetup/slow-logs/`). A single running checkpoint is written after the threshold; the completed/cancelled/failed refresh atomically replaces it with the final log. Each capture is limited to 8 MiB of records, retaining the start and most recent details with explicit omission notices. The newest 20 log files per directory are kept. Logs contain private GPS coordinates, entity names, routes and timings; review before sharing. API keys and common credential/URL patterns are redacted. No debug configuration, migration, or cache deletion required.
