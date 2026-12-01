# Multimodal taxi development — milestone history

**Current status (v0.5.0):** The layered Taxi runtime is wired into the coordinator and is intended for controlled field testing. The sections below record historical milestones in chronological order; early statements that dispatch is disabled refer only to those earlier snapshots. Global rematching and continuous-transfer certification remain conditional, not unrestricted guarantees.

This draft deliberately does not enable the new model in Home Assistant.

- Separate walking and car profiles, with an explicit one-way layer state
  machine: WALK_ACCESS -> DRIVE -> WALK_EGRESS. Walking only is legal.
- Transfer domain: shared nonnegative OSM nodes with identical coordinates
  and at least one open car stopping edge. The transfer witness records that
  edge and position. Boarding cost defaults to zero.
- A single synchronized heap; turn state retained only by the car profile.
  No pairwise routing for possible boarding/alighting points.
- Starts and fixed-target projections are explicit, prevalidated attachments.
  The caller is responsible for GPS connector/snap selection.
- Continuous minimax on shared terminal segments, finite transfer model.
- Local frozen overlay, per-source traffic preference and optional verified
  stopping predicate. These are building blocks, not a traffic certificate.

Next integration gates (not implemented by this milestone):

1. Exact legal interior transfer domain and proof (including traffic cuts),
   GPS attachment/recovery and end-domain handling.
2. Global map/open-node certificate across layers and adaptive tile search;
   lower/upper traffic proof including transfer support and all driven arcs.
3. Coordinator dispatch, uncertainty, route geometry, sensor metadata and
   live/replay/benchmark tests. Maintain existing strict Car semantics.
4. Only then change the release version, merge and publish.

The old engine is unchanged; no production result uses the new solver.

Second milestone: explicit stopping intervals are intersected with continuous
arrival envelopes; route witnesses include car stop support and per-layer
GeoJSON. A conditional local frozen lower/upper pair validates pointwise cost
ordering. First-attachment prefix labels include DRIVE, even when it is not a
legal terminal layer; conservative cutoffs are retained when pruning. These
adapters are not yet wired to actual OSM coverage and TomTom observation
certificates. No production dispatch or release version change.

Third milestone: finite interior transfer candidates at shared GPS projections
and frozen traffic/eligibility boundaries. Split views preserve original arc
identity and turn-state semantics, and translate all route witnesses back to
original edge fractions. Existing profiles are not mutated. The candidate
set is still finite; arbitrary continuous transfer optimality is not claimed.

Fourth milestone: an offline GPS adapter uses the existing safe projections and
strict public-road snap helper. The local frozen pair unites all finite transfer
candidates before comparing lower/upper models and skips the upper search when
the optimum uses no traffic-dependent car legs or transfers. A synthetic grid
benchmark is separate from Home Assistant and runs in PR validation. The adapter
still needs the production snap recovery and coverage/traffic orchestration.

Interior split safety: at a virtual car vertex, both the strict start and boarding
carry a specific original directed arc token. Parallel ways cannot be switched
mid-segment. A position on the boundary of a closure may use the open adjacent
child of the same original segment. Stopping support is checked against the
actual car edge at a synthetic vertex.

Continuous terminal alighting: for a mobile meeting, add the DRIVE arrival
lines on the same eligible shared segment to the terminal pedestrian envelope.
Their witness ends with an explicit zero-cost alighting at the selected fraction.
For piecewise constant traversal rates and constant transfer penalties, holding
the sequence of original directed arcs fixed gives an affine cost in each
interior boarding/alighting fraction. Its domain is cut by endpoints, source/
target projections, eligibility and traffic-rate boundaries, and (for mobile
meetings) the destination fraction. An extreme point attains the minimum;
coincident board/alight without progress is dominated by walking. This is the
basis for the finite splits plus continuous terminal envelope. The proof still
needs independent review and coverage for every allowed topology/restriction
case before this can be advertised as unrestricted continuous optimality.

Frontier-proof counterexample: an unknown parallel way sharing both endpoints
of a known segment may introduce a new transfer inside that segment. An
open-node-only bound can then overestimate the first new attachment. The
conditional layered_attachment_lower adapter also encloses every old segment
with two open original endpoints and includes a conservative geometric lower
bound for each taxi source. Its premises (clean additive topology, full-way
query completeness, sealed snaps, complete frontier, valid relaxed costs) still
need to be checked by the real coordinator before passing bounds to certification.

Geographic integration gate: geographic_proof computes a static local / outside
lower bound independently of any nominal or pessimistic traffic ETA, verifies the
full attachment radii and clean map, and weakens the outside bound for unknown
interior incidence on overhanging ways. Strict Car mixed cases deliberately use
only a global geometric lower bound until main-component stability is proven.
This is a conditional finite-transfer-model bound, not a proof of arbitrary
unmodeled transitions or incomplete OSM data.

Traffic milestone: a separate lazy refinement driver uses the existing pinned
Run/client quota and time budgets and Matcher. It fetches original edges on the
static, nominal and verified routes, including boarding/alighting support.
Unknown arcs are removed only from the upper model, and upper piecewise rates
retain closure boundaries. The lower model stays static across rematching.
The driver supports existing traffic strategies, with a conservative local
proof and bounded requests; provider and coordinator integration tests remain.

Snap recovery milestone: normal obstacle-safe projections first, then local
alternatives on sealed nearest walking components, then wider configured GPS
and fixed-target domains. Strict Car retains a valid normal public snap and
never charges its GPS correction. Open components and incomplete attachment
radii remain pending. Recovery is conservative and does not claim that a
feasible alternative certifies the original nearest-snap policy globally.

Uncertainty milestone: deterministic GPS offset sampling uses staged recovery
and the exact same frozen cost model. Mobile meetings are reevaluated both
at their exact selected network point and at the reoptimized point. Fixed
anchor scenarios are included, repeated cases deduplicated and work bounded.
Incomplete coverage, failed recovery or unavailable selected routes yield
unknown time uncertainty, not a misleading partial range.

Traffic refinement follow-up: the local optimistic model now incorporates
known complete vector costs/closures and optimistic green costs, with unknown
arcs kept static. The next requests follow the current optimistic witness, not
an immutable static path. The static model remains separate for conservative
geographic/rematching bounds.

Coordinator milestone: Taxi now dispatches to the layered runtime on this draft
branch. Walking and strict Car-only still use the original solvers. Both profile
graphs are built for Taxi, including taxi-only configurations; results retain the
existing HA route, duration and traffic metadata contract. Static memoization,
pinned traffic refinement, snap recovery and frozen sensitivity are wired into the
maintenance-locked coordinator. A conservative publication gate hides unverified
traffic estimates; no-car taxi itineraries need no traffic observation. Version
and release remain unchanged until end-to-end validation and proof review.

Integration audit: historical tests that mock solve_profiles are retained on the
legacy dispatch, with new real layered runtime tests covering expanded recovery
and full refresh/publication. A recovered alternative remains provisional
until snap-policy stability is established. Exact previous network meeting
points can be held only within the current static global error budget. Cached
layered problem contexts are cleared on graph activation.

Geographic integration follow-up: the strict Car component check now waits only
on open competing LOCAL snap components (the original public-road semantics).
The static solver exports all-layer prefix labels for the original open-node
index. First-new-arc lower bounds strengthen geometric escape bounds, while
possible new interior transfers still relax them. The proof remains conditional
on a clean additive OSM snapshot and a complete sealed attachment domain.

Final proof separation: local optimistic traffic bounds are not promoted to
rematching-safe global bounds without matching-domain stability. Geographic
sealing can still stop irrelevant tile expansion while local traffic optimality
is reported independently. Evidence TTL remains relevant when traffic caused
a walking-only itinerary to replace the faster static taxi route.
