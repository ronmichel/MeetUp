# Layered model correctness and its limits

## Dominance theorem (same explicit domain)

Fix one finite OSM/profile generation, the same source hypotheses and
physical speeds, the same immutable road-cost model and legal stops, and
the same physical meeting/target domain. Replace one source's walking or
strict Car mode by Taxi, keeping the other sources unchanged.

A walking witness maps to the WALK_ACCESS layer with the same charged
initial projection, same directed arcs, same cost and same terminal
identity. It requires no ride. A strict Car witness maps to the DRIVE
layer using its identical zero-time normal GPS hypothesis, same
directional partial arc costs, same turn states and same legal terminal
stop. For a fixed zone, its mapped pedestrian egress is an explicit
terminal cost and witness rather than a straight connector. An existing
vehicle projection on a closure may be used for a mapped zero-drive
egress, but does not permit a new closed-road stop or illegal departure.
The split view preserves original turn rules and directed arc costs.

Thus each reference feasible tuple of routes maps to a feasible tuple
with identical individual times. Taking the minimum of the maximum
arrival time over a superset cannot increase the optimum. This argument
applies to one or more replacements and two to four participants,
conditional on the same explicit attachment/terminal hypotheses.

## Interior transfer and minimax scope

The search uses exact piecewise linear arrival envelopes on each
eligible terminal segment. Optional early interior probes establish
feasible incumbents only; they cannot eliminate an alternative without
an admissible priority bound. The final envelope pass remains required.
For fixed routes on a shared segment, piecewise affine traversal costs
can change slope at arc endpoints, explicit source/target projections,
or traffic/stop cuts. Equal board/alight positions represent zero ride
length, not a negative or uncharged new connector.

The implementation does **not** claim a proof over arbitrary continuous
parking positions outside the explicit target set, new OSM topology,
unobserved road costs, or future rematching. The full continuous transfer
theorem would additionally need to establish all eligibility boundary
cases, including changes in the permitted target radius/egress domain.

## Recovery policy is not a set inclusion theorem

The normal Car GPS hypothesis assumes a vehicle is on the relevant
public road; the Taxi walking access model cannot silently turn a larger
physical walking distance into a free GPS correction. Walking recovery
can admit another legal projection only after the normal network
hypothesis fails. A successful mixed route does not itself establish that
every hypothetical pure-mode recovery branch was searched. Therefore an
unconditional inequality between independently recovered legacy results
is not proved. Keep those assumptions explicit rather than manufacturing
a faster route through an uncharged expanded snap.

## Geographic and traffic scopes

Static frontier bounds rely on sealed attachments, clean additive OSM
coverage, admissible caps and the open-node/interior-attachment index.
The stronger local traffic bound is conditional on the frozen matched
domain. Its combination with the static geographic frontier is not a
guarantee about future provider snapshots or arbitrary rematching.
A missing feasible upper witness or exhausted work/network budget is
not an optimality certificate.

## Joint recovery reference interface (AP8)

The experimental `iter_joint_recoveries` enumerates complete reference
configurations (each Taxi can remain Taxi or be replaced by Walking or
Car). For each configuration it runs the existing conditional recovery
policy, including Car's separately configured GPS recovery radius. A
feasible reference is lifted into a separate Taxi problem with the same
charged walking or strict vehicle starts and mapped targets. A failed
reference is retained as unresolved evidence, not silently discarded.
The lift never unions roots across different conditional configurations.

This interface is not yet wired into the production coordinator. Before
doing so, the branch manager must maintain admissible bounds over all
unresolved domains and refine them against one pinned traffic snapshot.
A locally feasible reference is not by itself a proof of its geographic
or traffic recovery conditions.

## Bounded joint reference ledger (AP9)

`search_joint_recoveries` visits the native domain first, then orders
reference configurations by an admissible geometric relaxation of the
**lifted** Taxi model. A Walking reference still has Taxi's possible
travel speed but no free GPS correction; a Car reference can have its
configured recovery radius. A physical-geometry contract is explicit;
otherwise the presolve lower bound is zero.

Only a feasible witness in the same invocation may prune a branch.
Budget-deferred, pruned and unresolved branches retain their lower
bounds. A bounded exact-result cache shares solves only for identical
sources, target attachments, target coordinate and geometric mode in
the same frozen graph/overlay/stopping domain. Large boundary-label
results are not retained in that cache.

The ledger reports a local finite-domain gap. It is not a global map
or future traffic certificate. The static incumbent must never prune
a later traffic snapshot; each new model requires a fresh ledger.
Coordinator/traffic integration still requires a shared provider
refinement loop and global geographic/continuous-domain proof.

## Spherical radius partition (AP10)

The fixed-zone road domain now includes the intersections of the actual
great-circle road geometry with the configured target radius, not just
the nearest projection and OSM endpoints. Distance along a shorter
great-circle arc is monotone between projections of the target and its
antipode. Crossing roots are bracketed inward to floating-point precision;
no fixed-distance sampling is used. Closed intervals, including a
representable tangent, are retained without merging excluded gaps.

These candidates must still have a real directed walking egress via
`ZoneApproach`. No new straight-line connector is introduced. The same
zone approach is used by Car and Taxi. The shared partition primitive
preserves short distinct cuts for the split topology.

This establishes the geographic radius boundaries, not yet the full
continuous transfer theorem (in particular coupled boarding/alighting
and all endpoint/eligibility cases). It does not upgrade the global
optimality scope.

## Continuous transfer theorem and exact small-cell oracle (AP11)

### Model and theorem

Fix a graph generation, a conditional recovery domain and an immutable
road overlay. A *template* specifies a directed access walk, at most
one ride, a directed egress walk and one common terminal segment, or a
fixed explicit target. Every variable endpoint is in a homogeneous
closed interval of the corresponding physical segment. All turn states,
stopping, access and zero-length transition rules must be verified for
the whole template, including its boundary. Distinct ways are not
identified just because their coordinates coincide.

Let z contain the zero, one or two transfer fractions and x denote the
canonical terminal fraction (a constant for a fixed target). Within a
template the cost is affine:

    C(z,x) = b + a_0*z_0 + a_1*z_1 + m*x.

The feasible set is defined by interval bounds and coordinate-order
inequalities. An order can only compare fractions on the same canonical
physical segment. Reverse traversal reverses that order. In particular
boarding and alighting on a single directed subsegment require the
appropriate order, and alighting followed by walking to a variable
terminal can couple the alighting position to x.

For fixed x the feasible transfer polytope is compact. A linear optimum
exists at a vertex. At any vertex, every connected equality block of
transfer coordinates is pinned to at least one interval endpoint or
to x. Otherwise the entire block could be shifted in either direction
without violating any constraint, contradicting extremality. Therefore
a fixed-target optimum is attained at interval endpoints, including
coincident transfer coordinates where allowed. A moving-target optimum
requires in addition the assignments z_i = x. Enumerating all such
vertex assignments and intersecting their feasible x intervals gives
affine arrival lines with actual transfer witnesses. Their lower
envelope is exactly the optimum for the closed template.

For multiple participants, first form each source's lower envelope over
its feasible templates, then minimize the maximum of those envelopes.
On intervals between endpoints and pairwise line intersections the
active affine functions are constant in identity, so a minimax optimum
is at an endpoint or intersection. The common x need not be a fixed
transfer cut. Isolated feasible points are retained.

### Reference implementation and limits

`multimodal_continuous.arrival_lines` implements this elimination for
at most two transfers; there are at most five assignments per variable
(four interval endpoints plus x), hence at most 25 assignments per
template. `exact_minimax` provides a small independent reference oracle
using rational arithmetic on the supplied numerical coefficients and
domains. It retains equalities, zero slopes, tiny distinct slopes and
closed singleton domains. It reconstructs the actual transfer fractions.
It does not round roots to a grid.

The theorem is conditional: the caller must partition at all cost,
attachment, stop and legality changes, and validate boundary witnesses.
A strictly positive ride cannot be replaced by a forbidden zero-length
ride. A prohibited boundary or an uncertain connector is not made legal
by taking the closure of a cell. Inward floating-point radius brackets
from AP10 are valid candidates, not an outward proof of the real domain.
Non-affine costs, timetables, open boundaries and incomplete topology
need separate admissible relaxations and verified upper witnesses.

### AP12 integration plan

1. Extract relevant directed cell templates from settled access/drive
   labels and mapped egress, not all OSM edge pairs.
2. Prove endpoints and actual transfer states; distinguish zero ride,
   boundary closure and turn-state semantics. For moving targets include
   the variable-terminal lines (alighting at x and any coupled cases).
3. Reuse the production piecewise-affine envelope where equivalent;
   keep the rational oracle in tests and diagnostics, off the hot path.
4. When a closed homogeneous reduction is not proved, retain a cell
   lower bound and feasible sampled witnesses, refine only if the cell
   can improve the incumbent. Budget exhaustion retains its gap.
5. Compare against exhaustive tiny directed graphs, LP/oracle cases,
   closure and reversal cases; reconstruct original edge witnesses.
6. Only AP13 can combine these bounds across recovery, map coverage and
   the same pinned traffic model. Do not promote the current finite
   model's certificate based solely on AP11.

The production solver and its current proof scope are unchanged by this
reference implementation. AP11 is not a claim of graph-wide continuous
optimality.

## Residual continuous cell branch-and-bound (AP12 core)

`multimodal_continuous_search.search_cells` implements a best-first
search over an explicit finite family of joint route templates. Each
root describes one common terminal domain, one template per source,
at most two transfer fractions per source, and their direction/order
constraints. The AP11 rational oracle minimizes the maximum of the
affine relaxed costs over the closed cell. The real feasibility and
actual costs are independently checked by a caller-owned verifier.
The lower model need not be tight, but must be admissible everywhere
in the real cell. An initial incumbent is revalidated through the
same verifier, not accepted as a bare travel-time number.

A feasible relaxed minimizer with matching objective closes a cell.
A proven-empty relaxation or caller-proven empty domain can be
excluded. Failure to verify a sampled point cannot exclude a cell.
In particular, a forbidden zero-length ride or a forbidden boundary
can be a valid lower witness without being an upper witness. Sample
a relative interior point of the relaxation and, when needed, bisect
the widest remaining coordinate interval into two closed children.
The union covers the parent, including the split position. Each
child inherits the parent's valid bound. All discarded-by-tolerance
bounds, stalled singleton cells and budget-deferred cells are included
in the reported minimum lower bound. No verified witness means an
infinite upper bound, not a proof of infeasibility.

The relaxation budget limits evaluated cells; root enumeration and
the verifier's own work must also be budgeted by the caller.
Cancellation propagates, and no search state is shared between
different traffic/recovery generations. Eight regression tests plus
250 independently computed affine intersections and 250 randomized
unions of closed cells compared with SciPy/HiGHS (including 16
infeasible unions and 250 budget-limited comparisons) pass locally.

### Remaining integration work

This is the continuous **cell engine**, not a graph-wide AP12 proof.
The production graph must still supply an exhaustive, lazily generated
family or a safe relaxation covering unenumerated path templates.
It must implement a verifier from real directed route witnesses and
use outward enclosures for any uncertain radius boundaries. The
existing production finite-domain solution cannot by itself furnish
that exhaustive family. Do not mark the Coordinator's existing
optimality scope as continuous based on this engine. Rational
arithmetic is limited to residual/reference work. Performance on a
full regional OSM graph and real traffic must still be measured.

### AP12.2: lower bound for unenumerated loaded-graph templates

`multimodal_graph_relaxation.relaxed_graph_lower` gives a complementary
bound that does not require enumerating individual templates. It is
conditional on the same loaded physical graph and the supplied recovery
roots. Relax both profiles to their undirected union metric graph;
drop turn, mode, boarding and stopping restrictions, all snap costs
and the partial distance along each root edge. Treat its two endpoints
as zero-cost roots. A true continuous transfer at an unsplit shared
physical segment maps to a path in that metric graph, with no greater
length. Parallel edges may use the shorter length and matching node IDs
are deliberately allowed to connect even in the relaxed model.

For moving sources i and j, concatenate their true routes at the meeting
point and reverse the second route. With admissible speed caps v_i and
v_j, the relaxed shortest root-set distance D_ij is at most
(v_i+v_j)*T. Thus max_ij D_ij/(v_i+v_j) is a lower bound. For fixed
destinations, relax every terminal attachment to both endpoints. A
possible mapped parking segment intersects the zone-radius ball only
if each endpoint is within radius plus segment length. Include this
outward superset (with the existing spatial safety margin) as well as
all explicit mapped road edges, and drop pedestrian egress cost. This
avoids relying on inward-rounded AP10 radius intersections as a proof.

The bounded Dijkstra searches use existing indices and downward-rounded
distance accumulation. If the work budget expires, the heap frontier
is a lower bound for each target not yet reached; it is not infinity.
Missing indices default to a zero bound, not a costly regional rebuild.
Only explicit opt-in permits building indices outside the settled-state
budget. The bound is for the local graph and finite **source** recovery
hypotheses; unseen OSM edges and other GPS domains require their own
bounds. Combine with the cell engine only with a common graph/cost
scope. In particular a finite-domain shortest travel time is not a
lower bound on unenumerated continuous routes.

The six new unit tests and independent Floyd-Warshall comparisons on
randomized small union graphs (300 draws, including budget-limited
searches and fixed targets) pass with isolated graph interfaces.
Integration into the production recovery/traffic/geometry ledger and
benchmarks on full profiles remain open. This relaxation is not an
exhaustive generator or verifier of the residual path templates.

### AP12.3: optional refinement of real LocalProblem witnesses

`multimodal_refinement.refine_loaded_problem` connects the loaded-graph
relaxation to the existing directed solver. First solve the ordinary
finite problem in the supplied immutable overlay and stopping domain.
Compute the independent graph and root-aware geometric lower bounds.
Only if their gap is not already within tolerance, examine a bounded
number of real shared-segment intervals or mapped zone parking domains.

Order cells by conservative via-position geometry (the interval is
enclosed by its midpoint and half arc length). Retain separate segment,
interval, sample and graph-settlement budgets. Sample eligible radius
boundaries, singleton targets and selected interval midpoints. A new
parking attachment must pass the actual ZoneApproach radius and mapped
egress cost check. A new shared transfer must use the identical
physical segment. Group candidates in batches and rerun the existing
SplitTopology / LocalProblem solver under the same overlay, arc and
stop constraints. Preserve the best real witness and its matching
problem. Rejected samples need not trigger another solver call.

The result's lower bound remains the independent loaded-domain
relaxation, never the travel time of the finite candidate solution.
Unvisited, pruned and unresolved cells therefore cannot yield a
spurious optimum. The exact cell engine is available where complete
homogeneous path templates are supplied; the graph adapter does not
yet extract every such template or replace its numerical proof.
Consequently this is a bounded improvement method with a conservative
gap, not a guarantee of closing the continuous-domain gap for every
regional graph. Missing cached segment indices do not trigger a new
graph-wide scan. The production Coordinator and its shared traffic
refinement are not yet changed.

Two isolated adapter mechanics tests passed locally. Two additional
real-profile integration tests exercise mapped zone improvement and
the moving Taxi baseline witness; these require the repository CI.

## Joint-domain and pinned-snapshot orchestration (AP13.1)

`multimodal_global.plan_joint_domains` maintains a geometry floor for
every complete conditional reference configuration. Native Taxi, the
all-Car replacement and the all-Walking replacement take priority;
other configurations are ordered by their geometric floors. The
default branch budget is five. A finite candidate optimum from AP9
is never substituted for a continuous-domain floor. A static upper
witness may prune using an admissible floor only if traffic is disabled.
The pure-mode references use strict dominance (no tolerance discount).
Failed and budget-deferred branches retain their floors. The static
recovery policy and graph generation remain explicit conditions.

`refine_joint_domains` uses one pinned traffic Run for all feasible
evaluated branches. It divides the remaining request and iteration
budgets, restores their original caps on exit, and does not reset
the time or memory budget. After snapshot growth or replacement of
an observation, stale results are evaluated again with network access
disabled. The fastest verified upper witness on the final snapshot
wins; nominal routes are considered only if no verified one exists.
Retain expiry metadata from all evaluated branches and prioritize the
selected branch's witness tiles in bounded prefetch hints. Otherwise a
walking winner could lose the refresh trigger for a now-slower car
alternative. Snapshot generation compares live object references, not
reusable object IDs. No frozen finite optimistic travel time is
promoted to a global continuous lower bound.

Six isolated scheduling tests exercise the new Python code
with stubbed recovery and traffic providers. The full graph/provider
integration still requires CI. The production Coordinator is not yet
switched to this ledger. Subsequent steps must handle global versus
finite proof scopes in the publication path, mapped/continuous
refinement, map-expansion decisions and GPS uncertainty consistently.

### AP13.2: production joint-domain selection

The layered Coordinator uses the joint plan on each immutable graph and
input generation, including the configured expanded pure-Car radius.
The native, Car and Walking reference outcomes remain distinct. The
fastest feasible static lifted witness is used; traffic branches are
compared using the final shared Run. The map-search radius/free GPS
envelope covers all reference domains, rather than only the winning
branch. Fixed-target frontier filtering cannot exclude a source just
because it was not the bottleneck in the currently selected branch.

At this intermediate stage the global continuous lower bound is the
minimum of the AP13.1 branch geometric floors. The prior finite proof
is retained as a separate diagnostic and not used to certify the joint
continuous optimum or stop map expansion. Final traffic publication
must retain the joint floor instead of substituting the winning
branch's optimistic finite time. This intentionally makes some formerly
certified finite-only cases provisional until AP13.3 strengthens the
bound. Native-only uncertainty and previous-point hysteresis are not
used for the new joint result until their matching domain is proved.
No new migration, configuration option, or legacy Car/Walking dispatch.

The shared scheduler also preserves a traffic-independent reference
witness when the lifted static optimum drives but the reference walks.
Only unchanged route layers and unchanged walking attachments are
eligible; raw Car-to-Taxi witnesses require a translated DRIVE root.
This verified upper is available even without a traffic API key.

Map pruning uses the verified joint upper bound without a tolerance
discount, preserving strict reference comparisons. With no verified
upper, nominal/static traffic routes can guide ranking but cannot
exclude frontier cells. The old winning-source bottleneck filter is
disabled for joint fixed-target searches. The prior native-only
uncertainty estimate is explicitly unavailable rather than misleading.

The selected route retains its original `snap_domain_m` (list in
effective-source order). `multimodal_search_snap_domain_m` is the
separate envelope for map expansion; `gps_free_snap_m` remains the
conservative joint free-displacement bound. The legacy paid-access
regression now explicitly checks the native reference and the faster
independently recovered Car winner, including the original download
budget, rather than expecting the native hypothesis to always win.

### AP13.3a: continuous bounds for all loaded recovery choices

A static finite optimum is not a continuous lower bound. The new
`continuous_domain_bounds` instead uses the maximum actual OSM arc
speed, including the walking speed where relevant, and immutable strict
GPS hypotheses recorded by the staged policy. A missing hypothesis keeps
its full radius; a recorded empty hypothesis is distinct. A strict Car
normal projection, if present, cannot be widened by a later stage on
the same loaded graph. The minimum over ALL configurations retains
deferred and unsuccessful references.

The union graph is relaxed across all possible root edges within the
full outward-expanded source radii and, for fixed destinations, all
potential parking and walking target edges within the expanded target
radius. Both directions and profiles are allowed, root/terminal
partial distances and connectors are dropped. Bounded multi-source
Dijkstra gives an independent metric lower bound even for unenumerated
continuous transfers. Missing indices, oversized profiles or exhausted
budgets weaken rather than falsely complete the bound. A contradiction
with a real static witness falls back conservatively. Speed-cap scans
are cached on the immutable profile; the joint bound is cached with
the exact graph and input generation.

Separately, a clean additive full-way extension with known source
edges may first attach at an open base node or an interior position
on an existing segment whose two endpoints are open. Geometric
midpoint enclosures include the entire segment, and all GPS radii
remain relaxed in this scope (not the currently selected projections).
No finite Dijkstra prefix label enters this estimate. The minimum of
the full-radius loaded bound and this outside bound is conditional on
those premises. Work-limited outside scans retain a zero bound.

**Do not confuse the scopes.** Full-way Overpass selection by nodes
does not by itself exclude an unseen long way passing through an
apparently covered GPS ball. A previously unknown source edge can
bypass the first-known-incidence argument. The global published bound
therefore remains the conservative physical geometry floor; loaded
continuous and known-source extension bounds are exposed separately.
The production publication path is not yet allowed to turn these
conditional estimates into an unconditional geographic certificate.
No claim of a universal speed or latency improvement is made until
full CI and benchmarks. The next integration step must use the loaded
gap for bounded candidate refinement and resolve the remaining
attachment-coverage premise before stronger global certification.

### AP13.3b: bounded adaptive improvement of verified joint witnesses

The loaded continuous lower bound can now prevent redundant refinement:
if it already reaches the selected feasible upper within tolerance,
there are no extra solver calls. Otherwise refine evaluated branches in
order of admissible floors (finite times only break ties). Reuse each
branch's real finite incumbent instead of solving it again. The
existing AP12 interval sampler is bounded by a shared maximum of two
extra solver calls, eight samples and 512 scanned segments per map
search, not per recovery branch or tile activation. Initial interval
creation is bounded separately. Profiles over 50,000 combined edges,
unsealed snap coverage, deferred wide recovery, cache-only retries
and traffic pause skip optional refinement. The limits are initial
engineering defaults, not measured regional performance guarantees.

Static refinements are cached alongside the immutable joint plan but
do not modify the original reference outcomes. Traffic refinement
runs only after comparison on the final pinned snapshot and only
uses verified upper witnesses, the matching upper overlay, allowed
arcs and legal stop intervals. No new HTTP calls are made. A strictly
faster real witness from another branch can win; a rejected sample or
worse result cannot replace the original. Restore the selected route's
matching domain and update its evidence hints and expiry information.
An expanded candidate domain invalidates comparison with the old
finite optimistic optimum; suppress that diagnostic rather than
clamping it into a false certificate.

This uses AP12's bounded candidate refinement; it does not enumerate
all affine path templates, close every continuous interval or resolve
the unknown-OSM-attachment premise. The global geometric floor is
unchanged. Unexamined branches and intervals still retain their
independent bounds.

Shared-segment sampling gives priority to the actual feasible witness's
segments rather than regional insertion order. This is a ranking hint
only; untouched intervals remain covered by the independent floor.
A transient budget/coverage skip is retried when the same cached
static plan is later eligible; a completed bounded refinement is
reused. Candidate changes below numerical roundoff do not displace
the incumbent.

Local verification: nine isolated regression tests (including six joint
scheduler tests and the three non-OSM adapter cases) and 2,500 randomized
scheduler comparisons with one to 81 reference configurations passed.
The randomized provider is a deterministic seeded synthetic solver;
it tests allocation, selected-domain identity, retaining the best
verified witness and bound consistency, not physical OSM routing.
The additional real stopping-domain test and Coordinator fast-path
assertions require repository CI.

### AP13.3c: padded geographic proof for one immutable source snapshot

The earlier known-source-incidence bound does not cover an unseen OSM
way which overhangs loaded cells with both endpoints outside. A local
PBF tile uses a latitude/longitude chord intersection test; the routing
metric uses spherical minor arcs. A polygon sidecar and successful
tile extraction alone are therefore insufficient.

During the existing PBF indexing pass record the maximum of
`abs(delta_lat)+abs(delta_lon)` over **consecutive** OSM node pairs of
all selected ways. Half that angular span times Earth radius is an
outward bound H on half the spherical segment length (travel along a
meridian and parallel is at least the shortest geodesic). Preserve
ordered references including duplicates. A single optional metadata
row adds no per-edge disk storage. Existing schema-3 indices remain
read-only and compatible; a time-bounded SQL maximum of outward-rounded
whole-way R-tree extents provides a conservative, generally weaker
fallback. Incomplete ways, changed source/index identity or interrupted
work cannot produce a finite source geometry certificate. Cache by
source version, index epoch and file identity.

**Proof.** Every selected way with a node in a successfully extracted
tile is present as a full way. Consequently an unseen source segment
has both endpoints outside the loaded union. Every point on its
spherical arc lies within H of at least one endpoint. If that point
lies inside the loaded union, the arc to the endpoint crosses the
exposed frontier, so the point is within H of the frontier. Otherwise
a continuous route starting inside the union must have crossed the
frontier already. First establish that all possible source/target snap
balls lie within the union eroded by H (with spatial safety margin).
This avoids applying a paid-prefix inequality to an uncharged GPS
connector. Any actual route using an unseen segment must then visit an
H-neighborhood of the exposed boundary. Enclose sides, including holes
and disconnected components, by sample balls with radius H plus half
sample spacing; evaluate the geometric via-position lower bound in
each ball, using physical speed caps and the FULL free GPS radii.
The minimum is the outside floor. If the work cap is reached, discard
the partial minimum and retain the physical floor.

Any route using only loaded roads is bounded by the independent
all-radius loaded relaxation, NOT by the currently selected strict
GPS roots. Existing raw ways/nodes/tags are immutable in this source;
added turn restrictions can remove but cannot create a faster
traversal of an unchanged way. Combining the disjunction gives
`max(global_geometry, min(all_radius_loaded, padded_escape))` as a
lower bound on every route in the source snapshot, including
unexamined recovery configurations and continuous transfers. The
padded-root condition is sufficient, not necessary. The certificate
is intentionally conservative at polar, long-edge and sparse frontiers.

**Scope and remaining limitation.** This does not certify roads
omitted by the regional extract, other Overpass snapshots, future
rematching, or that a currently feasible strict-GPS witness remains
feasible when the full source's public main component is recomputed.
The sidecar is not evidence that no long road from outside the extract
passes through it. Publish the PBF-source lower/escape bounds and
root-edge coverage as separate diagnostics only; never promote them to
the global `within_tolerance` flag, substitute for the global floor,
or prune the global map search on their basis. Overpass/mixed sources
have no source-wide segment-length bound and retain the physical
floor. No cache migration or forced index rebuild is required.

The padded snap clearance and escape calculation share one bounded
frontier scan. A partial scan may not report root-edge coverage; if
the physical floor already dominates the escape estimate, the rest
of the scan still checks root clearance. Local verification uses the
exact snapshot module and the five new geometry tests with isolated
graph/coverage interfaces, plus 21,000 independently constructed
spherical via-route comparisons and 10,000 long-arc half-bound checks.
The actual geometry-limit method was exercised against a real SQLite
R-tree with 5,000 extents, including version/identity changes,
incomplete rows, read-only legacy fallback and interrupted scans.
The binary PBF and full Coordinator regressions require repository CI.

### AP13.4a: publication of scope-matched bound pairs

The display ETA is not a verified upper. In particular format_result
and raster-green nominal ETA conversion must not replace a missing
verified upper with the displayed travel time. A legacy numeric gap is
the difference between the global physical floor and the loaded
conditional upper only; expose its scope and leave it unknown without a
verified upper. A true global pair has no upper until global recovery
and source stability are proved. The old tile-clearance flag is
insufficient. Never promote a small local or source gap to the global
optimal-model status. Keep the loaded continuous and PBF-source pairs
separate. Bound inconsistencies invalidate the pair rather than
silently certifying zero error. Outward rounding applies to all scopes.
Invalidate witness certificates when a result becomes hidden, stale
in traffic, superseded or conflicting.

A first sufficient stability proof covers a verified pure-foot witness
from a feasible stage-one all-Walking reference, on the immutable PBF
source only. Padded root coverage includes the full attachment and
obstacle domains; immutable way nodes and tags preserve known walking
directions. The normal nearest projection must be unique (except exact
equivalent positive junction roots), and fixed targets must retain an
original walking attachment. Barrier-root identities, ambiguous
projections, any driven segment, and stage-two/five recovery are not
certified. Strict vehicle main-network selection remains unproved.
This does not redefine Taxi recovery, certify worldwide OSM, or use
the source-only certificate to terminate global expansion.

The legacy compatibility gap is nullable and explicitly marked as a
cross-scope diagnostic, not global error. Publication revalidates the
witness flag even after ETA conversion; missing verified upper stays
unknown. Proof fields are included in status sensor and diagnostics.

A pure-foot selected path can prove its stable PBF upper through a
separate all-Walking normal reference even when the native Taxi branch
won an equal-time tie. Compare the actual selected attachments and
walking speeds against that reference; do not change the route's
reported winning branch. The PBF upper is still source-scoped.

Local verification of the exact proof module (Git blob matched):
20,000 rational-oracle comparisons of independent bound pairs and
legacy publication flags, 17 isolated walking-witness cases (mocked
graph and projection interfaces), and 20 comparisons of the exact
extracted ETA/publication functions (legacy visibility/classification
helpers stubbed). The full new proof regression suite and the positive
and negative real-profile Coordinator cases must still run in CI.
The existing unpadded frontier ranking/filtering path and strict
vehicle main-component stability are separate follow-up work;
the source-scoped certificate does not authorize global map pruning.

### AP13.4b1: sufficient source-wide vehicle main-network stability

Strict Car GPS selection is still the nearest public projection in the
largest weak public-road component; never substitute a faster road or
a private driveway. Padded root coverage does not establish that the
component remains the largest. During the existing PBF spatial-index
pass, record an optional source inventory: number of potential public
segments (consecutive occurrences, including parallel ways), sum of
their lengths rounded upward independently to integer millimetres,
and the count of restrictions with a via node but no recognised way
role. Use the same car eligibility and direction filters and distance
metric as driving_profile. Ignoring blocked nodes and unsupported
restrictions makes the inventory a superset, not an underestimate.
One metadata row, no extra PBF pass, no schema migration. Legacy indices
permit only a small read-only, time/way/reference-bounded scan;
regional legacy indices otherwise return unavailable. Source version,
index epoch and file identity guard the cached inventory.

Every way-linked restriction affecting a loaded way is already loaded
via the PBF parent index. A malformed via-only relation may exclude
roads by node without having a parent link; refuse vehicle proof if
any such relation exists in the source. With that premise, the known
public component mass cannot shrink. Certify the main component if:
(a) the loaded eligible edge count equals the source superset count
and the largest component has strictly more length than every other,
or (b) twice the exact loaded main mass is strictly greater than the
source-wide upper mass. Use the profile's exact binary integer lengths
and integer millimetres, not rounded floating-point component sums.
Reject inconsistent inventory. Equal-length component ties are not
stable under reordering. In (b), even if all other components join, the
known main remains largest, but a previously outside, closer road
might join it. Therefore require the selected root to be the unique
nearest public candidate independent of component in that case; in
(a), only the unchanged main is relevant. Reject ambiguous near ties.

The selected verified static moving witness must embed a feasible
stage-one Car/Walking reference with identical roots and model
parameters, including a stable Walking projection for each pedestrian.
The original reference remains feasible when the source expands; the
lifted Taxi witness may retain its real driving and walking transfers.
Check actual selected roots, not merely the fastest branch's label.
No extra routing calls or traffic requests. Never certify fixed-zone
recovery or traffic rematching here. This only certifies a PBF-source
upper bound, not worldwide OSM. A strict majority is sufficient but
often unavailable in a small loaded part of a regional extract. A
compact exact global component index, fixed-zone recovery and
geographic pruning remain follow-up work; no forced index rebuild.

The optional inventory carries its own policy version; changes to road
eligibility or distance semantics must bump it. A mismatched policy
cannot authorize a certificate. Incomplete extracts and legacy scans
exceeding their bounded work return unavailable, without altering the
original index. Added regressions cover exact component ties, closer
roads that may join the main component, duplicate/reversed segments,
malformed restrictions, source changes and the actual Coordinator
positive and negative source-upper publication cases.

Local verification of the two new byte-identical Git modules:
12,000 independent rational-weight additive graph comparisons (6,258
accepted main certificates, 5,763 accepted root projections checked
against the full graph), 1,000 spherical inventory comparisons with
exact rational summation, 8 targeted component/restriction cases and
7 selected-reference contract cases. The projection lists and profile
interfaces in these simulations are synthetic, not OSM solver runs.
The actual extracted provider method was checked against real SQLite
tables with isolated lifecycle/row-decoding interfaces, including
read-only legacy operation, cache/identity and policy changes,
incomplete data, cancellation and all three legacy budgets. Full
binary PBF/real-profile and Coordinator tests require repository CI.
Indexing now calculates spherical lengths for eligible public segments;
regional build-time impact has not yet been benchmarked.

### AP13.4b2a: exact source main-component membership

The inventory majority test is often too weak for a regional PBF.
New PBF indices optionally compute exact weak public components from
the indexed ways and nodes. Share the driving restriction classifier
so unsupported via-way exclusions agree with the local profile.
Reject unparented via-only restrictions, incomplete data and ambiguous
largest-component ties. Ignore turn direction only for connectivity
as the existing GPS policy does; still apply car access, direction
availability, public-road eligibility and node barriers. Count each
eligible segment occurrence, with exactly the same spherical length.
The source component does not replace the local routing graph.

Use a 24-byte disk-backed union-find record per retained node:
signed parent/size plus a 128-bit exact sum in units of 2^-70 metres.
Eligible positive lengths are greater than 1e-5 metres, so binary64
lengths have exact representation at this scale. Union by size,
path halving, and a bounded final root scan determine the unique
largest mass. Temporary SQL tables map sparse OSM IDs to dense slots,
and collect excluded ways. Only compressed 4096-ID membership buckets
of the unique main component are persisted. Metadata is written last.
No Python regional graph or persistent per-edge index. Initial
optional limits: 20 million slots, 40 million segments, 600 seconds
and a free-disk guard. Allocate backing storage before mmap; an
unavailable/tied/over-budget proof does not change ordinary routing.
Existing schema-3 indices need no migration or forced rebuild;
without optional metadata, use the previous conservative inventory
proof until the next regular index build.

During verification, query only the OSM endpoints of all public
candidates within the reference GPS radii (bounded to 8192 nodes).
The exact source main can differ from the loaded main; the selected
root must belong to it and remain the unique nearest candidate in
that source main. A valid negative membership result is NOT an
unavailable index and cannot fall back to a contradicting majority
certificate. Source version, index identity and policy versions guard
the result. This proves normal static moving reference roots within
the immutable PBF, not fixed-zone fallback, live traffic rematching,
or worldwide OSM. No new routing or traffic requests.

The work tables are dropped even after a segment/time cancellation
or early return; explicitly close the active cursor before cleanup.
A valid empty membership query must not fall back to another proof.
A source-index version without the optional tables remains readable
and is not migrated. Disk and time guards are engineering limits,
not measured regional latency guarantees; actual SQLite I/O failure
during index construction follows the existing base-index failure
handling.

The completed ordinary index is committed before the optional
component phase. The latter uses a separate rollback-journaled
transaction so SQLITE_FULL/NOMEM rolls back partial membership but
retains the core tile/inventory data; other unexpected SQLite errors
still use the existing index failure handling. Cancellation still
prevents publication of the new base snapshot. The published file is
atomically replaced only after all required validation.

Local verification of the exact two new/changed Git modules:
12,000 independent rational DFS component comparisons (including
reverse edge order and near ties); 300 real SQLite/mmap source
comparisons with independently computed component membership, of
which 283 have a unique nonempty main; all three work budget exits
and nine cancellation checkpoints; 6,000 synthetic exact-source
projection comparisons, with 4,867 accepted roots and 808 wrong
local roots rejected. The prior 12,000 additive inventory comparisons
were also rerun. The isolated SQL tests used JSON ref/tag encoding and
graph-policy interfaces rather than the binary PBF reader. A linear
synthetic 100,000-node case took about 0.72 s on the local test host
and stored 1,261 compressed payload bytes in 74 buckets, not including
SQLite page overhead. This is not a Bavaria, sparse-real-ID, or HA
hardware benchmark. The full binary PBF, shared classifier, Coordinator
and rollback regression tests still need repository CI.
