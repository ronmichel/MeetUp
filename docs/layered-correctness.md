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

### Source-independent routing architecture (AP13.3c / AP13.4 correction)

PBF is a tile extraction optimization only. It must not supply a
different recovery policy, source-scoped proof, segment-length inventory
or source-wide component index. The earlier experimental PBF-specific
geographic, walking-witness and vehicle-component proofs were removed.
No new index metadata, persistent component data, rebuild or migration.

All routing and continuous lower bounds use the same loaded OSM graph
and coverage, regardless of Overpass, PBF or a mixture. The generic
AP13.4a publication fix remains: nominal ETA is not a verified upper,
a loaded-graph witness is not an unconditional worldwide certificate,
and stale witnesses revoke their bound pairs. The known-root geographic
relaxation is conditional, not a proof of unknown overhanging ways.

Iterative component comparison operates exclusively on the loaded
eligible public-road graph. Examine public projections by increasing
distance, retain the nearest candidate in each weak component, and
replace the incumbent only when that component's exact total road
length is greater. On equal length, retain the nearer projection.
A component without a candidate inside the configured comparison
radius cannot displace a local candidate. Strict Car compares its
full normal + recovery radius, but only admits the wider correction
in the wider stage; native Taxi still freezes its normal free-GPS
radius. The independent pure-Car reference uses exactly the Car
comparison rule. Legacy Car traffic keeps the same comparison domain.
Every new graph generation redoes the comparison. Competing open
components across all examined joint references supply priority keys
for ordinary OSM tile loading; never claim their growth is impossible
merely because one current route is feasible. Existing map area/work
limits remain. No proof assumes completeness outside loaded cells or
claims a worldwide largest component. The physical and conditional
loaded lower bounds remain separate; strict hypotheses are keyed by
reference mode because native Taxi and Car have different comparison
radii. No provider-specific data enters these decisions.

Existing strict-Car GPS sensitivity receives the same full comparison
radius for perturbations (the target and other participants retain
their actual domains). Local validation of the byte-matched selector:
12,000 independent randomized lexicographic-oracle comparisons,
including 5,400 farther active winners and 2,832 cases requiring the
wider stage. The synthetic projection lists and component masses test
the selection policy, not physical graph extraction or actual routing.
New real-profile tests cover repeated graph growth, private roads,
tie handling, normal versus wider roots, Car/Taxi reference dominance,
and equal outputs for identical loaded OSM data from PBF and Overpass.
Full repository CI remains necessary before further changes.

### Provider-independent component recovery: follow-up regression fix

The first provider-neutral CI completed with 1016 tests passing,
1281 subtests passing, and two failed assertions. All four standalone
performance comparisons and HACS/Hassfest/credential checks passed.
The old disconnected-main fixture expected SnapError for a nearby
public component simply because an unrelated larger loaded component
existed. The new policy admits that local GPS projection. If the
route fails, its selected component's open ends must be added to the
repair frontier, even when there were no competing GPS components.
The static Car failure path and all failed layered reference branches
now include these selected components. A failed route does not
invalidate the projection or prove global disconnection. Closed local
components do not request open-end repair. The regression exercises
the open, closed and subsequently connected graph states.

The congestion scheduler fixture now explicitly covers both zero
and 500 m GPS recovery. An expanded comparison ball overlapping an
unloaded tile requires that tile before the first traffic request;
with recovery disabled, the original congestion-first scheduling
test retains its original exact sequence. Do not shrink the permitted
GPS comparison domain to recover the previous request ordering.
No PBF metadata, source APIs or index changes enter this fix.

The layered frontier helper is independently testable. It does not
inspect the selected main of a feasible branch unless it is a
competitor of another branch. This avoids unconditional expansion of
an already usable network merely because it has open ends. The
ordinary Car solver likewise scans selected components only after a
failed static route; successful fixed-target sources are skipped.

Local verification: 6,000 randomized independent set-oracle checks
of the exact joint frontier helper (matched FNV-1a b4c0c959) with
the original production frontier scan and a synthetic graph/tile-rank
interface; 4,803 pending cases, foreign-node rejection, duplicate
branch handling and cancellation. The 12,000 prior selector-oracle
comparisons also pass unchanged. The full real-profile recovery,
Coordinator traffic-order and integration regressions need repository
CI; no claim that these isolated tests replace it.

### AP13.4c1: provider-neutral frontier tiers, not hard exclusion

A tile's lower bound for crossing an exposed side does not bound all
OSM data that might be returned by that tile request. A full way can
overhang into the loaded area without visiting the sampled frontier;
an unseen connection can change the ranking of strict public GPS
components. A conditional loaded witness is also not a stable global
upper. Therefore remove the hard geometric candidate filter for the
joint Taxi domain. Keep every frontier candidate; area, cooldown and
normal work budgets continue to apply. Legacy non-layered routing
retains its previous filtering policy.

Rank actual component repair keys, then every full search-radius snap
cell, then time-plausible cells, then exploratory cells. Fixed-target
plausibility considers ALL participants, not just the incumbent
bottleneck. An unverified ETA cannot demote any cell. A generic
network-pending flag does not make all cells equally urgent. Never
subtract the optimization tolerance to demote a pure-mode reference
candidate. Do not mutate the raw geometric bound when assigning
rank scores. Cache/PBF local batches stay within the highest eligible
tier; local data availability is still an acquisition optimization.
At most one exploratory cell is added in a map refresh, regardless of
whether cached, locally extracted or fetched. Re-evaluate the graph
before deferring further exploratory work; retain pending status and
the next eligible cell rather than report exhaustive search. Explicit
counters record low-priority cells, exploratory additions and deferral.
No provider-specific routing metadata, no new PBF index, and no global
optimality or infeasibility certificate is introduced. This deliberately
trades some extra bounded exploration for correctness; repeated
refreshes can still reach the configured area limit. A stronger
source-neutral stopping policy needs additional proved assumptions,
not an arbitrary maximum length for unseen OSM segments.

Validation: the exact extracted joint frontier helper (matched
FNV-1a bf512729) was compared with an independent rational-arithmetic
tier oracle in 10,000 randomized scenarios (174,972 candidates;
4,942 fixed-target scenarios; 4,367 missing/unverified uppers;
42,432 exploratory candidates). Every candidate was retained,
permuted input produced identical ordering, and 10,000 independently
filtered batch selections stayed in the correct tier. These are
synthetic frontier/availability inputs, not geographic OSM solver
benchmarks. The real Coordinator regression preloads neighboring
cached cells and checks one exploratory addition per refresh,
continuation on the next refresh and no false exhaustion/certification.
Full repository CI remains required.

### AP13.5a: static joint GPS sensitivity

Re-enable the production layered uncertainty context only for verified
static routes without pending snap/network recovery. For every unique
GPS sample (including the center), evaluate all reference configurations
using the same staged Car/Walking/Taxi recovery and full Car comparison
radius. Do not fix the nominal winner or optimize GPS roots by route
time. Recompute candidate clearances for perturbed coordinates and
reject unresolved open components. The entire expanded snap envelope
must fit the loaded coverage at every sampled point. For moving
meetings, minimize the cost at the selected exact network identity
across ALL feasible branches as well as the independently reoptimized
meeting cost. Ambiguous coincident terminal identities are not
certified. Fixed targets retain their real recovery domains.

The center must reproduce both the selected and optimized times
within numeric roundoff. In particular do not translate a native-only
or finite-center deviation onto an improved continuous incumbent.
A mismatch, missing branch, uncovered position or unresolved recovery
leaves uncertainty unavailable. This is a deterministic sampled
estimate on a frozen finite joint model, not an exhaustive continuous
confidence interval. Count original scenarios, deduplicate actual
solves, use the existing graph-work budget and 0.5 s cooperative
deadline; partial scenario ranges are never published. The context
is graph-identity scoped and cached by inputs, coverage and result.
No extra map requests, traffic requests or provider/index dependence.
Traffic sensitivity remains unavailable until a common pinned-snapshot
scenario evaluator can compare every branch without winner-only
overlay assumptions. This is AP13.5b, not silently approximated here.

The runtime context also pins tile-key coverage, profile/graph
identity and the nominal effective accuracy tuple. A different
accuracy can change the physical Taxi recovery radius and cannot
reuse an old route's sampling context. The exact zero-accuracy
case ignores sub-microsecond numerical center differences rather
than rounding them up to a spurious one-second uncertainty.

Validation of the exact joint estimator (Git blob
3623baede78faaf88172c715b1bad774a8de06e8): 2,500 randomized independent
range-oracle comparisons, including 1,255 fixed and 1,245 moving
scenarios, 11,134 distinct synthetic GPS tuples and 80,484 branch
results. The winning reference changed in 2,353 cases. All 200
targeted missing-data, center-mismatch, frontier, work/deadline and
cancellation checks passed. The Python syntax check also passed.
The local harness uses synthetic branch costs and mocked graph,
projection and coverage interfaces; these tests do not establish
physical OSM routing correctness or regional runtime performance.
New real-profile fixed/moving and Coordinator regressions require
repository CI. Traffic explicitly reports not_evaluated until
AP13.5b; it must not claim static sensitivity on a traffic route.

### AP13.5b1: joint sensitivity with verified frozen traffic evidence

The static recovery stages remain unchanged for every perturbed
reference. Do not retry GPS under unknown/closed traffic arcs, which
would alter the production recovery policy. All feasible static
references are solved in the same restricted verified-upper traffic
model; unknown controlled arcs are excluded, not treated as known
live closures. Every finite scenario uses the union of nominal,
optimistic and verified traffic cuts, including mapped zone egress
positions and legal stop intervals. For moving meetings, repeat the
comparison at the selected exact network identity. A scenario without
a verified route, or a center mismatch, leaves the entire estimate
unavailable. The result describes GPS sensitivity in this finite
verified-evidence model only, NOT uncertainty due to unknown traffic,
future observations, or the full continuous graph.

Reuse the final graph-wide observations already evaluated by every
traffic branch; compare snapshot generations, tile sets, observations,
piece rates, overlay identity and eligibility across rows before
forming the optional model. A disagreement suppresses sensitivity.
The context retains pinned entries by identity until refresh ends;
do not expire traffic during the same search. Before and after
scenario evaluation, ensure the Run still contains exactly those
entries. Cached estimates cannot cross traffic model generations.
No extra traffic/map requests or PBF/region dependence. Raster green
nominal ETA publication remains unsupported here, since an upper-model
range must not be centered on a different displayed travel time.

Capture only the observation/overlay fields after each graph solve;
discard route labels from the optional evidence context. Actual
graph-sized consistency checks and lower-overlay construction are
deferred until the uncertainty worker, after its graph-work and
coverage preflight and within its cooperative deadline. Require the
same Run object as well as identical snapshot entries, even if a new
refresh happens to pin the very same cache objects. A failed
sensitivity preparation cannot fail an ordinary routing calculation.

Verification (exact locally matched Git blobs b79bb41... and
177e6cc...): reran all 2,500 static oracle scenarios (80,484 branch
results and 200 fail-closed checks). An independent traffic range
oracle passed 2,500 further scenarios (1,271 fixed; 1,229 moving),
11,370 unique sampled positions, 132,396 restricted-model solves and
21,052 excluded reference outcomes; 2,322 cases changed winner.
All 150 additional missing-model, profile mismatch, unavailable
verification, center mismatch and preparation deadline cases passed.
Twelve targeted snapshot/eligibility/dispatch checks used mocked
matching/topology interfaces. These synthetic tests do not establish
OSM/traffic matching correctness or HA performance. Actual graph
tests compare the frozen solver against the existing partial-closure
and mapped-zone model, re-run GPS scenarios on a congested public
road and verify Coordinator cache/run identity and no extra fetch.
Publication also revokes joint sampled ranges when their route
certificate is invalidated. Full regression CI remains required.

### AP14a: independent legacy regressions and joint-ledger benchmarks

Use 12 seeded physical OSM grids with variable road lengths, speed
limits, walking speeds and optional pedestrian shortcuts. Compare
bounded Taxi (2–4 total participants, moving and fixed target) against
the independent legacy Walking and Car solvers, and compare the
five-branch plan and its continuous loaded lower bound against the
exhaustive finite reference ledger. Verify accounting of all reference
configurations, including deferred ones. These checks do not claim
that the exhaustive finite solution is the continuous optimum.

Add an explicit --joint mode to the offline benchmark: report separate
ledger and bound-construction times, branch and solver counts, finite
incumbent, physical and loaded floors, and an exhaustive two-mobile
comparison. Run 13x13 and 25x25 grids in CI, including four moving
participants and fixed target. Do not compare the joint time to the
native-only solver as though they solve the same domain. Report timing
rather than invent a machine-independent wall-clock limit.
No production routing or PBF/index changes in this test commit.

### AP14b1: resumable finite recovery ledger

A caller may explicitly resume a previous JointPlan on the same immutable
solver generation using an opaque identity token. The next batch skips
completed and safely excluded configurations, retains the static incumbent
and all geometric floors, and evaluates at most five new configurations
by default. The total ledger is complete even when execution is deferred.
A changed graph identity, base input signature or token is rejected. The
caller is responsible for replacing the token when other solver inputs,
including coverage details, candidates, open nodes or costs change.
Continuous bounds and sampled refinements must be recomputed after resume.

This is the planner primitive only: runtime refresh scheduling, bounded
retention of large branch results and shared traffic work are not yet
changed. The new tests compare continuation to exhaustive finite search;
this is not a continuous-domain optimality proof.

### AP14b2a: bounded static runtime continuation

Resume only on the identical profile generation, inputs, coverage, ordered
candidates, open nodes, clean/deferred flags and tolerance. One extra
five-branch batch per map refresh; retain prior sampled upper witness if
better than the new one. Local pending work bypasses HTTP/index waiting,
including after the geographic area is exhausted. A loaded gap within
tolerance stops additional static ledger work but is NOT a global proof.
For now restrict automatic continuation to clean static models with
configuration count times loaded profile edge count <= 200,000. This
conservative proxy is not a byte limit. Traffic and large-graph retention
are intentionally unchanged pending separate work. No PBF-dependent
routing eligibility or search ordering is introduced.

### AP14b2b: full refresh continuation regressions

Exercise the real coordinator calculation, disk-backed physical OSM
fixture and layered solver with three mobile Taxi sources. Force a
conservative loaded floor (the global geometric floor) to isolate the
scheduler from coincidentally tight fixture bounds. Verify bounded
progress through unchanged-input refreshes after geographic exhaustion
and during HTTP cooldown, preservation of the best upper witness,
complete ledger accounting, and invalidation on GPS accuracy or movement.
The area-exhausted case must not fetch tiles. These are offline tests,
not a live Home Assistant latency or traffic validation.

### AP14b3a: static boundary-label retention

Compact the static runtime ledger before optional continuous refinement.
Only the best finite witness's result keeps its full boundary-label
array (shared aliases of that result are retained). Losing and failed
reference/lifted outcomes keep their routes, cutoffs, problems, domains
and frontier information. A compacted result does not imply absence
of open nodes. Its conditional geographic diagnostic must use the
full open index and the existing geometric fallback. Continuous and
global lower bounds do not depend on these arrays. Traffic plans and
the default standalone planner retain their original full results.
The previous sampled incumbent can still retain its own witness.
This reduces retained labels, not all per-branch memory; zone approach
state, attachments and route geometry still require investigation.
The existing edge-work gate remains until retention is bounded more
comprehensively. No new PBF/index dependency.

### AP14b3b: shared recovery geometry

Within one joint evaluation batch, memoize immutable strict GPS hypotheses
by source, origin, permitted radius and actual comparison radius. In
particular, native Taxi and a Car reference with a wider comparison
radius must not share a hypothesis just because their initial permitted
radii match. Share the existing ZoneApproach pedestrian reverse-search
geometry across conditional references and recovery stages with the same
graph, target and radius. On resume, seed that bounded cache from already
retained branch approaches only after generation validation; do not
retain a separate cache in the ledger. Source-specific target fractions,
walking alternatives, traffic eligibility and conditional solve outcomes
remain independent. Tests check approach identity across batches, fresh
generation isolation, comparison-radius separation and equality of the
best finite witness against a complete search. No change to graph limits,
provider selection or traffic certification.

### AP14b3c: bounded full static witnesses and progressive regional work

The static runtime keeps at most five complete finite ledger rows after
each batch. Every other evaluated row keeps its reference configuration,
conditional recovery domain, pending/frontier/failure diagnostics and
historical finite cost, not its full problem or route. An archived row
is explicitly distinct from a full witness and cannot be passed to a
solver or published as a route. The best finite row always survives;
a previously improved sampled witness is kept separately. New full
rows participate in optional refinement before compaction. Archived
rows do not get repeated optional refinement, but are never removed
from the independent continuous floors or classified as infeasible.
The static continuation gate no longer depends on graph size.
The initial five-branch batch retains the original priority; subsequent
batches use max(1,min(5,200000//profile_edges)) new configurations.
This bounds the number of retained full rows and continuation work units,
not actual bytes or worst-case per-solve latency. Traffic ledgers remain
uncompacted by this policy. No PBF-dependent decisions are introduced.

### AP14b4a: bounded traffic comparison windows

Introduce a generation-local rotating selection of full static recovery
branch identities. Protected identities (previous winner, independent
witness) use the same branch budget as rotating candidates. Every
selected row is evaluated again under the current Run, and re-evaluated
cache-only if the pinned snapshot grows during the comparison. Omitted
feasible rows are explicitly unresolved: no old traffic time or nominal
result supplies their upper or lower bound. The global physical floor
is unchanged. The default unwindowed interface retains its existing
behavior. This is scheduler groundwork only; the coordinator does not
yet enable traffic recovery continuation. Runtime integration must
preserve independent witnesses, bound retained/reconstructed static
models and ensure rotation is not blocked by map maintenance or expiry.

### AP14b4b: bounded static model replay for traffic

Traffic rotation now includes feasible archived records, not just
retained full rows. For a selected bounded window, reconstruct the
original reference LocalProblem from its recorded radii, strict GPS
hypotheses and conditional walking alternatives, then solve the
unoverlaid reference and its Taxi embedding. Require the exact graph
generation identity, planner token and an unoverlaid baseline. Verify
reference feasibility, embedding dominance and reproduction of the
archived finite travel time. A mismatch fails explicitly rather than
inventing a new recovery hypothesis. The reconstructed temporary
ledger preserves all other records; it is not the persistent memo.
No reconstructed time is a verified traffic time. The existing final
snapshot comparison still evaluates the selected rows dynamically.
Tests cover fixed-target geometry, rotation through archived rows,
wider Car recovery, corrupted costs and generation rejection.
The coordinator activation and end-to-end scheduling remain AP14b4c.

### AP14b4c1: coordinator activation

For a clean, non-deferred-wide static graph generation, enable the same
bounded recovery continuation with traffic sources. Static upper times
cannot stop dynamic domain enumeration. The persistent traffic baseline
keeps at most five complete rows, protecting the finite best, best
independent witness and pure reference configurations. A temporary
traffic window reconstructs only selected archived branches. Protect
the prior verified winner, independent witness and pure references,
then rotate through remaining feasible identities. A coordinator refresh
has one rotation allowance; repeated tile-loop evaluations reuse the
window. Only commit the cursor/identity after a completed comparison,
never store the dynamic result as a reusable witness. Omitted branches
keep local work pending so geographic exhaustion does not stop rotation.
The full independent physical floor and provisional status are unchanged.
No traffic client still permits static recovery progress. This is a
bounded comparison heuristic, not a simultaneous certificate over every
traffic branch. End-to-end traffic snapshot/rotation and latency tests
remain the next step.

### AP14b4c2: runtime traffic continuation regression

Exercise the actual coordinator calculation on a fixed three-taxi OSM
graph with exhausted geographic area and blocked HTTP tile expansion.
Pin a fresh Run for each refresh, as the HA wrapper does. The simulated
traffic provider supplies ordinary vector Tile objects: first unmonitored
roads, then expired old entries and newly fetched bidirectional closure
features. Use the real matching, static recovery, replay, dynamic routing
and final snapshot comparison. Assert that the preceding winner is
re-evaluated, the old pinned Run is unchanged, closure evidence actually
matches, the ETA changes, windows and persistent full rows remain
bounded, and all feasible configurations eventually participate.
GPS sensitivity is stubbed only for this scheduler regression.
Also preserve the previous sampled static incumbent on a same-generation
memo refinement retry, not only on a recovery continuation batch.

### AP14c1: multi-batch retention benchmark

Measure the production static traffic-baseline compaction policy against
full retention on the same physical synthetic grid and same bounded
batch sizes, with four Taxi sources and no dynamic costs. Traffic flags
deliberately prevent static-incumbent pruning so the small (13x13) grid
evaluates all 81 configurations; the larger (65x65) grid evaluates three
batches beyond the former graph-size gate. Use a conservative explicit
open-node index to stress retained prefix labels. Separate processes
report graph build, per-batch solve/bounds/compaction times, total time,
process peak RSS, retained result/label/route-step counts, and one
archived replay time. CI checks numerical equality and structural
retention bounds, not noisy wall-clock or RSS thresholds. RSS includes
the graph and transient working memory and is not an exact ledger-byte
measurement. This does not benchmark external API latency or establish
a full continuous or dynamic optimum.

### AP14c2a: retain a verified sampled traffic incumbent

A protected branch identity alone does not preserve the improved route
from continuous sampling: a later bounded refinement might fail to
recreate its cuts. Retain at most one improved problem/result, keyed
by the immutable static generation, client, matching strategy/zoom,
and the exact set of pinned tile tokens and expiries. Do not retain
the prior dynamic comparison row, Run or tile payloads. The branch
must have a freshly verified row in the current comparison; rebind
the sampled result to that row's current overlay, permissions and
metadata only when the cost generation is unchanged. Any added,
removed, replaced or renewed evidence invalidates the saved sample.
A stronger new sample wins. Current refinement counters are preserved.
The saved witness is an upper bound only, not a simultaneous proof
over all traffic branches. This does not resolve rotation completion
or the cost of repeatedly evaluating identical branches.

### AP14c2b: snapshot-scoped comparison rounds

Maintain a small set of compared feasible identities for the exact
pinned traffic key (static generation, client, strategy/zoom, tile
tokens/expiry and cache-only permission). Reset progress on evidence
change; prefer unseen rows without displacing protected references
or the previous verified winner. Static deferred configurations
prevent round completion. All final-snapshot comparisons, including
unverified ones, count as visits, not exclusions. A verified winner
and a visit to every feasible identity allow local rotation to stop.
Rows with deferred/unverified evidence remain retryable after 60 s
when network work is enabled. Cache-only completion does not grant
permission to fetch. Preserve the earliest expiry across the pinned
snapshot, including evidence from losing windows. With an exhausted
map, a completed unchanged round can reuse the prior public result;
a new pinned tile identity or expiry reopens the round independent
of Overpass throttling. Existing physical and continuous lower
bounds and provisional publication rules are unchanged. This is
completion of a bounded finite comparison round, not proof of
global or continuous optimality. No PBF-dependent decisions.

### AP14c3a: retain the previous traffic winner's static baseline

The rotating comparison already protects the last verified winner,
but when that identity was archived it previously reconstructed both
reference and lifted static models on every visit. Promote the winning
replayed *static* row into the existing five-row persistent ledger.
The static best, pure references and best independent witness stay
protected; at most one additional identity is protected within those
same five slots. Subsequent recovery batches preserve it. Check the
generation, recovery domain and archived finite time before promotion;
only the temporary replay plan is accepted as the source, never the
dynamic row or sampled result. No traffic evidence or old ETA is reused.
A regression prohibits preparation calls when restoring the retained
winner after another batch. The benchmark reports the retained lookup
time separately from the original cold replay time; no fixed latency
claim is made before measurement.

### AP14c3b: shared graph-wide traffic costs

Construct nominal, optimistic and verified-upper overlays, legal arc
sets and stop intervals once per identical relevant pinned vector/raster
snapshot and matching policy, rather than once per conditional recovery
branch. Use a single latest-entry cache scoped to one joint comparison;
its matching memo can also support additive evidence updates. Check car
profile and matcher identity, green policy and every relevant tile
object identity. Rebuild on additions, removals or replacement; old rows
keep their original immutable CostOverlay objects until re-evaluated in
the final snapshot pass. The existing read-only observations, pieces
and permissions are not mutated. Branch-specific attachments, transfer
topology, static/nominal/lower/upper routes and work accounting are NOT
shared. A standalone refinement uses the same one-entry policy locally.
No cross-refresh dynamic data retention is introduced.
Regression tests compare real cache-only joint routes to separate
cost construction, verify shared object identity and build counts, and
exercise replacement, removal, addition, policy, matcher and cancellation.

### AP14c3c: bounded reuse of exact split topology and local solutions

Share up to three split topologies with identical profile generation and
transfer cuts inside one joint comparison. A separate cache of at most
eight local results requires the same topology, ordered source and target
attachments, geometric policy, open-node index, exact traffic-cost
generation and model role. A changed cost generation drops all cached
solutions but may reuse the unchanged topology. Large boundary arrays
(above 4096 rows) are not additionally retained. All output branch rows,
traffic scheduling, metadata, independent witnesses and final snapshot
rechecks remain separate. No reuse across refreshes and no PBF dependence.
Tests compare actual local solutions and exercise source, cost, role,
open-index and cancellation invalidation. Existing shared-cost regression
compares against independently constructed topologies and solves.

### AP14c3d: same-host joint traffic comparison

Run the real bounded static planner and joint dynamic traffic refinement
on a 25x25 moving-target grid (four Taxi sources) and a 65x65 fixed-target
grid (three Taxi sources). Pin synthetic vector evidence for every
relevant tile, including selected congested and closed road segments;
then replace the evidence with reopened slower roads. Two runs per
epoch distinguish cold matching and subsequent cache hits. The
independent reference disables only the cross-branch cost and solve
caches; both variants use identical static inputs, matching policy,
network permission and comparison budgets. Separate processes report
elapsed dynamic refinement, whole-process peak RSS, cost and topology
build counts, actual solve counts and hits. CI compares the winner and
all per-branch static/optimistic/nominal/upper result digests (including
route steps and boundary labels), plus unresolved identities and
physical lower bounds. No time or RSS thresholds are assumed.
The benchmark excludes HTTP, HA publication, GPS sensitivity,
geographic expansion and optional continuous sampling, and does not
claim a full-refresh latency or mathematical optimality certificate.
