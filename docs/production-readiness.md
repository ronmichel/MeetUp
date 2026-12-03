# Production readiness: Walking, Car and Taxi (K1–K8)

The target is a production-ready integration for **all three modes**, not
another experimental Taxi release. No release/version change is authorized by
this work. Keep PBF exclusively an optional OSM tile provider; no migration.
Each K package has an independently reviewable commit. Final acceptance
requires the complete CI matrix, real cross-mode comparisons, actual
coordinator refreshes and explicit disclosure of unsupported guarantees.

## Acceptance gates

- K1: Walking and Car retain their established routing contracts, except
  explicitly approved corrections. Compare against v0.5.6 (6be253d).
  Do not assume passing updated tests proves unchanged behaviour.
- K2: pure Walking and Car witnesses are considered first and retained;
  compare actual independent legacy solvers and the lifted Taxi domain
  under identical inputs/evidence, including recovery and fixed goals.
- K3: physical access walks are paid; a strict vehicle GPS correction is
  a distinct position hypothesis, not a free walk. Conditional minimum
  across different hypotheses is not an unconditional physical ETA.
- K4: prioritize candidates by admissible optimistic bounds and verified
  upper witnesses, not just visits; retain unresolved domains on exhaustion.
- K5: safe scoped stop conditions, no false global certificate; loaded-map
  and provider-independent missing-map bounds remain distinct.
- K6: reevaluate the previous exact terminal identity on current evidence;
  keep only a verified witness within tolerance.
- K7: bounded work during movement and GPS sensitivity, exact cache
  invalidation, no stale numeric uncertainty.
- K8: independent end-to-end regression, provider equivalence, traffic
  closures and refresh latency; no release before all gates are satisfied.

## K1: explicitly reviewed shared changes

The legacy Walking solver (routing.py) is unchanged. The AP13 longer-component policy is an experimental implementation choice,
not an owner requirement. Evaluate or replace it against the binding
[routing requirements](routing-requirements.md). It is not behavioural
parity with v0.5.6. A separate local fixture must show the
difference. AP10 spherical target-radius cuts are a deliberate shared
correctness improvement for mapped zone egress; the exact zone centre
and actual directed walking connection remain mandatory. No change to
configuration or PBF provider is necessary. All other ordinary connected
Walking/Car cases should retain their previous results. The differential
check below is a first gate, not evidence for every legacy recovery
case or live coordinator lifecycle.

## K2: preserve available reference witnesses

An already consumed rotation budget must not omit a newly evaluated pure
reference or a newly discovered faster independent witness. Revalidate the
protected identities before reusing a comparison window. This corrects an
actual stale-window defect without increasing the five-branch limit.
The pure-mode finite reference embedding is checked by the existing planner;
the independent legacy/coordinator dominance gate remains mandatory in K8.

## K3: separate the published position hypotheses

Do not claim that a faster strict vehicle hypothesis is a paid access
walk. Expose the assumed correction per participant, the position
hypothesis and ETA scope, plus a verified physical-access upper when a
current witness exists that does not assume a displaced Taxi vehicle
root. The original fastest conditional ETA is preserved deliberately
because the owner requested comparison with the Car mode. A numeric
conditional minimum cannot prove the true physical location. No GPS
coordinate is moved, and no new free connector is introduced. The
155 m access regression checks both the paid native and conditional
Car hypothesis. The subsequent binding specification resolves the primary ETA: select the
fastest admissible hypothesis and express occupancy/GPS uncertainty separately.

## K4: admissible-bound driven network authorization

Within a window, suppress additional network requests only if its
independent physical floor cannot beat a verified incumbent on the
current pinned generation. Keep the row in the comparison and recheck
stale snapshot results. Do not treat finite optimistic costs as
continuous floors. An unresolved comparison reason (including
optimality_unproven) remains retryable unless the independent floor
excludes improvement. Respect the completed-round retry deadline
rather than the legacy refresh_limit shortcut. This is safe
network-work elimination, not exhaustive continuous branch-and-bound;
a stronger bound-driven candidate search remains necessary where
the physical floor is loose.

## K5: scoped geographic termination

A verified current physical witness and the provider-neutral global
physical floor can justify ending optional map expansion if their gap
is within tolerance, the attachment scope is covered, no recovery work
or frontier is pending and no displaced Taxi vehicle root is assumed.
Use a separate search-satisfied flag; do not turn global GPS stability
or the global proof certificate on. Maintenance, evidence expiry and
input invalidation still reopen work. Publication clears the flag
when the witness becomes invalid. This supplies a safe sufficient
stop condition, not a proof of completeness for arbitrary unknown
OSM topology and all conditional recovery policies.

## K6: bounded exact-terminal hysteresis

Re-evaluate the previous exact common terminal identity on the current
selected branch, with its current legal overlay and stop permissions.
At most one extra solve per refresh and only on a bounded graph,
after local recovery work is complete. Preserve the best discovered
optimum separately, and do not hold a result that exceeds the best
known pure reference witness or the configured hysteresis allowance.
Never hold ambiguous/coincident terminal identities, displaced Taxi
vehicle assumptions, stale traffic or nominal raster ETA. Recompute
path metadata when holding a verified traffic witness. This deliberately
does not claim exhaustive hysteresis over every archived branch; a
failed recheck leaves the current best route unchanged.

## K7: reuse exact source-local geometry across movement

Reuse strict GPS projection geometry and mapped zone approach geometry
only on the identical immutable profile dictionary. Key by source,
coordinate, normal and comparison radii; bounded to 128 hypotheses and
four zone approaches. Every new input still reruns conditional recovery
and route optimization, so no old GPS-dependent route or proof is
carried into a new generation. The uncertainty worker uses its own
geometry cache across scenarios, not the live coordinator's cache.
Hysteresis sensitivity now checks the selected-point and optimized
center times independently and measures deviations against the
corresponding reference time. The existing cooperative time and graph
work limits remain intact; large-graph numeric uncertainty and fast
convergence for moving four-Taxi scenarios are not yet established.

## K8: independent dispatch integration regression

Use fresh real coordinator instances on the same connected physical OSM
fixture and compare Walking, Car and Taxi for a free meeting point and
a fixed destination. Compare identical Overpass/PBF-labelled tile
payloads, not a fictional provider index. Pin identical synthetic vector
evidence for the two vehicle-enabled modes; check dominance for open,
closed and reopened roads, including a walking fallback when all
driving is blocked. Exercise GPS movement and switching back to Walking.
No solver mock, no new HTTP requests and no user data. Existing tests
cover larger graphs, provider extraction, mode lifecycle and benchmarks.
These tests are necessary but not sufficient for a production release:
the original real slow logs, regional movement performance and the
remaining K2/K4/K5/K6/K7 proof/coverage gaps must be checked before
declaring the release gate satisfied.

### Integrated CI follow-up

The first integrated run exposed two fixture/contract errors: the
0.1 m snap test moved diagonally 3 m off the road, and the Car comparison
incorrectly required the Taxi-specific traffic_verified flag.
The movement fixture now moves along the road and requires a real
feasible result. The Car reference must provide a complete current
path, joint frozen-model tolerance, no expired/relaxed evidence,
and a finite incumbent matching its displayed time. Compare that upper
against Taxi. Do not change the legacy verification flag semantics.

The binding owner specification dated 2026-12-03 is now in [routing-requirements.md](routing-requirements.md); it supersedes earlier suggested policies and unresolved semantic questions.

## S2–S3: owner-approved missing-traffic ETA policy

Do not hide a feasible estimate because traffic observations are missing.
Show the translated incomplete-data state and retain the actionable
network/configuration reason separately. Do not assign a verified
upper certificate to an incomplete displayed estimate. Compute the
nominal layered minimizer even when an upper route exists. Select a
strictly faster nominal route independently of the verified incumbent;
the latter remains the traffic scheduler's protected witness. The same
distinction is applied to Car. A relaxed optimistic search is never
itself published as a feasible route. In stationary cache-only mode
expiry invalidates the displayed cost generation without granting
network permission. Existing conditional raster assumptions and actual
traffic-speed ceilings require their own subsequent audit.

## S4: primary vehicle location is not network-length maximization

The primary strict Car and native Taxi vehicle hypothesis is the nearest
eligible public road within the active radius. Increasing the configured
recovery envelope or adding distant network length cannot replace a
valid normal root. If no root exists, the ordinary wider-radius stage
can establish one. Confirmed traffic-blocked-root recovery remains an
explicit conditional hypothesis. A disconnected valid public road is
not itself evidence of a wrong measured vehicle location. Keep map
frontiers and alternative component diagnostics. Further static
position-hypothesis recovery on genuinely unresolved connectivity
still needs evaluation and independent tests; do not silently select
a farther road to reduce travel time.

## S6a: proof-gated normal-domain factoring

For two or more Taxi participants, retain the native and both pure
reference witnesses. If all three are feasible at stage 1, check exact
source/target containment in the native Taxi problem. For a fixed zone
the references already establish independent feasibility at that same
exact destination. For moving sources additionally validate both pure
references at one common, legal original OSM vertex (same node ID and
coordinate); this needs at most two bounded optional solves. Every mixed
normal reference then has a feasible rendezvous without invoking staged
recovery. Its lifted domain is contained in the native domain, including
the union of finite transfer cuts. Hence omit its redundant search, not
its independent geographic floor. Keep the two pure witnesses for
traffic-independent upper bounds and hysteresis.

The optimization is opt-in at the planner API, static-domain only, and
must fall back on any stage-2/5 recovery, incompatible root/target,
unclean/deferred map or proof-work limit. It does not certify continuous
optimality, unknown map coverage or future live traffic. The legacy
exhaustive interface remains available as an independent comparison.

S6b enables the normal-domain shortcut in the real layered coordinator.
Report `multimodal_recovery_normal_subsumed` independently of geometric
floor pruning. Keep the continuation/rotation regression explicitly on
the fallback and exercise the default unpatched path with real coordinator
refreshes and a frozen closure/congestion snapshot. The planner default
remains exhaustive for independent comparisons and the retention benchmark.

S6c adds an independent benchmark of the proof-gated planner. The 13×13
physical OSM grid exhausts all 81 old configurations and requires equal
finite ETA with only three retained factored branches. The 65×65 grid
compares the old first five branches with the new first refresh, reporting
optional proof-budget fallback honestly. No noisy wall-clock threshold is
used as a correctness gate. Timings exclude graph construction and do not
represent a full HA refresh or live API latency.


## S7: combined interval/free-flow estimate

The missing-data path policy must not reject a candidate merely because
another portion of that path has bounded raster/ambiguous evidence. Use
conservative finite rates on the observed intervals and ordinary OSM cost
on missing portions in ONE feasible point-estimate search. Layered
routing uses this mixed overlay as its nominal search role; Car keeps the
raw nominal/lower proof unchanged and only re-solves the publication
estimate when a bounded interval can change a potentially faster route.
Retain all closures, directional pieces, source and destination domains.
A selected mixed estimate is not a verified upper. Fully observed green
routes retain their existing interval-model publication. A purely
ambiguous-only alternative is still subject to the existing conservative
selection policy; this step specifically fixes the missing-data veto.

S7b keeps legacy alternative-snap provenance separate from zone/GPS
recovery and uses copy-on-write interval costs. On an all-vector snapshot,
constructing the mixed estimate does not copy the existing cost mappings.


## S8a: explicit modeled speed ceilings

Retain the existing static OSM reference speed, but distinguish it from
an explicitly known directional speed limit and the physical model cap.
OSM driving arcs now carry a traffic speed ceiling; an untagged road's
assumed free-flow value is not a legal limit. An unresolved explicit or
conditional speed tag conservatively prevents increases. Living streets
retain their conservative baseline. No country-specific index or PBF
information enters this policy. Split arcs retain the same ceiling.
The ceiling is a model constraint, not a guarantee of actual local law.
This metadata change does not yet enable faster matching.


## S8b: faster absolute observations and optimistic acquisition

Allow matched absolute vector speeds above an assumed OSM reference, capped
by the modeled directional limit. Relative flow classes alone cannot
justify that increase. Preserve piece rates when their average equals the
static reference. Both Car and Taxi optimistic models admit potential
faster unobserved/partial/ambiguous arcs at their speed floor. Keep the
nominal missing-data model unchanged at OSM costs. Static shortcuts and
static reverse potentials must not certify a faster model; loaded Taxi
bounds use the modeled speed cap, and static geographic prefix bounds
are not promoted to traffic certificates when speedup is possible.
The existing global physical cap remains unchanged. Geographic map-first
logic remains a work-ordering policy; it is not a live-world guarantee.

S8c invalidates only the disposable compiled graph format (MUPR version 5)
and round-trips the per-arc speed ceiling. Raw OSM tiles and user settings
remain untouched. Tests cover a faster untagged road, directional explicit
limits, equal-average but unequal piece rates, cold missing evidence and
real Car/Taxi cost dominance on the same frozen absolute observations.

S8d corrects the missing-evidence test to require the real walking upper
witness rather than incorrectly expecting no verified route. Uniform unknown
speed floors are copied without per-edge piece tuples; initialization stays
in the routing executor, not the Home Assistant event loop.


## S9a: partial normal subcubes during real recovery

A failure of the all-Car reference need not force enumeration of every
Taxi/Walking combination. If native Taxi and all-Walking are feasible
at stage 1 and exact lifted containment holds, all rows using only Taxi
and Walking can reproduce the normal pure Walking reference. Their
lifted domains are contained in the native Taxi normal problem. Apply
the symmetric proof to a normal Car reference if Walking needs recovery.
For free meetings require an actual original legal OSM terminal vertex,
not coincident coordinates or an unverified transfer cut. Preserve the
pure references, the native identity and all floors. An omitted native
traffic row remains unresolved through the normal comparison window;
partial subsumption does not certify any traffic snapshot globally.

The fixed-destination fixture has one source on a pedestrian path with
no normal Car root. The Car reference needs its wider GPS hypothesis.
Compare the reduced and full reference ledger on identical inputs;
retain all configurations that can use the recovered Car hypothesis.


## S10a: joint GPS sensitivity uses proven normal factoring

Do not reject ordinary GPS scenarios based on 81 hypothetical reference
configurations. Use the same proof-gated planner with floor pruning
explicitly disabled and no continuation. Every configuration must be
solved or represented by a proven native normal domain; incomplete or
pending branches still invalidate the numeric range. Charge each actual
routing solve (including the optional common-terminal proof and verified
traffic/selected-point solves) against the existing graph-work budget.
Keep the independent cooperative time limit and exact nominal-center
reproduction. On either limit return no partial numeric uncertainty.
The original exhaustive iterator remains available for independent tests.

## S9b: bounded endpoint proof for partial normal subcubes

A pure normal reference whose optimal free meeting is interior need not
prevent factoring. Recheck at one of the original terminal edge endpoints,
using the same normal source domain and actual legal original node identity.
No endpoint is accepted without a feasible route from every participant.
At most two attempts per pure reference, under a shared 0.25 s optional
proof budget. Charge every extra solve to the scenario budget when invoked
by S10. Failure or timeout retains the original exhaustive fallback.

## S10b: nominal occupancy-hypothesis sensitivity

Report separate per-mobile-source conditional ETA estimates at the selected
exact target, using the native normal Taxi domain. Restrict only the initial
pedestrian or vehicle roots; retain all legal transfers and the original
joint split topology, including fixed-zone mapped approaches and pinned
verified traffic rules. Preserve the existing GPS uncertainty statistic;
occupancy is not a GPS perturbation, and its difference is not a confidence
interval. A missing route is null, not zero or proof of impossibility.
Do not publish partial tables on work/time exhaustion. This first diagnostic
is deliberately limited to the native normal domain; wider recovered roots
and unverified traffic estimates are not certified by it.

S10b follow-up: expand conditional individual ETA rows to effective source
order, inserting null for stationary or co-located non-routed sources.

## S11a: continue static continuous-refinement branch visits

A bounded sample pass must not permanently starve other retained branches
on an unchanged loaded graph. Remember visited branch identities and the
best real sampled witness for the same immutable planner generation only.
On subsequent local refreshes, visit still-unvisited full branches within
the existing shared solve/sample/segment budgets. The local pending flag
is independent of tile exhaustion and HTTP backoff. A visited branch is
NOT certified continuously exhausted: the independent lower bound and
continuous_unresolved status remain. No traffic continuation is inferred
from static samples; graph, position or policy changes discard visit state.
This is a finite fairness pass, not adaptive cell subdivision across refreshes.

## S12a: complete-refresh comparative benchmark

Measure actual coordinator calculations on the same connected synthetic road
network for Walking, Car and Taxi, including cold activation, unchanged inputs
and movement, for short two-person and regional-sized three/four-person
workloads with free and fixed targets. Record end-to-end latency, ETA,
uncertainty, pending flags, graph size and map download counts. Assert finite
routes and Taxi dominance against independently calculated pure-mode routes.
No wall-clock pass threshold on shared runners. The tile is preloaded and
HTTP is disabled; this does not replay the user's actual OSM/traffic snapshot,
measure live API latency or establish geographic completeness. Real-device
performance and private live-log replay remain separate acceptance gates.

## S11b: bounded geographic refresh slices

Once a usable joint route has been evaluated, do not start a further map
expansion after 12 s in the geographic scheduler. Return the evaluated
snapshot with an explicit joint_map_budget_deferred flag; the remaining
frontier is unchanged, and the result is not marked exhausted or certified.
A subsequent refresh bypasses HTTP-wait result reuse and allows at least
one real expansion before yielding again, even if the first evaluation is
slow. This applies to cached and provider-backed tiles alike. This is a soft
scheduling target, not a hard runtime limit: a single graph activation,
route solve, traffic pass or mandatory acquisition can exceed it. No change
to Walking/Car-only routing or allowed recovery domains.

## S10c: resume completed static GPS scenarios

Retain only complete finite-model sample values and the nominal native
problem across a cooperative deadline on the identical immutable static
profile, input coordinates, accuracy, selected target/time, open-node set
and recovery policy. Reuse no partial Dijkstra/recovery computation. Check
nominal consistency before checkpointing, charge all actual attempts to the
same cumulative graph work budget, and publish no numeric GPS range until
all unique scenarios have completed. A pending flag bypasses HTTP-wait
reuse for this optional work. Stop retrying when an entire refresh fails
to complete even one new sample. Invalidate on graph/input changes, and
never resume across traffic snapshots. Internal checkpoint objects never
enter HA sensor attributes. Expand conditional occupancy rows from
effective groups back to physical source order in final publication.

## S10d: reuse complete static normal center and contained terminal domains

The nominal static recovery ledger is already available in the coordinator.
Reuse it for the center GPS scenario only on the identical profile/input/
coverage/open-node generation, with every configuration evaluated or proven
subsumed, no floor-pruned/deferred row, and all retained references feasible
at normal stage 1. Recheck frontier and exact nominal time as before. On a
moving static scenario, solve the native exact selected terminal first and
omit only lifted domains with exact attachment containment after obtaining a
native witness. Uncovered alternatives and all dynamic traffic rows retain
their ordinary solves. Perturbed positions never reuse the nominal ledger.

## S11c: weighted global chord-ball relaxation

For three or four moving participants, supplement the physical pairwise
and enclosing-ball floors with weighted squared-chord variance. For any
meeting point, the weighted sum of squared source distances is at least
the pairwise weighted variance. Each source's chord distance is at most
its speed cap times T plus its entire uncharged GPS radius. Solving this
necessary quadratic inequality gives an admissible global time floor for
each recovery configuration. Use all triples and the four-source subset,
with uniform, inverse-speed and inverse-square-speed weights; retain the
maximum of the old and new floors. No assumption about provider, loaded
roads or persistence of the GPS root. Fixed-target and pair bounds are
unchanged. This is a lower bound, never a global route certificate.

## S11d1: resumable bounded static interval refinement primitive

Retain the actual sampled problem, transfer cuts, interval heap and best
verified witness across a static refinement slice. Resume the queued
intervals instead of reconstructing and revisiting the same first samples.
Check profile and original problem identity, open nodes, tolerance and
road speed cap. The cumulative cap is 32 samples per branch. No checkpoint
for traffic, no unfinished solve retained, no claim of continuous domain
completeness. Unscanned segments retain the independent loaded lower bound.
The next integration step schedules these checkpoints fairly across branches.

## S11d2: integrate static interval queues with shared refresh scheduling

Each retained full static branch receives its first bounded visit before
any resumed interval queue is processed. Then rotate by cumulative sample
count, retaining the best real witness and charging each refresh to the
same shared solve/sample/scan budgets. At most 32 samples per branch in
this generation, and only queues matching the original immutable problem
can be reused. A pending queue can trigger another local refresh without
HTTP. Compacted or stale branch queues are dropped; their continuous
alternatives still remain represented by the independent loaded floor.
No equivalent reuse is enabled for traffic. This covers the initially
scanned intervals; pagination of unscanned segments remains separate.

## S11d3: paginate previously unscanned loaded intervals

Freeze the first witness's route-prioritized segment order, then resume
parking and shared-road descriptors by cursor. A partial segment retains
its actual unprocessed interval suffix even as new cuts are sampled.
A scan-only slice can checkpoint progress without completing a route solve.
No repeat geometry scans; a lightweight iterator skip reconstructs the
position in immutable profile order. Per branch/generation cap: 8192
segment descriptors, 16384 initial intervals, 32 extra samples. Limits
are optional work limits, not a proof of exhaustive continuous coverage.
The scheduler rotates by completed slices rather than by sample count so
scan-only work cannot monopolize other retained branches. Traffic remains
single-pass; an improved static witness is retained on zero work budget.

## S12b: actual regional multi-tile coordinator benchmark

Use a synthetic 8 km by 8 km network crossing real XYZ tiles, with fast
and slow public streets and pedestrian-only links. Cache actual separate
full-way tile responses, including seam duplicates. Compare all modes
on exactly the same complete footprint (cold activation, unchanged and
moved input), asserting Taxi dominance only on that common graph. Also
measure a separate multi-refresh sparse-map Taxi expansion from central
start cells with normal geographic scheduling and no HTTP. Record graph
size, activations, evaluations, pending state, uncertainty and elapsed
full-refresh time; blocked download attempts are not network requests.
No fixed runtime threshold or claim of live regional completeness.

## S11e: slice geographic work before the first feasible route

Apply the same cooperative joint map time slice to an evaluated Taxi
snapshot without a common route. All ordinary no-route snap, repair,
traffic and frontier eligibility decisions happen before yielding. If
there are eligible extensions, publish a provisional no-ETA result,
not a terminal unreachable result. The next refresh can extend the
same cached map even during HTTP backoff; the initial snapshot is
re-evaluated, and at least one actual extension is permitted before
another slice. No change to pure Walking/Car or to geographic proof
rules. A single expensive solve or mandatory load can still exceed
this soft budget.

## S11f: size-aware initial joint recovery work

For a clean, resumable large static or traffic recovery ledger, cap the
initial batch to max(3, size-dependent continuation batch). Preserve the
native and both pure-reference opportunities; only optional mixed rows
may wait. Existing normal factoring and valid strict lower-bound
exclusions remain unchanged. Non-resumable evaluations keep the original
five-row budget. This is branch scheduling, not a time guarantee or a
new exclusion of recovery alternatives.

## S12c: large regional stress gate

A separate PR/manual CI job runs the same regional benchmark with a
225 by 225 grid at 36 m spacing (over 100000 original synthetic roads),
three participants including a fixed destination, three equal-footprint
phases for all modes and two sparse-map Taxi refreshes. The benchmark
asserts its actual road count, finite ETA and common-model dominance;
no wall-clock pass threshold beyond the CI job timeout. Cold timing
includes a deliberate initial map activation; report that separately
from the coordinator's internal search activation counter. This is a
large synthetic region, not a reconstruction of private live logs.

## S11g: bounded regional graph floors and shared reverse target traversal

The loaded union-distance relaxation only uses already-built graph and
spatial indices. Its settled/root budgets apply even on regional graphs;
the separate full-edge scan limit still governs the outside-incidence
proof. For fixed targets, run one undirected multi-root reverse search
from all relaxed target endpoints to every participant root set. For
moving meetings, distribute the settled budget over source searches
rather than allowing the first to consume all work. Truncated distances
remain conservative frontier floors. The physical global lower bound
and global certification rules are unchanged.

## S10e: measured-state work accounting for large static fixed-target GPS scenarios

When the full-graph preflight would reject a resumable static fixed-target
sensitivity calculation, allow an alternative bounded work proxy: charge
one thirty-second of the old edge-work estimate (at least one unit) on
every attempted reference or occupancy solve, plus its actual settled
states on completion. The unchanged cumulative scenario budget and the
cooperative deadline still apply. The coordinator allows up to 1.5 s
of optional GPS work in these regional cases instead of 0.5 s; this is a
soft time slice, not a latency guarantee. Preserve the existing exact
scenario, recovery, center consistency and publication requirements.
The measured path is not used for free meetings, traffic, injected
references or non-resumable calls. A cancelled solve incurs setup charge
but its partial settled count is not available; the metric is a work proxy,
not a hard memory/CPU cap. Report the work accounting scope and retain
completed scenario counts even when a later time slice stalls. No numeric
GPS range is published before all required scenarios finish.

## S10f1: exact per-source fixed-target cache for regional GPS sensitivity

Fixed-goal routing is separable by participant on the identical finite
transfer topology. Reuse complete single-source witnesses only with
exact equality of the entire shared split-cut set, source roots and
costs, target attachments, target position and geometry policy, on the
same immutable static profiles. Pure-mode references can reuse more
frequently than Taxi because they need no split topology. Re-evaluate
all joint recovery and frontier decisions normally. GPS sensitivity
consumes route witnesses and strict hypotheses, not boundary prefix
labels; the cache intentionally omits those labels and is not usable
by production geographic proof or traffic. Enable only on the regional
measured-work path with multiple mobile sources. Charge each actual
single-source attempt and settled count; cache hits need no new solve.
Retain at most 96 rows and 32768 attachment/cut/route-step items across
completed-scenario checkpoints. Never retain partial searches or split
views in checkpoints. Changes to source, target or shared cuts invalidate
reuse exactly; no enlarged transfer domain is silently substituted.

S10f1 follow-up: compare a complete three-scenario regional cache run
against the unmodified joint estimator, including both sampled ranges,
nominal reproduction, recovery counts and reference domain count. Log
actual participant solve counts, cache hits and work-accounting scope in
the regional benchmark; no performance claim without those measurements.

## S10f2: retain completed participant work before a whole scenario finishes

If a regional fixed-goal GPS slice times out after inserting a new
complete source witness, retain the bounded exact-key cache even if no
whole scenario completed. Permit this for at most two consecutive
cache-only slices; a completed full scenario resets that limit. No
partial scenario, partial Dijkstra labels or numeric GPS range is
published. If the cache makes no new retained-key progress, stop
scheduling the retry. Center validation remains mandatory even when
the checkpoint starts with no completed scenario.

## S10f3: split-independent reusable static GPS reverse potential

Regional fixed-goal Taxi sensitivity may reuse a reverse distance field
on the immutable original profiles. Relax direction, turns and mode
switches; allow zero-cost termination anywhere on every original
terminal edge. Propagate symmetric minimum arc costs with a bounded
20000-node reverse Dijkstra. For each disposable split view interpolate
new shared vertices via their original endpoints and minimum parallel
edge rate, capped by the truncated frontier floor; terminal segments
have zero potential. The field is a consistent lower heuristic, never
a route or a geographic certificate. Keep two original-profile fields
keyed by car profile identity, walking speed and terminal edge set.
Target fractions and GPS cuts do not change this relaxed domain. Enable
only inside the regional static participant cache, not traffic or free
meetings. Tests compare against the original finite solver and check
consistency on every split arc, including one-way roads and truncation.

S10f3 validation: benchmark both original split-local and reusable
relaxed reverse heuristics on the same host, same original profile
objects and eight prepared static Taxi problems with different transfer
cuts. Counterbalance execution order, clear the reverse memos between
arms, assert identical individual travel times, and report actual new
solves, settled states, potential hits and first/subsequent latency. The
optional internal constructor switch is for this controlled comparison;
no HA setting or change to the routing model is introduced.

## S10g1: measured regional work for free meetings

Extend S10e's opt-in measured-state accounting to resumable static free
meetings. Charge the setup and settled work of every evaluated reference
and lifted route, optional original-node feasibility proof, selected-point
solve and occupancy solve. No independent per-source fixed cache is used
for a freely optimized meeting point. Continue only completed scenarios
under the existing immutable signature and cooperative time slice. If a
whole moving sample does not fit, report time_limit rather than publishing
a partial GPS range or repeatedly attempting an unchanged sample. Compare
both selected-point and reoptimized sensitivity against the original
full-graph-accounted estimator on a real single-road meeting fixture.

## S10g2: completed joint-solve replay within unfinished moving GPS samples

Keep at most 24 complete joint finite-model solves and 32768 retained
attachment/route-step items for the next unfinished regional static
moving sample. Include the entire source tuple, exact target attachments,
target point and geometry policy in the key. Replay reference and lifted
solves, optional original-node proof solves and exact selected-point
solves under the same cooperative cancellation. Boundary labels are not
needed for sensitivity and are not requested or stored by this replay
path. No partial Dijkstra states or per-participant moving optima are
retained. Recovery and frontier checks are repeated normally. Allow up
to four consecutive slices with new retained joint results but no full
sample; stop immediately if no new result survives the cache. Only
complete samples count represented references (prevent double counting
when the terminal solve times out). All existing nominal reproduction
and complete range requirements remain unchanged.

## S12d: regional moving GPS sensitivity stress

Use the connected 100k+ road regional fixture with two moving Taxi
sources on one fast corridor and an exact interior finite-model meeting.
Run up to six 1.5-second GPS slices, preserving the actual scenario
checkpoint. Verify nondecreasing complete-sample counts, measured-work
accounting, and absence of partial numeric ranges. Measure retained
joint solves and hits independently of geographic expansion/continuous
refinement, which can legitimately produce a different nominal model.
A stalled scenario remains an explicit result, not a passed full GPS
estimate; the stress gate checks safety and records progress rather than
imposing a machine-dependent throughput requirement.

## S11h1: independent weighted loaded-network floor

Keep the original heterogeneous distance/speed-cap relaxation and add
an undirected time-metric relaxation with the same complete outward
root and target endpoint sets. Every participant may use the fastest
walking speed, any road and unlimited switches; each edge is charged
its cheapest static direction/mode rate. Parallel physical segments
can switch continuously without invalidating the minimum linear rate.
For a free meeting concatenate two relaxed paths: pair distance in
seconds is at most twice the common ETA. Fixed targets use one reverse
search and take the maximum distance over source root sets. Take the
maximum of the old and new floors. Extra settled budget 4096 (total at
most 12288), existing incidence/by-edge indices only, no extra snap
queries. With traffic use the physical speed ceiling for road rates,
not the more restrictive modeled provider floor, because CostOverlay
accepts any physical-cap-compliant cost. Missing index skips the added
bound; no-arc edge relaxes to zero. Global geometry and extension scope
are unchanged; a finite witness inconsistency still fails closed.

## S11i1: use existing static attachment scores for joint tile ordering

The selected branch's existing geographic proof already computes
per-source open-node attachment scores. Reuse those finite values in
coordinator participant order, including a stationary anchor placeholder.
Never treat them as all-domain bounds or add them to a certificate.
Only competitive finite scores promote a cell within the ordinary route
tier and the same fixed-source bottleneck priority. Component repair,
snap-ball cells, exploratory tier, area eligibility and original raw
candidate lower costs remain unchanged. Missing/uncompetitive values
fall back to the existing geometric ordering. In unverified traffic,
the displayed ETA guides ordering only; no new exploratory exclusions.
No extra graph walk, tile provider dependency, or persistent index.

S12d follow-up: allow up to twelve slices instead of six to measure
full completion on the 33-scenario regional free-meeting fixture. Log
both numeric uncertainty measures on each slice and in the summary;
partial results must still be null. Stop early at completion or when
no further exact checkpoint exists. The CI remains free of a hard
machine-dependent throughput assertion.

## S11h2: outside-incidence bound proportional to the open frontier

Use existing complete Graph.incidence rows for open node identities
instead of scanning all regional edges. Include edges without legal arcs,
and compare both node ID and coordinates before accepting the two open
endpoints of a candidate segment. Deduplicate identical endpoint geometry
only for the spherical bound calculation. The max_edges budget now counts
actual visited edge records, including incident edges that turn back into
the covered area; unindexed small profiles retain the full-scan fallback.
An incomplete visit returns zero, never the partial minimum. An empty
complete open index requires no scan and has infinite first-new-incidence
cost in the conditional known-root model only. No global proof changes.
Regional benchmark records the existing outside-bound scope and reason.

## S11h3: bounded geometric subdivision of long open segments

The existing midpoint-ball lower bound can be weak on a long open edge.
Cover its full spherical arc by two smaller balls, inheriting the parent
floor in both children; split the leaf with the lowest bound first. At
any interruption of optional subdivision the minimum leaf bound still
covers the entire original edge. Stop when the leaf is at most 100 m,
its bound cannot reduce the current outside minimum, or its four-split
budget is exhausted. Share at most 1024 optional splits across the
complete outside scan. Every other eligible segment must still receive
its coarse bound; optional subdivision exhaustion never truncates the
incidence enumeration. No new graph vertices, transfer rules, routing
choices or global proof claims. Tests cover true interior zero, fixed
and heterogeneous moving cases, sampled point floors, and budget limits.

## S11h4: narrower frozen GPS root union, separate from extension bounds

Add a bounded loaded-only graph floor over mode-specific start domains.
Walking roots use their full physical access radius on the walking
profile; strict Car roots use recorded normal projections when present,
or wider recovery choices only when the normal hypothesis is known
empty. Unexamined or compacted hypotheses keep their full permitted
radius. Native Taxi contributes its independent frozen normal vehicle
roots plus the pure Car and Walking reference opportunities. Take the
maximum of the existing full-envelope floor and the new loaded-only
floor (4096 extra settled states, shared distance/time passes). Keep the
original full-envelope graph floor for additive extension: a new way can
change the strict GPS choice even on previously known edges. No global
certificate, routing choice, snap rule or PBF dependency changes.
