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
