# Binding routing requirements (2026-12-03)

This specification supersedes proposed implementation choices in the AP/K
documents. All three routing modes must be production-ready. No release or
migration is part of this development PR. The implementation is free to
replace previous work when evidence supports a better solution.

## Objective and allowed routes

Minimize the latest arrival time of all 2–4 participants; for truly equivalent
optima prefer a smaller sum of individual travel times. A previous meeting
point may be retained after re-evaluation within the configured tolerance,
provided mandatory reference dominance is preserved.

* Walking: pedestrian routes only.
* Car: MUST assume the participant is already in a vehicle on a suitable
  public road. Correct the measured GPS position to a legal road attachment,
  without charging the correction as a physical walk. Only a fixed destination
  may require a final pedestrian leg; charge that real leg.
* Taxi: either a pedestrian-position or vehicle-position hypothesis is
  possible. Use admissible walking and vehicle roots; select the fastest route
  and account for uncertainty due to the different GPS/occupancy hypotheses.
  Allowed sequences: walking only, car only, walk-car, car-walk, walk-car-walk.
  At most one continuous car trip; either walking leg may be zero. No wait,
  boarding penalty or artificial mandatory walk. Boarding and alighting have
  the same suitable-road-position rules as Car. Do not allow motorway stops.
  Actual access/egress walking costs are charged; pure GPS corrections are
  separately identified. For the same participants, target and input/evidence
  domain, Taxi must include the Car and Walking alternatives and cannot be
  slower than either. This is a model guarantee, not a claim about a person's
  unobserved true location.
* Stationary participant and HA zone: exact center is the target, not merely
  entering the HA presence radius. Free meeting points are continuous legal
  positions reachable by every participant.

## Location assumptions

Nearest eligible public road is the starting evidence, not the length of a
connected component. When normal position determination fails, additional
admissible recovery hypotheses may be considered, including beyond reported
GPS accuracy, with explicit uncertainty. Directional reachability, GPS
accuracy, access legality, prior position/route and map completeness can inform
recovery. No arbitrary selection of a distant road merely because its network
is larger or its ETA is faster. Connected road length is an optional heuristic
to evaluate, not an owner-mandated rule. Exclude private/restricted vehicle
roads unless lawful access is established. Use normal OSM access semantics.
No dependence on provider, PBF index or regional road-length statistics.

## Traffic, bounds and availability

Missing traffic information means free-flow OSM cost on the affected segment,
not an impassable road. The best current ETA must remain available, with
"traffic data incomplete" status when appropriate. Keep the best separately
verified upper witness where available; do not certify a free-flow estimate as
a verified upper bound. Known closures and restrictions remain binding.
Provider speed may exceed a static model estimate if legally allowed. An
optimistic lower model must account for such faster speeds; a static assumed
speed is not automatically an admissible global lower bound. Never claim a
global certificate based on a finite sample, incomplete evidence or unknown map
coverage. If time/API/map limits are reached, publish the best current route
with its model scope and remaining uncertainty; continue useful work on later
refreshes. Preserve valid incumbent routes while refining alternatives.

## Performance, uncertainty and release

Aim for <1 s short Walking/Car, <2 s short Taxi and 10–15 s typical regional
2–4 person refresh with loaded data, measure full refresh and API work. These
are empirical targets, not worst-case promises. Movement should reuse exact
unchanged work where safe. Uncertainty for meeting point, individual arrivals
and optimal time should remain useful, with conservative estimates explicitly
distinguished from certified bounds. PBF accelerates tile acquisition only.
Equivalent OSM/traffic inputs must yield equivalent routing results regardless
of provider. Keep existing functionality or justify/test improvements.
Use independent comparisons and representative live-log replays before
release. Passing CI alone is insufficient.

## Architecture decisions are not requirements

The 3^N recovery ledger, longest-component policy, multiple reference
implementations, fixed cache limits, and traffic rotation are not mandatory.
Investigate factoring independent per-person position choices while retaining
any genuine joint constraints. Replace redundant routing work where proven
correct; use admissible bounds to order and exclude remaining alternatives.
