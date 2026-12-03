# MeetUp v0.6.0 — Routing semantics and production readiness

- Strict Car assumes the participant is already in a vehicle on a suitable public road; the GPS correction is not a physical walking leg. Taxi considers both occupancy hypotheses, optional access/egress and pure walking/car reference opportunities.
- Preserve the exact stationary target coordinate, legal road directions, stopping rules, turn restrictions and mapped pedestrian egress.
- Separate nominal free-flow fallback for missing traffic observations from verified traffic witnesses. Report incomplete traffic explicitly; never substitute a slower verified-only route for the nominal optimum.
- Add joint recovery ledgers, staged map expansion, bounded continuous transfer refinement and reusable static/traffic solves. No routing-policy dependency on a PBF index.
- Improve loaded-network lower bounds with weighted road costs, frozen GPS domains and bounded open-frontier geometry. Keep unrestricted physical and conditional extension scopes separate; no unconditional global optimality claim.
- Resume static GPS sensitivity across refreshes, reuse exact participant results and reverse potentials for fixed goals, and reuse completed joint searches for free meetings. Publish numeric uncertainty only for completed scenarios.
- Validate offline Walking, Car and Taxi regressions, same-host performance comparisons and regional 107,968-road simulations including complete free-meeting GPS scenarios.

No new runtime dependencies. The release does not introduce CSR or the proposed clean-slate cache architecture; those are separate future changes. Existing compiled snapshots are version-keyed and may rebuild automatically. No config-entry migration is introduced. Real-world latency depends on network size, available map data and traffic observations.
