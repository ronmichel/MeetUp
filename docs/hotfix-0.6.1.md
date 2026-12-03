# v0.6.1 hotfix (separate from CSR PR #37)

Base: released v0.6.0. No CSR or cache namespace changes. Fix regressions in small commits, preserve nominal vs verified traffic model, no PBF-dependent routing and no unrestricted global certificates.

- H1: model traffic ceiling equals OSM reference except explicit unrestricted motorway; prevent synthetic 160 km/h residential lower-cost shortcuts. This is a deliberate model assumption, not a legal speed claim. Update tests for the changed assumption; retain absolute speedup on explicitly unrestricted motorways.
- H2: distinguish evaluated OSM fallback from actually missing traffic evidence; preserve actionable failures.
- H3: restore bounded longest-local-public-network GPS selection, no route-time-driven relocation.
- H4: improve Egress A* only with conservative layer-aware cutoff inversion.
- H5: practical non-certifying geographic scheduling stop, preserve recovery/repair/traffic progress.

Architecture and dead-code cleanup stay in PR #37. No hotfix release/merge without separate approval and validation.

H2: evaluated unmonitored roads and matcher-approved vector fallback are complete only in the conditional traffic model. Keep their diagnostic counts and fallback length; do not mark them as missing data or invalidate an otherwise valid conditional bound. Unknown, partial and ambiguous evidence still remains incomplete. Actionable status precedence is retained even with a usable estimate.

H3 restores the exact pre-v0.6.0 longest-local-network selector. Compare only public components with projections in the configured bounded comparison radius, choose the nearest point of the longest discovered component, and retain deterministic nearest tie-breaking. No global-main relocation, target/traffic dependence or charged GPS walk. A winning wider root must enter through recovery, not an ordinary snap. Native Taxi keeps its own normal-radius occupancy hypothesis; pure Car references retain wider comparison.

H4: apply the actual walking suffix speed to moving EGRESS priorities. Invert cutoffs conservatively using the smallest possible layer speed at shared walking nodes, including moving meetings. Car-exclusive nodes can use the car speed for prefix inversion because no EGRESS state exists there. Preserve the full continuous terminal envelope pass, exact route witnesses and existing fixed-goal potential semantics. No unproved two-phase pruning in the hotfix.

H1–H4 validation follow-up: update pre-hotfix test expectations for the explicitly restored model semantics (including network growth and specific failure status). The disconnected-map continuation fixture now has two roads farther apart than the configured wider GPS comparison radius; it still requires a genuine new OSM connector. Use a floating-point tolerance for equivalent ETA. No relaxation of route equivalence or incomplete-proof assertions.
