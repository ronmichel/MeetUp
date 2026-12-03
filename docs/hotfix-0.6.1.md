# v0.6.1 hotfix (separate from CSR PR #37)

Base: released v0.6.0. No CSR or cache namespace changes. Fix regressions in small commits, preserve nominal vs verified traffic model, no PBF-dependent routing and no unrestricted global certificates.

- H1: model traffic ceiling equals OSM reference except explicit unrestricted motorway; prevent synthetic 160 km/h residential lower-cost shortcuts. This is a deliberate model assumption, not a legal speed claim. Update tests for the changed assumption; retain absolute speedup on explicitly unrestricted motorways.
- H2: distinguish evaluated OSM fallback from actually missing traffic evidence; preserve actionable failures.
- H3: restore bounded longest-local-public-network GPS selection, no route-time-driven relocation.
- H4: improve Egress A* only with conservative layer-aware cutoff inversion.
- H5: practical non-certifying geographic scheduling stop, preserve recovery/repair/traffic progress.

Architecture and dead-code cleanup stay in PR #37. No hotfix release/merge without separate approval and validation.

H2: evaluated unmonitored roads and matcher-approved vector fallback are complete only in the conditional traffic model. Keep their diagnostic counts and fallback length; do not mark them as missing data or invalidate an otherwise valid conditional bound. Unknown, partial and ambiguous evidence still remains incomplete. Actionable status precedence is retained even with a usable estimate.
