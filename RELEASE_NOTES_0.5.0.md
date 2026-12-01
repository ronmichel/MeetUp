# MeetUp v0.5.0 — multimodal Taxi field test

- Joint pedestrian access, directed driving and pedestrian egress optimization. A longer walk or a walking-only itinerary can be optimal.
- Explicit legal boarding/alighting witnesses, finite transfer candidates and continuous terminal meeting optimization where supported.
- Conservative geographic lower bounds and adaptive map coverage; strict Car-only and walking-only retain their established solvers.
- Lazy TomTom traffic refinement with pinned evidence, request budgets, closure-aware costs and retained evidence expiry even when congestion makes walking optimal.
- Staged GPS snap recovery and frozen-model GPS sensitivity; incomplete scenarios report unknown rather than misleading uncertainty.
- Coordinator dispatch, route geometry and existing Home Assistant result metadata.
- Offline regressions, independent solver comparisons and synthetic performance benchmarks in CI.

## Field-test limitations

Global certification is conditional on complete attachment coverage, a consistent OSM snapshot and the modeled transfer domain. Local traffic optimality is reported separately from rematching-safe global bounds; unverified estimates are not certified. Real-world pickup availability and unrestricted continuous transfers are not guaranteed. Public transport is not yet implemented.

This is a controlled live-test release, not a claim of production validation. Back up the current Home Assistant configuration before updating; no new migration is introduced. If a clean setup is needed, follow the README. Report regressions with redacted debug logs.
