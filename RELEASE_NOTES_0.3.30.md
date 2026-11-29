# MeetUp 0.3.30

- Native per-slot source selectors for people, device trackers and fixed zones, with persistent selections and no source-change reload.
- Slot-based entity IDs stay unchanged; integration-provided friendly names track the selected source.
- Cooperative cancellation and invalidation of superseded routing/schedule results; retain reusable maps and traffic geometry.
- Compact directed-segment geometry cache (32 MiB default, configurable), safe cross-graph reuse and batch-hit protection.
- Bounded traffic download pipeline with unchanged account quota, request spacing and route authorization; separate solver and cache diagnostics.
- Expanded offline source-switch, geometry and HTTP regression coverage.

Existing version-1 entries upgrade in place. Select the new source entities on the MeetUp device. A restart is needed to load the new integration version, not to change sources thereafter.

Offline CI and synthetic benchmarks are not a substitute for live Home Assistant and TomTom testing. The cache size is an estimated per-matcher bound, and actual route and matching speedups depend on the input.
