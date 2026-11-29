# MeetUp v0.3.34 — snap-domain expansion priority

- Graph-frontier ranking preserves the priority of missing OSM tiles covering the full configured or expanded snap domain, even if the selected snap is closer.
- Cache-hit selection uses the same snap-domain predicate as the frontier ranking and candidate filtering, including the existing safety margin and legacy fallback.
- Added regressions for an expanded 500 m domain, competing graph scores, cache-hit filtering and the safety-margin boundary.
- No routing, ETA, traffic, configuration or entity changes. No migration or new dependencies. Raw OSM/PBF tiles remain reusable.
