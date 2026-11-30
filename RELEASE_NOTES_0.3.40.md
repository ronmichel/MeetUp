# MeetUp v0.3.40

- Add a route distance sensor (km) per source slot; stationary and unavailable sources have no route.
- Publish the selected solver witness as GeoJSON, with separate foot, car and straight-line snap attributes. Uncharged GPS correction stays excluded from distance.
- Trace pedestrian routes from settled labels without extra shortest-path runs; reuse existing directed mixed/traffic path witnesses.
- Keep geometry synchronized with grouping, fixed targets, hysteresis, traffic visibility and source changes. Exclude geometry from Recorder attributes and diagnostics.
- Document ha-map-card configuration.

No new runtime dependencies, configuration migration or cache format changes.
