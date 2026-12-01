# MeetUp v0.5.1 — zone arrival hotfix

- A single configured Home Assistant zone is considered reached once every mobile participant's reported GPS position is within its configured radius. Remaining time and distance become zero without loading OSM data or requesting traffic.
- Cooperatively cancel obsolete network searches on arrival, recheck current GPS before publication, and do not reuse an arrived result after leaving the zone even below the movement threshold.
- Track zone radius edits and flag uncertain GPS boundary membership without inventing a time uncertainty.
- Retain the exact-centre routing model outside the zone and existing multiple-stationary-target rules.
- Regression tests cover strict Car with traffic, zero-trip publication, multiple mobile sources, invalid radii, boundary transitions and cancellation.

This targeted field-test hotfix does not address all pre-arrival traffic matching, geographic search or performance problems. No migration or cache deletion is required.
