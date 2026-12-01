# MeetUp v0.5.3 — blocked Car start and closure egress audit

- Drive only on finite open car portions, then follow legal mapped pedestrian paths to the unchanged zone centre. Allow zero-drive egress from an already occupied car-only closure without moving the strict GPS projection.
- Detect a blocked strict GPS root (including all outgoing directions at a junction) before enumerating target snaps; try immediate pedestrian egress in the configured extended zone radius, then a confirmed-open alternate public-network projection only within reported GPS uncertainty and map coverage. Explicitly label the alternate hypothesis, never certify it as the actual location. Avoid a full target-only recovery or speculative map expansion when the frozen confirmed start is blocked.
- Treat tiny (<3 m and <half an edge) endpoint-only closure overhangs as ambiguous evidence, not hard closures; aggregate contiguous feature segments first. Preserve actual interior and fully covered short closures.
- Cache graph bounding boxes and bounded obstacle-filtered attachment geometry while applying current closure eligibility every solve. Trim oversized short-trip active windows without requiring a mode switch or deleting durable tiles; retain expansion and hysteresis.
- Regression tests cover partial and full closures, foot access restrictions, uncertainty hypotheses, geometry cache parity, and short-trip compaction. No migration or cache deletion required.

Traffic matches and GPS recovery remain conditional estimates. Real trip latency and closure locations require a new field test.
