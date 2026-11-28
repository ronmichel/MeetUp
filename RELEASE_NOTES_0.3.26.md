## MeetUp v0.3.26 — reliability and performance audit

### Correctness and reliability
- Include reachable partial-closure boundaries in car snapping; preserve direction and connector checks.
- Pin valid Traffic responses through decoding and the complete current search, separate HTTP timing from decoder CPU, and recheck deadlines before requests.
- Reject uncertifiable incomplete PBF ways, retain long segments in Traffic matching, guard dynamic HA person-source feedback, and keep nominal ETA and model bounds consistent.

### Performance and storage
- Reuse exact append-only OSM merge state, eligible mobile walking distance labels, vector matching contributions and unchanged nominal Traffic overlays; fall back to a complete rebuild/solve if invariants fail.
- Use continuous lower envelopes for larger minimax problems; cache profile indexes and validated immutable overlays.
- Batch PBF index queries, add bounded optional cache/payload memory, use slotted records, and restore prepared graph metadata from verified fingerprints. Prepared static snapshots can also be saved with Traffic enabled.
- Share raw map tiles between compatible entries, while isolating custom Overpass pools and local PBF sources. Per-entry results and prepared graphs remain separate.

### Upgrade
No configuration migration or new runtime dependency. Derived PBF index schema 3 and prepared snapshots rebuild on demand. Old per-entry raw caches are not migrated to the new shared namespace; first use can re-extract or download tiles. Original PBF files are unchanged. Back up configuration and budget data as appropriate.

### Validation and limitations
The local audit series passed 680 offline tests and 142 subtests, 10,000 independently checked directed fixed-target networks, and 400 randomized continuous-envelope comparisons. The synthetic benchmark preserved model optima and showed faster graph construction and prepared persistence, but not a speedup in every case. The release workflow requires regression tests on Python 3.12/3.13/3.14, Hassfest, HACS validation and a credential scan before publication. Live Home Assistant/TomTom, 72-hour soak and million-edge benchmarks have not been performed. General dynamic car/mixed routing, process-wide RAM limits, asynchronous GPS sensitivity and batched cache writes remain future work. See DEVELOPMENT_AUDIT_0326.md for details. No guarantee of real-world optimality or absence of defects.
