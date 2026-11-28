## Faster car mode and local map processing

- Verified incremental walking and driving graph construction, including mixed PBF/Overpass snapshots.
- Stronger static mixed-mode boundary proof, targeted frontier batches and provisional static ETAs.
- Reuse exact static results and saved per-mode map windows; batch local SQLite queries.
- Preserve the existing XYZ13 tile cache and independent TomTom traffic zoom.
- Additional timing diagnostics and bounded static mixed-mode GPS sensitivity.
- Harden traffic decoding, setup failure cleanup, PBF index recovery, optional settings and HTTP failure reporting.
- Avoid periodic regeneration of unchanged local PBF cells and duplicate writes of cached Overpass tiles.

**Compatibility:** no PBF schema rebuild, tile cache deletion, configuration migration or additional runtime dependencies required. Optimization tolerance is unchanged.

**Validation:** full offline regression suite, HACS, Hassfest and credential scan; the pull-request benchmark compares the same synthetic PBF fixture against v0.3.18. A prior measured run reduced car-switch time from 8.777 s to 4.686 s with zero model optimality gap in both cases. Real-world performance depends on the map, hardware and traffic. Certificates apply to the defined routing model and data, not unknown real-world road conditions.

Fully persistent prebuilt routing graphs and incremental shortest-path distance updates are not part of this release. Live Home Assistant/TomTom long-duration testing remains necessary.
