# MeetUp v0.3.36 — live-log performance improvements

- Demand-sized local tile reads, avoiding speculative gzip/JSON decoding; exact source freshness and area checks retained.
- Accurate local batch timing with read, coverage and extraction components.
- Single static mixed-route memo keyed by exact profile, points, snap settings and proof inputs.
- Preserve incremental comparison state on moderately large car graphs with hard caps.
- Explain map expansion triggers and bound gaps.

No migration or new dependencies.
