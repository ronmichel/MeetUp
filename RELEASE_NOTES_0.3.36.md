# MeetUp v0.3.36 — live-log performance improvements

- Demand-sized local tile reads, avoiding speculative gzip/JSON decoding; exact source freshness and area checks retained.
- Accurate local batch timing with read, coverage and extraction components.
- Single static mixed-route memo keyed by exact profile, points, snap settings and proof inputs.
- Preserve incremental comparison state on moderately large car graphs with hard caps.
- Explain map expansion triggers and bound gaps.

No migration or new dependencies.

- Warm certified vector traffic refreshes can prioritize missing nominal-path tiles before the upper/lower proof; a final proof is mandatory even after download failure or budget exhaustion. Separate matching, nominal, proof and network-budget timing.

- Prior certified vector evidence is prefetched before matching/solving, including near-expiry tiles within a conservative bounded window; failed renewals retain the original fresh-at-pin entry. Current-search versions remain frozen after model evaluation starts.
- Append-only public-road union-find reuses previous components without mutating them; exact binary length totals preserve cold/incremental equivalence. Unresolved open public components receive map-frontier priority and detailed snap reasons.
- Version/epoch/index-file-identity PBF coverage memo and bounded search-local decoded tile memo (12 records, 8 MiB decoded data), no on-disk schema changes.
- Suppress redundant successful fast HA refresh logs, distinguish nested phase own time, show uncertainty status, and keep per-proof worker traces opt-in.
- Fixed-target solver caches horizons and avoids unused node-state lists and duplicate heuristic evaluation.

- Reserve part of each traffic request budget for newly discovered alternatives; optional early renewals capped at eight and preserve three seconds of network budget. Strict start history and accuracy-only changes that do not alter recovery radii no longer invalidate static memo keys.

- Walking snaps remain geographic nearest with charged obstacle-filtered connectors. Open disconnected pedestrian components prioritize their actual map frontier; alternative starts are considered only after a closed component is established. The same policy applies to mixed-mode and zone searches. Zone coordinate and per-mode time-optimized target attachments remain unchanged. Alternative-start uncertainty is reported as unavailable rather than mixing attachment models. Selected snap distances are logged separately from search radii.

- Reassess large remembered mode windows using the existing local working-set policy. Start sub-kilometre trips with mandatory seed tiles when a local PBF covers them, expand only on normal snap/route evidence, and retain the durable cache. Defer the walking open-node index until the geometric proof fails; lazily build forward/reverse adjacency and log index build durations separately. Existing bounded independent PBF mode snapshots benefit from the smaller graphs.
