# MeetUp v0.3.35 — performance and lifecycle hardening

- Compute each directed edge weight once, reuse fixed-target horizons per settled state, and update walking-search limits only on actual state changes.
- Skip transparent raster rows and reuse overlays when vector coverage grows over an unchanged raster snapshot. Raster changes trigger a conservative rebuild, including possible halo effects.
- Cooperatively cancel and drain PBF index builds before unloading, preserving atomic publication and shared-index locking. Batch barrier-node reads; use immutable SQLite readers and retain exact UTF-8 byte limits.
- Clear graph/position-dependent snap and traffic sensitivity caches on source changes and cache resets. Release redundant merge indexes on large certified maps; limit retained large mode snapshots.
- Share TomTom cache hits without holding the account ledger lock across HTTP; single-flight per tile, account-wide three-request concurrency, durable serialized reservations and reload-safe ledger ownership. Validate conflicting reset days at configuration time.
- Extract pure presentation/schedule and Overpass validation/backoff/budget helpers into independent modules; retain existing coordinator imports.
- Preserve recursive tile immutability and entity signature snapshot ownership. No storage migration or new dependencies; raw OSM/PBF tile format unchanged.

- Compact opt-in debug logging: phase timing and 15-second refresh heartbeat, deduplicated idle summaries, bounded PBF progress, separate Overpass timing, and explicit verbose trace logger.
