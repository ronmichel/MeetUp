## Retry and sensitivity hardening

- Avoid redundant mixed GPS retries and repeated scenario solves.
- Reuse blocked unchanged searches while the local index is building; retry on readiness or changed inputs.
- Abort obsolete mode snapshots before the GPS retry.
- Do not memoize held previous points across modes.
- Clarify provisional uncertainty, fallback settings and zone-only configuration.

No cache migration, routing tolerance change or new runtime dependency.
