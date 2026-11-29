## MeetUp v0.3.28 — PBF diagnostics and traffic retry hardening

- Diagnose a local PBF index with a globally unknown incomplete-way extent as `incomplete_extract`, warn once per source version and skip futile local extraction attempts. The index is built and remains reusable, but its geographic coverage cannot be certified. Overpass remains the fallback. Use an extract with complete ways or repair the missing references. No speculative bounding-box margin is treated as proof of coverage.
- Keep unfinished initial Traffic searches eligible for downloads after expiry, even with stationary refresh disabled. Settled stationary searches remain cache-only.
- Stop acquiring Traffic tiles immediately on a terminal deadline, authentication or ledger failure; a time-limit rejection consumes the remaining acquisition budget. Do not mark untouched tiles as attempted. Evaluate any already downloaded, pinned snapshot before publishing.
- Remove the obsolete HACS README rendering option.

No new runtime dependencies or cache/configuration migration. The full regression matrix (Python 3.12, 3.13, 3.14), HACS, Hassfest, credential scan and three comparison benchmarks passed on the development pull request before the version bump. Publication requires successful validation of the final main commit. Live Home Assistant/TomTom and regional PBF field tests remain outstanding.
