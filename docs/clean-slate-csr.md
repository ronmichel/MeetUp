# Clean-slate CSR refactor (C1–C10)

Baseline: validated v0.6.0 merge. No configuration or cache migration. Keep Python standard-library-only runtime, raw OSM PBF/Overpass interchange, exact route semantics, traffic evidence scopes, all Recovery and GPS guarantees, and PBF-independent routing policy.

| Step | Scope | State |
| --- | --- | --- |
| C1 | Remove legacy cache migration/import and obsolete index cleanup | Implemented (CI pending) |
| C2 | Versioned clean-slate cache namespaces; retain compatible raw PBF index | Implemented (CI pending) |
| C3 | Audit and remove unused runtime/solver/memo paths | Pending |
| C4 | Shared dense Walk/Car CSR network, exact turn rules | Pending |
| C5 | Validated binary CSR snapshots | Pending |
| C6 | Dense traffic costs and sparse split overlays | Pending |
| C7 | Integer-state routing with equivalent witnesses | Pending |
| C8 | Proven two-phase minimax, continuous terminal/transfer coverage | Pending |
| C9 | Switch all production modes, remove superseded solvers | Pending |
| C10 | Equivalence, memory, full-refresh and cold-start benchmarks | Pending |

Use small independent commits; preserve baseline reference tests until equivalent coverage exists. Do not remove verified-upper vs nominal-freeflow separation or merge short closure intervals by arbitrary epsilon. Do not promise universal subsecond latency or unconditional global optimality. No new release or merge from this branch without owner approval.

C1 removes the old endpoint-namespaced tile import and its marker/flag, obsolete active-index suffix cleanup, and the migration-only read/write wrappers. Current shared source scoping, budget and PBF index remain unchanged. Old directories are not imported, and normal cache clear only touches its current namespace; explicit cleanup of retired derived caches belongs to C2. Regression tests verify namespace isolation, no resurrection, and empty clear behavior.

C2 selects `xyz13-v2` for tiles and the active index, and `prepared-v2` for compiled snapshots. The actual object snapshot format remains MUPR05 until C5 changes the format. First prepared read/write discards only the retired `prepared-v1` sibling (executor I/O, no import). Old raw tile folders and obsolete HA storage indices are not read and may be removed manually while the integration is unloaded; do not delete request budgets or the compatible source PBF index. Normal cache clear does not touch unrelated namespaces. No migration or additional dependencies.
