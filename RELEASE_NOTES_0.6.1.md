# MeetUp v0.6.1 — Routing regression hotfix

- Restore OSM reference speed ceilings for traffic costs, except explicitly unrestricted motorways. Avoid speculative 160 km/h shortcuts through untagged residential and minor roads.
- Keep evaluated unmonitored roads and matcher-approved vector-gap fallback distinct from genuinely missing traffic evidence. Preserve specific configuration, authentication and request-budget statuses even when a fallback ETA is available.
- Restore bounded longest-local-public-network selection for Strict Car GPS, without charging a walking leg or choosing the road by route time.
- Use walking speed for the Taxi EGRESS minimax heuristic and conservative layer-aware boundary cutoff inversion.
- Prioritize local recovery and traffic evidence before optional geographic exploration. Pause speculative expansion after two evaluated extensions without material ETA improvement (max of one second and configured tolerance), or when a local scheduling criterion applies. Mandatory snap and component repair remains eligible. This heuristic may miss a remote improvement; no unrestricted global optimum is claimed.

The separate CSR/two-phase routing refactor is not included. No new runtime dependencies, configuration migration or tile cache namespace changes. Version-keyed prepared graphs can rebuild automatically. Validated by offline regression tests and synthetic regional/traffic benchmarks; real Home Assistant and live traffic performance still depend on the input network and observations.
