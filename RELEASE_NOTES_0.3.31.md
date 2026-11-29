# MeetUp v0.3.31

- Preserve latent mobile speeds and mode/traffic preferences through zone and unassigned selections, options changes and HA restarts. Use native HA extra restore data, not unavailable state attributes.
- Remove unused initial source form; diagnose unassigned slots explicitly; reject newly configured all-zone selections and duplicate sources. One config-entry listener handles source changes.
- Cancel and drain owned HTTP, prepared graph and mode refresh tasks at unload; preserve budget accounting and prevent another mode refresh after stop. Remove unused shared tile cache only on final entry removal.
- Cooperative cancellation in walking/car graph assembly, connector construction and GPS sensitivity, including fixed-target reverse searches. No obsolete route is published. Some individual index/merge/executor operations remain noninterruptible.
- New entries use raster-first by default. Explicit existing traffic strategies are retained; valid vector cache entries are reused.

No migration, runtime dependency or entity ID changes. Offline regression and benchmarks do not replace live HA and TomTom field validation. Previously overwritten preferences cannot be recovered automatically.
