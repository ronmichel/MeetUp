# MeetUp v0.3.44

- Stop GPS sensitivity at definitive failure after normal snap recovery; batch expanded zone targets with their actual radius, preflight mobile starts, and require complete alternative snap domains.
- Allow expanded mixed attachment stage before waiting for walking-network expansion; retain unresolved frontier when both fail.
- Distinguish Car and Taxi in mode-result reuse, PBF snapshots and warm map windows.
- Export recovered scenario count; show Taxi on route and travel-time sensors.
- Skip display geometry on optimistic-only traffic lower solves and compare route state using raw geometry instead of repeatedly constructing GeoJSON collections.

No new dependencies, migration or water-specific logic.
