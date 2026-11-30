# MeetUp v0.3.43

- Add a live read-only GPS mirror per coordinate slot (`device_tracker.meetup_coordinate_source_N`). Preserve source position, GPS accuracy, name and picture; updates do not depend on route recalculation.
- Replace Car/Stationary/Mixed Routing switches with `select.meetup_travel_mode_N`: stationary, walking, car, taxi. Taxi maps to the old mixed routing model. Atomic selection; traffic switch retained for Car and Taxi.
- Store the selection using HA RestoreEntity, preserving the mobile preference for zones. No changes to routing, traffic, or cache algorithms.
- Fresh setup requested; no migration of removed switch states. Update old dashboard/automation references.
