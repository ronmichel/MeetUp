# MeetUp v0.3.41

- Give all sensors and switches stable, language-independent default entity IDs. Per-source IDs use the coordinate slot number rather than the selected source name, e.g. `sensor.meetup_route_distance_1`, `sensor.meetup_travel_time_1` and `switch.meetup_car_mode_1`.
- Keep translated display names synchronized with the currently selected source. Existing registry entity IDs, unique IDs, user customizations and restored switch preferences are preserved.
- Update the Map Card example and add identity regression tests.

No new dependencies, configuration migration or cache changes. Existing registered IDs can be renamed manually in HA if desired; the generic defaults apply automatically on fresh registration.
