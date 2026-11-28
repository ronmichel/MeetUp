## Fixed zone sources — follow-up hardening

Includes all v0.3.21 zone support: select a zone as a permanent stationary centre, hide its walking speed field, disable its mode switches, ignore GPS report age for configured zones, and recalculate on centre edits.

Adds strict handling of repeated centre edits during routing, explicit zone-source diagnostics, no walking speed for zone slots, and additional regression tests for configuration, routing, source age, occupancy, switch guards and distinct exact targets.

No migration or cache reset required. Existing entity IDs are retained. The zone radius is a geofence property, not GPS uncertainty.
