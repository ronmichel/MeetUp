# MeetUp v0.3.38

- Evaluate normal-domain pedestrian recovery before widening car/zone attachment radii.
- Compute expanded-snap uncertainty and selected snap logging from the final (possibly hysteresis-held) meeting point.
- Check directed reachability to common car stops for one-way walking components, preserving the bidirectional fast path.
- Use a consistent traffic client clock for final pinned-snapshot expiry counts.
- Remove unused witness error field and return value; retain per-tile errors.

No new dependencies, configuration migration or cache format changes.
