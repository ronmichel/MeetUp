# MeetUp v0.3.37

- Prevent false no-route proofs for closed nearest pedestrian snaps with open alternatives.
- Use the failed source's own snap radius, including expanded pedestrian zone targets.
- Preserve TomTom witness prefetch error status and share in-flight downloads safely across entries.
- Use reachable car stops for mixed pedestrian recovery, allowing for open map connections.
- Restore static mobile rendezvous hysteresis with coherent route and connector metadata.
- Preserve search-area exhaustion classification; defer redundant wide recovery on an incomplete local corridor.
- Include aggregate snap and local tile diagnostics, prevent unresolved GPS provisional publication, respect the traffic clock and avoid irrelevant restored-mode refreshes.
- Memoize disk records after self-generated access touches; limit decoded tile batches by remaining area.

No migration, dependencies or cache format changes. Existing PBF and OSM tiles remain valid.
