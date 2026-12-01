# MeetUp v0.5.4 — Car audit follow-up

- B1: Prove zone pedestrian egress with a two-sided boundary lower bound, subtract the minimum feasible driving time, handle sealed disconnected/one-way components and certify nearest-snap recovery only if the original predecessor domain is sealed. Reuse local walking graphs across unrelated Car graph expansions using the actual local tile contents; graph-dependent approach caches still belong to the current graph.
- B2: Discard tiny endpoint-only closure overhangs when a genuine interval of the same feature reaches the shared junction on another edge. Keep isolated ambiguous slivers uncertain and genuine interior closures intact.
- B3: Bound optional fixed-zone strict-Car sensitivity by a cooperative 0.5 s deadline and 40,000 traffic / 100,000 static reverse relaxations. Use the existing open-node index for competing GPS components instead of a whole-component-map scan. Incomplete samples do not produce a numerical uncertainty.
- B4: Detect blocked complete departures including downstream partial closures, while retaining legal partial drives and zero-drive mapped foot egress. Extend bounded, explicitly uncertain GPS recovery to mobile meetings; restrict their reachable stopping domain when no complete departure is possible. No global proof from an alternative GPS hypothesis.
- B5: Allow nominal prefetch before proof despite unrelated closures, extend previous-witness motion allowance to 3 km, clear graph-dependent memos at graph replacement, position reset, map clearing and mode snapshot restoration.

All changes are limited to the Car/legacy shared solver path; layered Taxi issues remain separate. No migration or cache deletion required. Real-world latency and traffic matching still require a field test.
