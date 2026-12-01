# MeetUp v0.5.2

Car-routing field-audit corrections:

- Restore the exact geographic centre of a zone; the Home Assistant zone radius does not zero the travel time.
- Strict Car retains uncharged GPS correction. Directed pedestrian egress from legal road attachments and the final safe snap to the centre are charged at walking speed, with separate route geometry. Walking-only zone routing prefers the nearest safe pedestrian projection and explicitly recovers when disconnected.
- Keep fully observed, unambiguous vector closures in the frozen optimistic model; separate local evidence gaps from globally valid rematching-safe bounds and avoid unbounded speculative map expansion when the static corridor is established.
- Retain previous partial route evidence, align prefetch with measured TTL, defer redundant proofs, and avoid re-solving an unchanged paused route merely because its traffic observations expired. Stale traffic is not presented as live.
- Reuse static recovery and outside-bound work; compact oversized active map windows without deleting persistent tiles. Add a conservative reusable static reverse potential and bounded local closure reachability check.
- Batch fixed-zone strict-Car GPS uncertainty using directed reverse states with the same cost model. Explicit work and coverage limits remain.
- Bound traffic geometry caches by bytes and reduce repeated coordinate decoding. New offline route/reference regressions.

Traffic matching is still a model of provider evidence, not a guarantee of real-world closures or global optimality. Actual Home Assistant/TomTom performance requires field validation. No cache reset or migration required for this patch.
