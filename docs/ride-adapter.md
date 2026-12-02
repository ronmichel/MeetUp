# Multimodal routing: ride adapter contract

The static solver currently supports walking, driving and one optional
walk–drive–walk trip. `RoadRideAdapter` owns the frozen road traversal
costs, directional partial-edge costs, closure eligibility and legal stops.
`RideAdapter` defines the common duration contract: a lower bound over
departure times, and a feasible duration at a specified departure time.

## Future scheduled transit (not implemented)

1. Build an optimistic directed stop-to-stop network using only admissible
   minimum travel times. Include actual walking paths to all relevant stops,
   with no arbitrary maximum walking time in the proof.
2. Solve the optimistic walk/transit network. Use its result as a lower
   bound and as a witness directing timetable queries.
3. Evaluate the witness with service dates, actual departures, walking
   access and interchange times, minimum transfer rules and a pinned
   realtime-delay snapshot. Waiting is nonnegative; an absent service is
   not a zero-cost ride.
4. Retain the best feasible itinerary as the upper bound. Reconsider
   every optimistic alternative that can improve it. Do not equate an
   exhausted request budget with a certificate.
5. The final proof must also address OSM coverage and the timetable search
   horizon, independently of local realtime coverage.

The current road minimax envelope assumes time-independent piecewise
linear traversal costs. A timetable solver needs time-labelled states
(including trip/boarding/transfer identity as necessary), FIFO assumptions
or a more general label-correcting algorithm, and a separate proof for
continuous meeting positions. A time-dependent adapter is **not** plugged
into the static solver by this refactor. No GTFS feed, service calendars,
realtime requests or public-transit configuration are introduced.

## Static model scope

Taxi contains the walking and strict-car paths for the same normal
attachment hypotheses and graph, including mapped zone egress. This is
not an unconditional statement about different GPS recovery policies or
unknown roads. A road closure boundary can add a mapped target option in
the frozen comparison domain. All compared models must use the same domain.
