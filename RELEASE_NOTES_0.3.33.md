# MeetUp v0.3.33 — strict GPS car starts

- Mixed routing off: exactly one closest eligible public-road GPS projection in the main connected loaded car-road component, with no connector time or distance. Do not optimize or relocate this start according to traffic, destination, previous route or recovery.
- Mixed routing on and fixed-zone egress retain their physical walking connector costs.
- GPS scenario sensitivity re-snaps perturbed positions under the same policy, including pinned nominal traffic costs for strict GPS drivers. Only the GPS delta is applied to the displayed traffic ETA; no new provider request. Geographical lower bounds account for the uncharged GPS relocation. Open competing road components prevent a premature snap certificate.
- An expanded search uses the configured GPS recovery cap when mixed routing is off. If the road still cannot be located, report unresolved rather than inventing a route.
- Prepared graph format is disposable and rebuilt automatically; raw OSM/PBF tiles are retained. No migration or new dependency.
