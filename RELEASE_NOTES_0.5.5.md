# MeetUp v0.5.5 — Car scheduler corrections

- Separate speculative nominal traffic-fetch checks from real map scheduling. A rejected speculative gate cannot set map priority; compute the optimistic proof and recheck the actual gate instead. Preserve real map-first behavior when coverage is insufficient.
- Conditional GPS and expanded zone-egress recovery can finish acquiring traffic tiles once the static map is ready. Do not simultaneously defer map expansion when the scheduler still requests it. Recovery remains an estimate, never a global certificate.
- Keep an additional centimetre of clearance at the strict GPS recovery boundary.
- Fingerprint local walking tile records and commit memo updates on the event loop after cancellation checks. Prove normal and wider zone domains independently and build the full walking graph on demand using the current cancellation token.
- Regressions cover rejected speculative gates with actual closures, recovery requests on an initially missing traffic tile, and lazy wider-domain walking graph construction.

No migration or cache reset required. The actual field-test speed and provider matching still need measurement.
