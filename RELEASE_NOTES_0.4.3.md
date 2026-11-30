# MeetUp v0.4.3

- Correct one-based missing slot indices; consistent initializing status during source commit.
- Guard stale slot controls while editing incomplete or invalid drafts; speed unavailable for unassigned sources.
- Human-readable source validation reasons and safe diagnostic error codes; field-specific global configuration errors.
- Start shared source catalog before platform forwarding and clean up partial registration failures.
- Reset local PBF working-set hints only when source identities change. No solver changes or slot reloads.
