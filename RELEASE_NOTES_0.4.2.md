# MeetUp v0.4.2

- Reload-free dynamic routing dimension, retaining graph and shared caches.
- Separate persistent draft and applied source configuration; guarded atomic commit under maintenance lock.
- Inactive slot entities hidden/unavailable, not registry-disabled; optional timestamp preference retained.
- Explicit missing/invalid source status, guarded restore and field-specific validation.
- No migration; no changes to solver algorithms.
