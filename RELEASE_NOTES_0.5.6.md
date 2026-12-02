# MeetUp v0.5.6 — Automatic slow-refresh logs

- Capture the existing detailed GPS, OSM, PBF, traffic matching, solver and scheduler traces in a per-refresh memory buffer, independently of Home Assistant's log level. Propagate the capture into executor workers without globally enabling DEBUG.
- Keep only refreshes taking strictly more than 30 seconds. Save a single running checkpoint and atomically replace it at refresh completion, cancellation or failure. Fast refreshes make no diagnostic file writes.
- Prefer `/media/meetup/`, with fallback to `<config>/meetup/slow-logs/`. Each run receives a unique timestamped log. Preserve the beginning and tail of oversized logs (8 MiB/20,000 records), mark truncation, and keep the latest 20 files in each directory.
- Redact configured traffic keys and common credentials; exact GPS and entity identifiers remain in these private local logs. Review before sharing.
- No migration, cache deletion, logger YAML or reconfiguration required. Existing route and traffic behavior is unchanged.
