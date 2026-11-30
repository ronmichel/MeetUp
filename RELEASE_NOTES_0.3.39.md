# MeetUp v0.3.39

- Skip the optimistic traffic lower solve when a verified vector-only incumbent in the optimized attachment model already meets the unchanged static lower bound within tolerance. Preserve the existing geographic proof metadata and closure guards.
- Keep pedestrian snapping policy unchanged during optimized car traffic fallback; retain the legacy fallback and optimistic proof relaxation where applicable.
- Include oversized road geometries in raster ambiguity checks.
- Add cancellation checkpoints to continuous edge optimization and directed pedestrian recovery.
- Clarify GPS sensitivity support in the README.

No new dependencies, configuration migration or cache format changes. No broader solver redesign.
