# MeetUp v0.3.42

- Use normal walking snap recovery for each GPS uncertainty scenario, including nominal alternative snaps and fixed walking targets.
- Keep original sampled coordinates and charge connector distance. No water classification or movement of samples.
- Continue evaluating all scenarios after failure; publish numeric uncertainty only when complete. Expose recovered scenario count.
- Keep offline batched fixed-target calculations for ordinary scenarios. No new dependencies, migrations or cache changes.
