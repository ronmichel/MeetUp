# MeetUp v0.4.1

- Stage desired slot count independently of the active routing dimension. Select all requested sources before a reload; coalesce rapid edits.
- Keep four source selectors loaded, hide inactive ones, and retain registry-disabled status for all other inactive slot entities.
- Use HA's own delayed registry reload when enabling entities, rather than requesting a competing reload. Hide obsolete route data and suspend calculation while staging.
- No changes to routing algorithms, traffic models or persistent cache formats.
