## Traffic snapshot lifetime

Keep each traffic tile version for the entire current route search, including OSM expansions. HTTP TTL still governs the shared cache and subsequent searches. Report refresh due separately from the quality of the frozen result; do not abort or label a newly completed route expired. Fix stationary pause so a due refresh can download new traffic.

- Reuse exact unchanged vector candidate domains across map expansions; recompute affected tiles and raster observations. Avoid unused walking profile builds with traffic.

- Separate bounded network time from CPU matching and publish usable provisional traffic routes during map expansion.

- Fixed-target A* for validated frozen traffic costs and a separate static all-snap outside bound, keeping unresolved local ambiguity distinct from geographic expansion.

- Bound fully evaluated finite ambiguity without assigning a speed to a particular road; possible closures and missing speeds remain unbounded. Reuse unchanged matcher grid cells.
