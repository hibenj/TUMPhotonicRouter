- The fallback `routing.full_grid_search` is counted in every run. It was
  counted where the timing of a route is recorded, which a run without
  `--timing` skips, so the SUMMARY line of such a run did not name it
  (finding B6-10 of the review of 2026-12-02).
