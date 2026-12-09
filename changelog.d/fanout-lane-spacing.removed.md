- The settings `fanout.fanout_lane_spacing_cells`,
  `fanout.fanout_protected_lane_spacing_cells` and
  `fanout.target_protected_lane_spacing_cells` and their three variables
  are removed. One name stood for two distances with two defaults, 11 and
  3; they are the constants `STATIC_STUB_LANE_SPACING_CELLS` and
  `PROTECTED_LANE_SPACING_CELLS` of `routing/route_jobs.py` now. Nothing
  set any of the three.
