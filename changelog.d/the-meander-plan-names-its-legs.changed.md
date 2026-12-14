- A meander plan names the legs of its comb. The kernel's
  `AnalyticMeanderPlan` has `leg_point_indices` (per leg, the indices of
  its two end points in the plan's points; a leg ends on the point at
  which the next arc begins), the placement moves them to the points
  that replace the run (`replacement_leg_point_indices`), and
  `MeanderPlanner` returns them as `leg_point_indices` of a plan. The
  plan kept on a matched record (`meander_auto_plan`) has them as
  indices into the record's centre line, with
  `replaced_run_point_indices` (the first and the last point of what
  replaced the run); `meander_point_indices` in
  `records/route_records.py` moves an index of the plan to the line and
  follows the points the splice drops. A plan that names no legs is an
  error where the record is planned.
- The box the meander placement checks free, reports as `selected_box`
  and reserves is deeper than the comb by `GRID_CLOSING_ROOM_UM`
  (0.032 um, `crates/router-core/src/meander/search.rs`): the tip of a
  U-turn can be moved away from its run by that much and stays inside
  what was checked. A comb whose room is blocked is placed elsewhere or
  refused. On the thirteen matching circuits (`heater_s_mod` and the
  twelve `cascade_*`) every `selected_box` is 0.032 um deeper, no
  `selected_grid_rect` changes, no comb takes another place and the
  route layer is unchanged (XOR empty), as are the SUMMARY line and
  `gds_length_um`; `benes_4x4_flat` and `clements_8x8` are unchanged.
- Harness: `matching.leg_not_named`, `matching.leg_not_across_the_run`
  and `matching.leg_too_short` are new: the legs the plan of a record
  names are straights of its centre line that stand across the run the
  comb replaced and are at least the plan's least straight long.
- Removed from the kernel's binding: `MeanderPlanner.realize`, which had
  no caller, and the `total_length_um` entry of the checked endpoint
  corrections (`apply_checked_endpoint_corrections` and
  `apply_checked_endpoint_corrections_and_commit`), which the package did
  not read: the length of a corrected line is the record's
  (`with_centerline`).
