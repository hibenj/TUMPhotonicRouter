- The path-length matching chooses a meander from the room beside the net
  (design note 0011, slice R2). For a length on a net it tries the
  endpoint insets largest first, as before. Within one inset it takes
  the comb with the fewest U-turns that fits beside one of the net's
  straights, on either side, at the exact amplitude the length needs
  within the height limit (`--path-length-meander-height-um`). Before, it tried the
  height limit and then a fixed list of lower heights (40, 30, 24, ...
  um) and missed a comb whose amplitude lay between two of them.
  `cascade_16_folded_compact` at a column pitch of 700 um, which failed
  for that reason, now matches, and the yardstick case
  `cascade_16_folded_compact_700` is re-pinned as matched
  (`docs/plm_yardstick.json`, `tests/baselines/logic_findings.json`).
  On the thirteen circuits of
  `docs/plm_baseline.json` one or two meanders per circuit are deeper
  and have fewer U-turns (10087 U-turns in all where there were 11185),
  and none has more. The verdict, the nets, the groups and the inserted
  length are what they were. Re-pinned: `gds_length_um` moves by 0.006
  to 0.978 um, because the area of the strips follows the comb, and the
  spread of the outputs moves on nine circuits and stays within 2 nm
  (largest 1.968 nm); `docs/reproduction/PLM.md` has the table.
- The list of depths is gone from the kernel and from the binding:
  `MeanderPlanner.plan_centerline` no longer takes `box_depths_um`, and
  the results of `plan_requests`, `plan_final` and
  `auto_meander_search_config_rs` no longer carry it. The planner's
  profile counts `comb_count` (numbers of U-turns tried) where it
  counted `depth_count`.
- `box_depth_um` has another meaning. It was the one depth the planner
  tried for a call; now it is an upper bound: the amplitude of a comb is
  at most the smaller of it and the height limit. The matching passes
  the height limit for both, so nothing changes there. The one entry
  that takes a value of its own is
  `Router.route_single_net_with_auto_meander_and_commit` of the binding,
  which only the binding's own tests call.
- The text of a failed matching no longer says that the planner tries a
  fixed list of comb heights; it says how the planner chooses, and that
  a plan can fail beside a strip that read enough because a meander
  planned earlier holds the room or because the length asked needs a
  comb of another height than the strip takes.
