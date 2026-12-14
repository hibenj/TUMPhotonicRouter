- The record of a net that the path-length matching gave a meander
  holds the centre line with the meander in it, and its
  `total_length_um` is the length of that line (`with_meander` in
  `records/route_records.py`, the one splice; the routed length before
  the meander is the analysis's `routed_length_um` of the edge). Before,
  the record kept the line and the length from before the meander and
  carried the comb's points in its plan, the kernel spliced while it
  drew (`MeanderPlanner.realize`, which has no caller in `python/` now)
  and the harness spliced a second time. Every record is drawn the same
  way from its line. The route layer of the six circuits compared
  (`cascade_8_compact`, `cascade_16_folded`, `heater_s_mod`,
  `benes_4x4_flat`, `clements_8x8`, `cascade_8_diagonal`) is unchanged
  (XOR empty), as are the SUMMARY line and the layout info.
- The photonic verification reads the meanders: its checks of a net's
  own line (outside the routable box, self-intersection) see the comb.
  The self-intersection check no longer lays out every pair of segments
  as a matrix (1.3 GB a boolean array for a line of 36,619 points): a
  line GEOS finds simple is accepted, and the rule is asked only of the
  pairs whose boxes overlap. Its rule is unchanged.
- A record takes one meander: a second plan for a record that carries
  one, or for an edge already planned in the same pass, is an error. A
  plan without a run of the centre line or without points is an error
  where the record is planned, not where it is drawn.
- The plan of a record (`meander_auto_plan`) no longer carries
  `selected_run_start_index`, `selected_run_end_index` and
  `selected_meander_centerline`: they described a line the record no
  longer holds.
- Harness: `matching.extra_not_the_report` and
  `matching.extra_length_negative` are statements about the length a
  record gained over the routed length of the analysis (to 1e-6 um), no
  longer about a number in the plan; `matching.plan_without_extra` is
  new; `realized.centerline_uncovered` and
  `realized.length_not_the_record` are made for a net with a meander as
  for every other.
- The routes overview reads a record's length as the total of its net;
  the routed length of its legend is that total less the meander.
