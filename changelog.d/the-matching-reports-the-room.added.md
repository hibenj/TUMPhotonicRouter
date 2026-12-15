- The path-length matching reads the room (design note 0011, slice R1,
  for one comb per net and without the failure message). Before the first
  meander is planned, the kernel reads for every net that may take a
  requirement's length (the requirement's own net and its upstream
  candidates), per straight and side: the free depth beside it and who
  holds the cells that end it, one comb its own acceptance step takes
  there, within the limit on the amplitude and without it, and what keeps
  that comb from being deeper (another net, a fixed obstacle, a planned
  meander, the edge of the grid, or the limit itself). The numbers come
  from the strip check and the acceptance step the planner itself uses
  (`crates/router-core/src/meander/room.rs`), so a comb the report gives
  is one the planner places when it is asked for it at that depth. Per
  net the report gives `one_comb_extra_um`: one comb adds at least this.
  It is not what the net can take (several combs add more, and combs
  planned later take room), and the planner's search over a fixed list of
  depths can still miss the comb. The report is the entry `room` of
  `meander_insertion_report` in the GDS meta info. No plan, comb, routed
  result or verdict changes. Measured on 2026-12-15: 0.04 s on
  `heater_s_mod` and 0.37 s on `cascade_16_diagonal`, under half of the
  matching phase, so the room is read in every matching run.
