- A meander is planned inside the routable box (issue 167). The planner
  of the path-length matching was not given the keep-out outside the
  box, the 20 um of grid padding that is static for every route, so a
  comb could be drawn in it: one each on `cascade_8_compact` (18.7 um
  beyond the box), `heater_s_mod` and `cascade_16_folded` (3.5 um). The
  photonic verification did not report it, because its check reads the
  centre line of a record, which does not hold the meander.
  `gds_length_um` of `cascade_8_compact` and `cascade_8_diagonal` in
  `docs/plm_baseline.json` moves by 0.04 um with the combs that lie
  elsewhere.
