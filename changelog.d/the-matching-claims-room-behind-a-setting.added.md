- Path-length matching can claim room back from the routing (decision
  0021), behind a setting that is off: `--path-length-claim-rounds N`
  (0 to 3, default 0; `path_length_claim_rounds`). When a matching fails
  and a net has, on every way the planner tried, no room for one comb,
  the nets of the claim (the net, the nets that hold the strips beside
  its straights, the other nets that enter the same node; at most
  twelve) are ripped up and routed again in one batch through the open
  routing session (`RouteNetsRustSession.reroute`, which calls the
  shared `rip_up_and_reroute` and makes the records, phase 8 and the
  artifacts again), and the lengths are matched again from scratch. A
  round must lower the number of unmet requirements. The loop
  (`plm/claim_rounds.py`) ends without a further round when the failure
  names no claim, the claim is over the bound, the bound of rounds is
  reached or the session routes with crossings on; it ends with a failed
  round when the batch does not route every net, every net comes back
  on its line, or the matching after it is not better. The run then ends
  by the failure of the last matching that was not worse than the one
  before it, with a paragraph of the rounds in its text; nothing is
  restored and no layout is drawn. A round is counted as the fallback
  `plm.room_claim`, is one line of the log, and is in the entry
  `room_claims` of `path_length_analysis`; the SUMMARY line has no field
  for it. With the setting at 3, `heater_s_mod_netlist_order` (case 9 of
  the yardstick) is matched after one round of three nets and its
  written file passes the check of the circuit and of the lengths; the
  three ELITE cases with a claim end as before. With the setting at 0
  no result moves. The stages `records` and `verified` that a reroute
  reports again replace the earlier reports for the logic harness, so a
  note of the records is counted once; a matching after a round that
  ends by another error than a failed matching keeps that error and
  says the rounds in its text.
