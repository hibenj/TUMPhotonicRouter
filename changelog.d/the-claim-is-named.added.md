- A failed path-length matching names the claim of decision 0021: the
  nets that would be routed again to make room for a requirement that
  has, on every way the planner tried, a net to which one comb adds less
  than was asked. The rule (`plm/room_claim.py`) names the net itself,
  the nets that hold the strips beside its straights and the other nets
  that enter the same node, the largest need first and each net once;
  more than twelve nets are named and marked as over the bound. A net
  into an output of the circuit names no partner (its group is the other
  outputs, which the rule leaves out), and the claim says so
  (`partners_named`), as it says when the room of a net was not read
  (`room_read`). The
  failure carries the claim (`MatchingFailedError.room_claim`), the log
  has one line for it, and the report
  `build/verification/<benchmark>_failed_matching.json` writes it as
  `room_claim`. For it the planner keeps the slack of a requirement it
  could not place (`MeanderEdgeReport.slack_um`) and the room report gives
  a holder that is a net by its key too; neither goes into the GDS meta
  info. No net is routed again and no result moves: on
  `heater_s_mod_netlist_order` the rule names the three nets that were
  picked by hand when the case was first repaired.
