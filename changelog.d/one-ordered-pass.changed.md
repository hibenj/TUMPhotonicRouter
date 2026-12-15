- The path-length matching plans every requirement in one ordered pass
  in the kernel (design note 0011, slice R3). It reads the room once,
  takes the requirement with the least slack first (room of one comb
  less the need), reserves each comb for those after it and plans a net
  that is asked again for its total. Of the places for a comb with the
  same number of U-turns, one held by a net that still waits for a comb
  is tried last. The selection pass, the final pass, the retry edge by
  edge and the split of a length over several straights of one net are
  removed, and with them the fallback key `plm.meander_split`, the
  report field `final_planning_mode` and the bindings `plan_requests`,
  `plan_final`, `room`, `reserve_rect` and `clear_reserved` of the
  meander planner (the room comes with
  the answer of `plan_in_order`). On the thirteen circuits of
  `docs/plm_baseline.json` and the nine yardstick cases the verdicts,
  nets, groups, inserted lengths, spreads and U-turns per net are what
  they were; some combs lie on another place of the same number of
  U-turns.
