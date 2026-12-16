- Path-length matching claims room back from the routing by default
  (decision 0021): `--path-length-claim-rounds` is 3 where it was 0. A
  matching that fails because a net has no room for one comb on any way
  now has that net, the nets that hold the room beside it and the other
  nets into the same node ripped up and routed again together, and
  matches again, for at most three rounds; `--path-length-claim-rounds 0`
  is the behaviour before. `heater_s_mod_netlist_order` (case 9 of the
  yardstick), which ended routed and not matched with 149.92 um unmet on
  one net, is matched after one round of three nets and is pinned so in
  `docs/plm_yardstick.json` (26 groups, 0 over the tolerance, 25166.354 um
  of meander, measured spreads 0.967 and 1.375 nm); it leaves the known
  errors of the logic findings. The three ELITE cases with a claim
  (`elite_opa4`, `elite_opa9`, `elite_odl6`) end routed and not matched
  as before, with the rounds in the text of their failure and the note
  `fallback.plm.room_claim` in their logic findings; on `elite_opa9` one
  requirement stays unmet where three did. No other pinned result moves:
  the thirteen circuits of `docs/plm_baseline.json` and the other
  yardstick cases match in their first matching and make no claim, and a
  test holds that no required cell takes the fallback.
