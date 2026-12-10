- The tables of `heater_s_mod`, `heater_single` and the twelve cascades
  give an `mmi2x2` its physical length as internal delay (25.5 um: body
  and two tapers) instead of 0, and the column pitch of the compact fold
  is 800 um instead of 700 (decisions 0012 and 0013). The path-length
  matching inserts 1530, 4590 and 9282 um more meander for 8, 12 and 16
  modes; all thirteen circuits route clean as before.
  `docs/plm_baseline.json` is re-pinned; `docs/reproduction/PLM.md` has
  the numbers before and after.
