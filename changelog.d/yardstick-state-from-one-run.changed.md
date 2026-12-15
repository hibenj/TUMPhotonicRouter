- The state of a yardstick case for path-length matching is read from
  one run. A failed matching now ends as an `ok=no` run that still fills
  `plm_groups` and `plm_over_tolerance` of its SUMMARY line, and a failed
  routing leaves both `-`, so `scripts/results/plm_yardstick_table.py`
  tells the three states apart without the second run with
  `--path-length-matching false`: `scripts/results/plm_yardstick.sh` no
  longer makes it, and `plm_yardstick_gate.sh` takes about a quarter of a
  minute instead of half a minute. `docs/plm_yardstick.json` loses
  `routed_rc` and `routed_ok` and holds the two counts for every case
  (`null` for a case that is not routed); the nine states are unchanged.
  `scripts/results/plm_yardstick_report.py` prints a third table, why a
  case is not matched: for whichever case is routed and not matched, per
  net over the tolerance its need, what one comb adds at least, the same
  without the height limit and who holds the room, read from the
  `<case>_failed_matching.json` in the archive of its run; for a case
  that is not routed the last line of its log. The table of reasons in
  `docs/reproduction/PLM_YARDSTICK.md` is that output and no longer
  written by hand. `plm_yardstick.sh` exits 1 and says so when a run
  leaves no log of its own in a results root that is used again.
