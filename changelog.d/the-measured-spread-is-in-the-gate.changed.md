- The SUMMARY line of a run has two new fields, directly after
  `meander_inserted_um`: `gds_length_errors`, the number of failures of
  the check of the written GDS of a run with path-length matching
  (decision 0015), and `plm_measured_spread_um`, the largest spread
  measured in that file over the matching groups and the matched outputs
  that are held to the tolerance, in micrometres to six decimals. Both
  print `-` when the check did not run (no matching, `--show-klayout`, a
  run that ended before the GDS). A group declared unmatched enters
  neither field and stays in `plm_over_tolerance`. The existing fields
  and their order are unchanged; a script that reads the line by position
  after `meander_inserted_um` has to read it by key (slice 3 of design
  note 0010).
- `scripts/results/plm_table.py` reads four more quantities and compares
  them, and `docs/plm_baseline.json` holds them for the thirteen
  circuits: `gds_length_errors` and `measure` exactly,
  `measured_group_spread_um` and `measured_output_spread_um` to 1e-6 um
  (`MEASURED_SPREAD_TOL_UM`; the lengths and the booked spreads keep
  0.01 um). `scripts/results/plm_gate.sh` therefore fails on a spread
  measured in the file that moves by more than a thousandth of a
  nanometre, and on a failure of the check.
- A compared quantity that an entry of the baseline does not hold is a
  mismatch (`... missing in the baseline`). Before, a missing quantity
  passed when the run had no value for it either.
- `scripts/private_circuits_check.py` shows the two new fields of a run
  that passes.
