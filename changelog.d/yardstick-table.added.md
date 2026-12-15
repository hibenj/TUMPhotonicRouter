- The yardstick table for path-length matching
  (`scripts/results/plm_yardstick_report.py`, design note 0010, section
  4.3, with the quantities of design note 0011, section 1.4): per case the
  arrival of the outputs, the longest net before matching, the meander
  length, the total length and the bends per net read from the written
  file, the U-turns and the box area of the drawn combs, and the spreads
  measured in the file; for the seven cases after ELITE the reference
  line beside them, computed from ELITE's committed paths drawn with arcs
  of 5 um. Every column is shown and none is compared with a pin.
  `scripts/results/run_counting_combs.py` is `routing_flow.py` with one
  more line in the log, `drawn combs:`, read from the plan on the record
  of each net (the meander report of a run cannot be counted: 788 U-turns
  over its entries on `heater_s_mod`, 491 drawn);
  `scripts/results/run_and_archive.sh` runs it when `ROUTING_ENTRY` names
  it, and `plm_yardstick.sh` does. `scripts/results/compact_fold_pitch_sweep.py`
  gives the smallest column pitch at which `cascade_16_folded_compact`
  matches (760 um on 2026-12-15, as in decision 0013). The first capture
  is in `docs/reproduction/PLM_YARDSTICK.md`.
