- The two gates name the benchmarks they compare (`--benchmarks` of
  `scripts/results/compare_paper.py` and `scripts/results/plm_table.py`), so a
  cell without a run is a mismatch, and a gate fails when its runner fails.
  Before, both compared with `--only-present`, and a results root without any
  run printed "all reproduced cells match". `--only-present` is removed.
