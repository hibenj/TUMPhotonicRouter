- `docs/reproduction/PAPER.md` records the two runs of the reference router
  LiDAR on ADEPT 128x128 of 2026-12-15, the cell of the paper's table that
  had no run behind it: with the matched crossing price and with price 0
  the run is stopped by the memory rule after 125 s, at 26.7 and 26.9 GB,
  before routing starts. `scripts/results/lidar_12h_adept128.sh` is the
  script of the two runs.
  The same document says what stands behind the empty cells of the baseline
  and of contribution 1 on Benes 64x64 and on the two 128x128 benchmarks:
  runs that hung in the repair and were ended by the limit or by hand, and
  cells without a run.
