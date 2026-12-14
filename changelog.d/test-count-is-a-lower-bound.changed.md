- `scripts/test_baseline.sh` takes the pinned pass counts of
  `tests/baselines/test_baseline.txt` as lower bounds: a change that adds
  tests no longer has to raise them, so pull requests that add tests do
  not change the same line. A change that removes tests still lowers the
  pin and says why.
