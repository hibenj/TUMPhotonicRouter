- A regular run over circuits outside the benchmark families (issue 51).
  `benchmarks/generated.py` makes a circuit of generic PDK components from
  a kind, a seed and limits (routing grid, bend radius, directions,
  density, counts); `scripts/generated_circuits_check.py` routes each
  through the command line and compares how the run ends with
  `tests/baselines/generated_circuits.json`. A stage of `scripts/check.sh
  --full`. 62 cases are pinned: 41 route, 21 are known failures, each with
  its issue (236, 242, 243, 244, 245). The check is red on a new failure, on
  a pinned failure that ends in another way (the error line is compared
  whole) or routes, and on one without an issue. `--sweep N` routes other
  seeds and lists the failures; `--case <kind>-<seed> --keep DIR` keeps one
  case.
