- `--net-order plan-crossings-asc`, `plan-crossings-desc` or
  `plan-crossings-hybrid` without the topology plan (any crossing mode but
  `guided`, or `--crossings false`) is refused when the flags are read, as a
  flag that cannot be taken: one line and exit code 2. Before, the run built
  and placed the circuit and then ended as an internal error with exit code
  70 (issue 297).
