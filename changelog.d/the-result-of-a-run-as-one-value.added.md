- `photonic_router.run_file(path, config, options)` routes a circuit and
  returns a `RunResult` for every run that began (issue 42): `ok` (the
  verdict of the SUMMARY line), `end` (a `RunEnd`: in order, not in
  order, wrong input, no route, defect; the ends of decision 0022),
  `not_in_order`, `summary` and `summary_line`, `layout`, `error`,
  `gds_file`, `name`. `route_file` and `route_benchmark` return and raise
  what they did. The exit code of the command line and `RunResult.end`
  come from one sorting (`run_result.end_of_error`). The warning about a
  `.toml` beside a circuit now begins "the .toml beside '<path>' is not
  applied in a call from Python".
