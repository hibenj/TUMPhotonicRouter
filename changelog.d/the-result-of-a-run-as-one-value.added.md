- `photonic_router.run_file(path, config, options)` routes a circuit and
  returns a `RunResult` in every case (issue 42): `ok` (the verdict of
  the SUMMARY line), `end` (a `RunEnd`: in order, not in order, wrong
  input, no route, defect; the ends of decision 0022), `not_in_order`,
  `summary` and `summary_line`, `error` (the error that ended the run
  as text: `kind`, `message`, `traceback`), `gds_file` (absolute),
  `name`. The value holds no object of the run and can be pickled.
  `route_file` and `route_benchmark` return and raise what they did.
  The exit code of the command line and `RunResult.end` come from one
  sorting (`run_result.end_of_error`). A circuit file that raises while
  it is read now ends its run with a SUMMARY line (`ok=no`) before the
  error; the exit code is the same. The collector of a run
  (`options.stats`) is set back to an empty one when the run begins.
