- The call from Python: `photonic_router.route_file(path, config=None,
  options=None)` routes a circuit file as the command line does and
  returns the layout. The package exports it with `route_circuit`,
  `read_circuit`, `RoutingConfig`, `FlowOptions`, `CircuitError`,
  `RunNotInOrderError` and `show_reports`; the user guide shows it in
  section 7.3 and `scripts/check_installation.sh` makes it with the
  installed package (issue 56). The `.toml` beside the file is read
  with it (a GDS gets its `[kinds]` and `[instances]` from it, and its
  `[flags]` and `[config]` are applied: see the entry on decision
  0024).
