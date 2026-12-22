- `photonic_router.route_file` and `run_file` apply the `[flags]` and
  `[config]` of the `.toml` beside a circuit, as the command line does
  (issue 42, decision 0024); before, they warned and routed with the
  defaults. A field of `config` or `options` that differs from its
  default goes over the `.toml`. `circuit_toml=False` is the run of
  before. The `UserWarning` is gone; a `.toml` that cannot be taken is a
  `CircuitError` from `route_file` and a result with `WRONG_INPUT` from
  `run_file`. The two functions live in
  `photonic_router/python_call.py`.
- What a run is routed with is said by one function,
  `run_arguments.run_settings`, for the command line and for the call
  from Python. The parser of the flags, `load_benchmark_defaults`,
  `configuration_flags` and `alias_notes` moved from
  `photonic_router/cli.py` to `photonic_router/run_arguments.py`;
  `cli.py` keeps `main`, the exit codes and `run_as_program`.
- `ObstacleOptions` has the fields `obstacle_mode` and
  `clear_port_open_cells_from_static`, and the command line no longer
  fills `static_obstacle_config`: the flow builds the obstacle map from
  the single fields (`ObstacleOptions.map_config`), with the same
  values as before. `flow_config.build_static_obstacle_config` is gone.
- `ObstacleOptions.obstacle_clearance_um`, the older name of
  `waveguide_clearance_um`, is taken when the options are built: its
  value goes into `waveguide_clearance_um` where that is `None`, and the
  field reads `None` afterwards. The map is built with the same
  clearance as before.
