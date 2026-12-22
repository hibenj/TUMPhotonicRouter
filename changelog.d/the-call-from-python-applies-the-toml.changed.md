- `photonic_router.route_file` and `run_file` apply the `[flags]` and
  `[config]` of the `.toml` beside a circuit, as the command line does
  (issue 42, decision 0024); before, they warned and routed with the
  defaults. A field of `config` or `options` that differs from its
  default goes over the `.toml`. `circuit_toml=False` is the run of
  before. The `UserWarning` is gone; a `.toml` that cannot be taken is a
  `CircuitError`. The two functions live in
  `photonic_router/python_call.py`.
