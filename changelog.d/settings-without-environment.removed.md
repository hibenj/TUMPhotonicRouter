- No environment variable sets a setting any more: the `PHOTONIC_ROUTER_*`
  variables are not read. A setting is set by its path, with
  `--set <group>.<field>=<value>` on the command line or in the `[config]`
  table of a benchmark's file, whose keys are now paths
  (`router.search.long_straight_congestion_weight = 0.05`). A value that
  does not fit its setting ends the run with a message that names the
  setting; before, some variables kept the default in silence. The variable
  `PHOTONIC_ROUTER_ASTAR_TIMEOUT_S` has no successor: the timeout is set in
  milliseconds, `router.search.astar_timeout_ms`. `PHOTONIC_ROUTER_SYNTH`,
  which describes the synthetic benchmark and is no setting, stays.
