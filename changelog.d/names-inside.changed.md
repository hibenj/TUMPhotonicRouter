- Inside the package, the kernel, the tests and the scripts the variants
  have their new names only: the crossing mode is `discover` or `guided`,
  and comments speak of the discovering router, the guided router and the
  tile router (fourth slice of design note 0002). The older names are
  resolved where a caller gives them, on the command line and in a
  benchmark file. Three values that a report can hold are renamed with
  it: the footprint policies `allowed_discover_cluster` and
  `allowed_discover_degraded_cluster` (before: `allowed_lidar_pure_...`)
  and the reason `discover_mode_ignores_topology_plan` of a crossing plan
  that was not built.
