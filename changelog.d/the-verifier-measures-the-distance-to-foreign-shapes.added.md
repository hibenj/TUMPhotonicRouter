- The photonic verification measures the smallest distance between each
  route and the route-layer shapes of every instance that owns neither of
  its ports, and writes the smallest of the run with its net and instance
  into the `metrics` of its report (`smallest_foreign_distance_um`). A
  route closer than the run's `waveguide_clearance_um` is a warning
  (`waveguide_foreign_distance`): one line on standard error per net and
  instance, counted in `verifier_warnings`; `ok` and the exit code do not
  change (issue 187, step 1). `cascade_8_compact` has one: 2.524 um at a
  clearance of 3.0 um.
