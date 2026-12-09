- The setting `router.crossing.disable_rust_crossing_validation` and its
  variable `PHOTONIC_ROUTER_DISABLE_RUST_CROSSING_VALIDATION` are removed:
  the kernel always checks a crossing route on the grid. Nothing set the
  switch, and the group `router.crossing` held nothing else.
