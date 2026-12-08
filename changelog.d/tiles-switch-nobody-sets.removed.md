- `CrossingGridGeometry.router_fallback` is removed. No setting, flag or
  benchmark file could switch it off, so a band without a feasible
  crossing structure always kept its nets for the router (the named
  fallback `crossings.layer_to_router`); the branch that raised instead
  was reached by one test only (review finding `B6-03`).
