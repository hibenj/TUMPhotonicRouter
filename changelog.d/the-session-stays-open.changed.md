- The routing session stays open through the path-length matching.
  `RouteNetsRustSession` keeps its state (the kernel's router with every
  committed route) from `run` until `close`, readable as `state`;
  `route_match_and_realize` closes its session when the matching
  has ended and before a route is drawn, also when the routing or the
  matching raises, and `route_nets_rust` closes its session before it
  returns. Nothing reads the open session yet: it is the ground for the
  claim of decision 0021. No routed or matched result moves. The peak
  memory of a run with matching rises while the lengths are matched
  (`cascade_16_diagonal`: 799 MB to 861 MB, one run each); a run without
  matching is as before.
