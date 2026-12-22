- The cells opened for a net around its ports keep `waveguide_clearance_um`
  to the shapes of foreign instances (issue 187, step 2). The lane of a
  port, the cell a route starts in and the cells of an endpoint bump used
  to be opened whatever lay there, which took the clearance away near a
  port. A cell under a shape of an instance that is neither end of the
  net, or within `ceil(clearance / grid)` cells of one, now stays closed;
  the halo of the net's own two instances stays open. At the default of
  0.0 only the cells under a foreign shape stay closed. A net whose route
  would start or end in such a cell ends before the search:
  `error: No route for <net>: port <instance,port> blocked by instance
  <name>`, exit code 3, where the run used to go through the shape and
  fail its verification with exit code 1. `cascade_8_compact`,
  `cascade_12_compact` and `cascade_16_compact` (clearance 3.0 um) no
  longer pass a foreign MMI closer than their clearance: the smallest
  distances were 2.524, 4.952 and 2.524 um (1, 0 and 5 warnings) and are
  14.789, 11.268 and 14.789 um (no warning); their pinned lengths and
  matching numbers hold. The nine cells of the paper gate are unchanged.
  The yardstick case `elite_opa9` ends with `port tgt_7,o1 blocked by
  instance obstacle_0` where it was routed and not matched: its pin stands
  inside the obstacle.
