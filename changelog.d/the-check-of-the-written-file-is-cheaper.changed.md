- The check of the circuit in the written file takes less time and finds
  what it found (issue 202): the rule for a route on a foreign instance
  cuts the routes to the boxes of the instances once and no longer loops
  over every instance and every route polygon per piece, and the widened
  path of a net is built once for the three places that read it. Measured
  on ten routed files, the check alone: 4.1 s to 1.9 s on
  `multiportmmi_32x32`, 6.5 s to 4.3 s on `cascade_16_folded`, 2.5 s to
  1.4 s on `benes_16x16_flat` with tiles; every report the same byte for
  byte.
