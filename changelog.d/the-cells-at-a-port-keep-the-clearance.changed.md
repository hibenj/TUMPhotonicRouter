- The cells opened for a net around its ports keep the clearance of the
  obstacle map to the shapes of foreign instances (issue 187, step 2).
  The lane of a port, the cell a route starts in, the cells of an
  endpoint bump and the fan-out stub of a port used to be opened whatever
  lay there, which took the clearance away near a port. A cell that the
  map blocks for a shape of an instance that is neither end of the net,
  or for a shape the top cell draws, now stays closed; the cells blocked
  around the net's own two instances stay open. The rule is the map's on
  every obstacle layer and in every mode: with bounding boxes the box of
  a shape widened by `waveguide_clearance_um` (at the default of 0.0 the
  box alone), beside a heater `heater_clearance_um` across its long axis,
  with `--obstacle-mode rasterized_polygons` the cells under a shape and
  none around it, as the map has it there. A net that ends at a tile or a
  link of a pre-placed crossing grid stays out of the other tiles and
  links, not out of the cells blocked around them. A run with a port
  whose route would start or end in such a cell, or whose fan-out stub
  passes one, ends before the search and names every such port of the
  circuit in one line: `error: No route for <net>: port <instance,port>
  blocked by instance <name>. ...` (or `blocked by a shape the top cell
  draws`), exit code 3, where the run used to go through the shape and
  fail its verification with exit code 1. `BlockedPortError` is a
  `NoRouteError`. `cascade_8_compact`, `cascade_12_compact` and
  `cascade_16_compact` (clearance 3.0 um) no longer pass a foreign MMI
  closer than their clearance: the smallest distances were 2.524, 4.952
  and 2.524 um (1, 0 and 5 warnings) and are 14.789, 11.268 and 14.789 um
  (no warning); their pinned lengths and matching numbers hold. The nine
  cells of the paper gate are unchanged.
- The translation of an ELITE case draws an obstacle that holds a pin as
  a shape of that pin's instance and no longer as an instance
  `obstacle_<n>` of its own (`elite_opa9`, obstacle 0 at the target of
  net 7): the pin stands on the edge of the blocked body, which a foreign
  instance at the face of its port would block. An obstacle that holds
  two pins and a pin in two obstacles are a `ValueError` that names the
  case, the pins and the obstacles.
- The extraction of a layout gives every shape with its layer and its
  top-level instance (`ExtractedBenchmark.polygon_layers`,
  `polygon_owners`), and the obstacle map is built from one extraction
  where it took three with heater layers. On `benes_32x32_flat` with
  tiles (1,728 jobs, 31,296 shapes of 1,056 owners) the map takes 1.3 s
  where it took 2.2 s, and the endpoint states and opened cells of all
  jobs, which now ask the rule, 2.1 s where they took 1.2 s.
