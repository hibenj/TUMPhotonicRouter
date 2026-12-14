- A route that touches a shape of a foreign component by more than
  0.01 um2 is reported, also close to a port, and the run ends `ok=no`
  (issue 179: a route drawn through a waveguide 2 um in front of a port
  ended `ok=yes`). The verifier accepted every overlap with a component
  inside a box around a route's two ports, whichever component it was,
  and every overlap of at most 2 um2. Inside the box only the shapes of
  the port's own component are accepted now, and anything else a route
  covers of a component is an error of the code
  `waveguide_obstacle_overlap` when it is more than 0.01 um2 per layer;
  the report names the component touched (`obstacle_instances`) next to
  the layer, the area and the place. The verifier measures overlap, not
  distance: a route that passes a foreign waveguide at 0.2 um without
  touching it still ends `ok=yes`, and the router does not yet route
  around a waveguide that stands close in front of a port. What changes
  for a circuit that passed before: metal over a component counts as
  that component's only when it is drawn in the component's cell. A
  strip drawn in the top cell of a GDS, or in another instance, that
  lies over a component and reaches past its port, where the route
  leaves, was accepted and is an error now ("overlaps obstacle layer (47, 0) on
  instance shapes_of_the_top_cell"). The same holds for a route that
  clipped a foreign component by a fraction of a square micron. The 23
  public circuits measured for this in their default configuration
  (2,761 nets, `main` at b4511b92, 2026-12-14) need no such overlap and
  verify as before.
  One public circuit shows it: `permutation_synthetic` with guided
  crossings and with tiles ended `ok=yes` and ends `ok=no` now, because
  its routes cut 1.2 um2 off back corners of the target bars (under the
  old threshold). The routes are the same; issue 187 holds the cause.
