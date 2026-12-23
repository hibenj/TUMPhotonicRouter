- A run with a port at which every realised route of its net lies on a
  shape of a foreign instance ends before the search (issue 187, step 2)
  and names every such port of the circuit in one line: `error: No route
  for <net>: port <instance,port> at (x, y) um blocked by instance
  <name>. The piece its route starts with lies on a shape of it on layer
  (1, 0) by 0.125 um2. Nothing was searched.` (or `blocked by a shape the
  top cell draws`, `Its fan-out stub lies on ...`, and `None of N nets
  was searched.` with more than one net), exit code 3. Foreign is an
  instance that is neither end of the net, and a shape the top cell
  draws (a GDS circuit carries those as the instance
  `shapes_of_the_top_cell`, which the message then names; only a layout
  handed to `route_nets_rust` draws in its top cell). On `main` such a
  run goes through the shape and ends with the verifier's
  `waveguide_obstacle_overlap` and exit code 1, or ends before its
  verifier without the port named (exit code 70 `reached realization
  without a corrected centerline`; `No route found` on the grid of
  1 um, with a crossing net 6 um ahead under `--configuration guided`,
  and for a routed GDS given back as a circuit). Nothing that routes on
  `main` without the verifier's error is refused. `BlockedPortError` is
  a `NoRouteError`, which moved to `routing.no_route`.
  - Asked about are the fan-out stub of the port and the start of the
    route: the line of the port for one straight move of the search, one
    cell. A realised route need not lie on that line (an offset bump may
    begin at the port, a crossing on the first run has the stretch to it
    realised by itself, a bend may follow at once), but it begins at the
    port along its heading and has no bend tighter than the bend radius,
    so it lies within a margin of the line that grows from 0 at the port
    to 0.359 um after one cell at the default grid of 2 um and radius of
    6 um (`most_a_start_leaves_its_line_um`). The area counted is what
    lies under the route wherever it runs within that margin: a
    waveguide across the line counts with all of it, a shape 0.05 um
    into the side of a straight route does not.
  - The area is the verifier's: a boolean of regions in database units
    over all foreign shapes of a layer, converted to um2 and compared
    with 0.01 um2 by `gds/obstacle_overlap.py`, which the verifier uses
    for its own finding. A sliver 0.02 um long across the start of a
    route 0.5 um wide (0.0100 um2) blocks no port, one of 0.021 um does.
  - The start is asked about as far as the margin is bounded, below the
    bend radius less half a route width along the line: 1.5 um of 2 um
    at `--bend-radius-um 2` on the grid of 2 um. Nothing is asked with a
    bend radius of at most half a route width, at a port without an
    orientation and at a port that does not face along the heading of
    its state.
  - The start is asked about no further than the other end of the net,
    where that lies ahead within it: a target port 0.5 to 1.5 um ahead
    of the source port, with a foreign waveguide 0.4 um behind it, ends
    as `No route found`, as on `main`, and not as a blocked port.
  - The two instances of a net block none of its ports, wherever their
    shapes lie. The verifier lets a route lie on them at their port
    only: a net whose route has to cross its own other instance is
    searched and ends with the verifier's error, as on `main`.
- Nothing else of a search changes. The cells a net opens at its ports are
  the same as before, for every net, mode and configuration, and no port
  is refused for a distance: a route closer to a foreign shape than
  `waveguide_clearance_um` is routed and warned of by the verifier
  (`waveguide_foreign_distance`), as on `main`, whether the placement
  forces the distance (end components side by side 2 um apart: twelve
  ports of one circuit, twelve warnings at 1.500 um) or the search chose
  it (`cascade_8_compact`, `cascade_12_compact`, `cascade_16_compact` at
  a clearance of 3.0 um: 2.524, 4.952 and 2.524 um with 1, 0 and 5
  warnings). The written GDS of a run that is not refused is the one of
  `main`.
- A correction of the verifier that can move a result: the verifier and
  the hand-off read the owner of a shape from one rule
  (`gds/instance_shapes.py`), which transforms a shape by the placement
  of its top-level instance and the placements below it together and
  rounds it to the database unit once. That is the shape
  `Component.get_polygons` gives. The verifier transformed in two steps
  and rounded twice, and had a shape up to 1 dbu beside it where the
  top-level instance and a placement below it are both at an angle that
  is no multiple of 90 degrees (with one of them at a multiple of 90
  degrees only at a corner that falls on half a database unit in the
  cell of the instance). A 30-degree child below an instance at 0 or 90
  degrees and pre-placed tiles (an instance at 0 degrees with a child
  at 45 degrees) are the same as before. A foreign instance at 315
  degrees whose cell holds a rectangle at 30 degrees, beside a route at
  a clearance of 3 um: 3.000 um and no warning on `main`, 2.999 um and
  one `waveguide_foreign_distance` warning now. None of the 50 public
  benchmark circuits and none of the 62 generated circuits of the pin
  has a top-level instance at an angle that is no multiple of 90
  degrees.
- The threshold of an overlap is one constant
  (`gds/obstacle_overlap.py`): `VerificationChecks.min_obstacle_overlap_area_um2`
  is a property and no longer a field. `BlockedPortError` can be pickled
  and copied.
- The logic harness holds what was asked at the ports against every
  routed net: the fan-out stub of each port lies in the polygons of its
  net, and the polygons cover of every slice of the start of the route
  what a route that passes it covers, to 0.005 um2
  (`realized.judged_piece_outside_route`; what was asked comes with the
  stage `realized`). A net without a polygon is held against it as well,
  and an end at which nothing was asked is counted by the note
  `realized.start_not_asked`. The finding of a run that ended with a net
  without a route keeps the whole line of the error, with every blocked
  port.
- Open of issue 187 after this step (`docs/ARCHITECTURE.md` 2.8): the
  router can route closer to a foreign shape than the clearance where it
  had a choice, and a rule on the cells of the obstacle map cannot
  repair that without closing legal turns (the map blocks cells out to
  the clearance rounded outward to whole cells; ten circuits with a
  foreign waveguide across the row ahead of a port, 3.093 to 4.493 um
  from the first bend at a clearance of 3 um and 1.093 to 2.493 um at
  1 um, route without a warning and ended as `No route found` under such
  a rule); a distance the placement forces stays a warning, by the
  decision of 2026-12-22 recorded on issue 187; a routed result gets the
  warning where the line of a port lies off the centre of its row of
  cells and the clearance is a multiple of the cell (3.900 um at a
  clearance of 4 um); a corridor between two foreign waveguides ends as
  `No route found` on the grid of 2 um; a shape on the start of a route
  that a route can turn away from within the margin is not refused
  before the search; a foreign waveguide across the line of a port 2.05
  to 4.75 um ahead of it, beyond the one straight move that is asked
  about, ends as plain `No route found` (ten circuits, on `main` as
  here); nothing is asked at a port that does not face along the
  heading of its state; a net whose route has to cross its own other
  instance is not refused before the search.
