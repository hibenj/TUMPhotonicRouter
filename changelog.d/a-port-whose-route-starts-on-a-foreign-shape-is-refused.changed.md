- A run with a port at which every realised route of its net lies on a
  shape of a foreign instance ends before the search (issue 187, step 2)
  and names every such port of the circuit in one line: `error: No route
  for <net>: port <instance,port> at (x, y) um blocked by instance
  <name>. The piece its route starts with lies on a shape of it on layer
  (1, 0) by 0.125 um2. Nothing was searched.` (or `blocked by a shape the
  top cell draws`, `Its fan-out stub lies on ...`, and `None of N nets
  was searched.` with more than one net), exit code 3. Foreign is an
  instance that is neither end of the net, and a shape the top cell
  draws. On `main` such a run goes through the shape and ends with the
  verifier's `waveguide_obstacle_overlap` and exit code 1; nothing that
  routes on `main` without that error is refused. `BlockedPortError` is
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
    its state. The hand-off measures the shapes of pre-placed tiles,
    which the verifier does not measure.
- Nothing else of a run changes. The cells a net opens at its ports are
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
- The verifier and the hand-off read the owner of a shape from one rule
  (`gds/instance_shapes.py`). A shape below a child that is placed at an
  angle that is no multiple of 90 degrees is transformed once, where the
  verifier transformed it in two steps and had it 1 dbu beside where the
  layout has it.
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
  before the search.
