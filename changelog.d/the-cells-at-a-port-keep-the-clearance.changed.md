- A net no longer starts through a foreign shape at its port, and the
  cells it opens beside the way out of a port keep
  `waveguide_clearance_um` (issue 187, step 2). The lane of a port, the
  cell a route starts in, the cells of an endpoint bump and the fan-out
  stub of a port used to be opened whatever lay there. Foreign is an
  instance that is neither end of the net, and a shape the top cell
  draws. Three priorities, in this order: a circuit that routed without
  a warning ends the same; no result gets a distance warning it did not
  have; a net is refused before the search only where every route of it
  would be refused after it. Two rules:
  - A run with a port at which every realised route of its net lies on
    a foreign shape ends before the search and names every such port of
    the circuit in one line: `error: No route for <net>: port
    <instance,port> at (x, y) um blocked by instance <name>. The piece
    its route starts with lies on a shape of it on layer (1, 0) by
    0.125 um2. Nothing was searched.` (or `blocked by a shape the top
    cell draws`, `Its fan-out stub lies on ...`, and `None of N nets
    was searched.` with more than one net), exit code 3, where the run
    used to go through the shape and fail its verification with exit
    code 1. `BlockedPortError` is a `NoRouteError`. Asked about are the
    fan-out stub of the port and the start of the route: the line of
    the port for one straight move of the search, one cell. A realised
    route need not lie on that line (an offset bump may begin at the
    port, a crossing on the first run has the stretch to it realised by
    itself, a bend may follow at once), but it begins at the port along
    its heading and has no bend tighter than the bend radius, so it
    lies within a margin of the line that grows from 0 at the port to
    0.359 um after one cell at the default grid of 2 um and radius of
    6 um (`most_a_start_leaves_its_line_um`). The area counted is what
    lies under the route wherever it runs within that margin, against
    the 0.01 um2 the verifier allows: a waveguide across the line
    counts with all of it, a shape 0.05 um into the side of a straight
    route does not. Nothing is asked at a port that does not face along
    the heading of its state. The hand-off measures the shapes of
    pre-placed tiles, which the verifier does not measure.
  - A distance below `waveguide_clearance_um` refuses no port, and the
    straight approach to a port stays open as before: the cells of its
    state, the row ahead of it as far as the lane reaches, the cells on
    the line of the port. Where a placement puts end components side by
    side so that the way into a port passes the neighbour at 1.5 um, the
    net routes and the verifier warns (`waveguide_foreign_distance`), as
    before this change. Of the cells that are a choice (the lane beside
    the line of the port, the cells of an endpoint bump, the cells
    around a fan-out stub), those the obstacle map blocks for a foreign
    shape stay closed: with bounding boxes the box of a shape widened by
    `waveguide_clearance_um`, with `--obstacle-mode rasterized_polygons`
    the cells under a shape. No cell is closed at a net whose two ports
    face each other in one row of cells without lying on one line: its
    straight route is realised with an offset bump, and where that
    finds room is not known before the search. The cells blocked around
    the net's own two instances stay open.
  A heater or metal shape counts with its shape alone: the band the map
  keeps beside a heater (`heater_clearance_um`) refuses no port and
  closes no cell of a lane, as before this change; a clearance of its
  own at heaters is issue 217. The rasterised mode keeps two defects of
  its map that the second rule does not repair (issue 252): a shape
  narrower than a cell may have no cell, and with a heater shape in the
  layout the kernel gets the bands beside the heaters alone; the first
  rule holds there too. `cascade_8_compact`, `cascade_12_compact` and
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
  where it took three with heater layers. `extract_benchmark(layers=...)`
  takes a layer as (layer, datatype), as the name of a layer of the
  active PDK or as a layer index, as before, and a layer that is none of
  these is a `ValueError` that names it. On `benes_16x16_flat` with
  tiles (four runs each, alternating, load average 2 to 3 of 16 cores,
  the sums `--debug-timing true` prints): the map takes 0.64 s where it
  took 0.77 to 0.80 s, the footprints of the ports 0.21 s as before, and
  the endpoint states and opened cells of all jobs, which now ask the
  two rules, 0.51 to 0.53 s where they took 0.45 to 0.46 s.
- The logic harness holds the first rule against every routed net: the
  fan-out stub of each port lies in the polygons of its net, and the
  polygons cover of every slice of the start of the route what a route
  that passes it covers, to 0.005 um2
  (`realized.judged_piece_outside_route`; what was asked at the ports
  comes with the stage `realized`). A net without a polygon is held
  against it as well.
- Left for step 3 of issue 187, when the verifier's warning becomes an
  error (`docs/ARCHITECTURE.md` 2.8): the straight approach to a port
  keeps no clearance, so a foreign shape closer than the clearance
  beside the line of a port gets a `waveguide_foreign_distance` warning
  as before this change, at the port and in the row ahead of it (2.500
  um at a clearance of 3 um for a waveguide 18 um ahead of a port), and
  step 3 has to tell the distance a placement forces from one a route
  could avoid; a routed result still gets the warning where the line of
  a port lies off the centre of its row of cells and the clearance is a
  multiple of the cell (3.900 um at a clearance of 4 um, as before); a
  corridor between two foreign waveguides ends as `No route found` on
  the grid of 2 um, as before; a shape on the start of a route that a
  route can turn away from within the margin is not refused before the
  search.
- The logic check of the obstacle map compares the owner of every shape
  with the layout, read a second way (per instance the shapes below it,
  and the shapes of the top cell, by layer, box and number), so a wrong
  owner is an error `obstacle_map.shape_owners_differ` also where the
  parts still add up to the map. The finding of a run that ended with a
  net without a route keeps the whole line of the error, with every
  blocked port.
