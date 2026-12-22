- A net keeps `waveguide_clearance_um` to the shapes of foreign
  instances at its ports (issue 187, step 2). The lane of a port, the
  cell a route starts in, the cells of an endpoint bump and the fan-out
  stub of a port used to be opened whatever lay there, which took the
  clearance away near a port. Foreign is an instance that is neither end
  of the net, and a shape the top cell draws. Two rules:
  - The piece of a route that every route of the net contains (from the
    port straight ahead on the line of the port for one straight move
    of the search, one cell; or the fan-out stub and one cell beyond)
    is measured against the shapes in um with the measure the verifier
    uses on the realised route (`gds/foreign_distance.py`). The length
    is read from the code that realises a route: the search leaves a
    port with a straight move, and the realisation puts that move on
    the line of the port, also where the route's state lies in the
    next row of cells (two ports of an MMI in one row). A run with a
    port whose piece lies on a
    foreign shape, or passes a shape of a foreign instance closer than
    `waveguide_clearance_um`, ends before the search and names every
    such port of the circuit in one line: `error: No route for <net>:
    port <instance,port> at (x, y) um blocked by instance <name>. The
    piece its route starts with lies on a shape of it on layer (1, 0) by
    0.125 um2.` or `... passes a shape of it at 1.750 um, below
    waveguide_clearance_um=3.` (or `blocked by a shape the top cell
    draws`), exit code 3, where the run used to go through the shape and
    fail its verification with exit code 1, or pass with a warning.
    `BlockedPortError` is a `NoRouteError`. A port is refused only for
    a piece that every route of the net contains and the verifier would
    report, in both obstacle modes and whatever the grid is: two
    components side by side at a pitch of 4 um route at a clearance of
    3 um, where the cells the map blocks around a shape (two cells of
    2 um) cover the neighbour's port. What a route passes beyond that
    piece is left to the search and to the verifier. Nothing is asked
    at a net whose two ports face each other in one row of cells
    without lying on one line: its straight route is realised with an
    offset bump that begins at a port, so no stretch is known before
    the search. The hand-off measures the shapes of pre-placed tiles,
    which the verifier does not measure.
  - Of the other cells opened at a port (its lane, the cells of an
    endpoint bump, the cells around a fan-out stub), those the obstacle
    map blocks for a foreign shape stay closed: with bounding boxes the
    box of a shape widened by `waveguide_clearance_um`, with
    `--obstacle-mode rasterized_polygons` the cells under a shape. The
    row straight ahead of a port is judged by the shapes instead, cell
    by cell along the line of the port, on which the route is realised,
    so that a port the first rule leaves free has a way out. Not at a
    net with a bump: its line is not known. The cells blocked around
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
  these is a `ValueError` that names it. On `benes_32x32_flat` with tiles
  (1,728 jobs, 31,296 shapes of 1,056 owners) the map takes 1.7 s where
  it took 2.4 s, the footprints of the ports 0.8 s where they took 1.1 s,
  and the endpoint states and opened cells of all jobs, which now ask the
  two rules, 1.5 s where they took 1.3 s; on `benes_16x16_flat` with
  tiles 0.68, 0.22 and 0.53 s where they took 0.85, 0.22 and 0.50 s.
- The logic harness holds the first rule against every routed net: the
  piece taken for certain at each port must lie in the polygons of its
  net, to 0.005 um2 (`realized.certain_piece_outside_route`; the pieces
  come with the stage `realized`). One case the rule does not cover by
  its derivation and the check would name: a crossing component on the
  first straight run of a route whose port lies off its row of cells,
  where the stretch between port and crossing gets a bump from the port
  on.
- Left for step 3 of issue 187, when the verifier's warning becomes an
  error (`docs/ARCHITECTURE.md` 2.8): a routed result still gets a
  `waveguide_foreign_distance` warning where the line of a port lies
  off the centre of its row of cells and the clearance is a multiple
  of the cell (3.900 um at a clearance of 4 um, as before this change);
  a start that is legal by a bend right after the first move ends as
  `No route found` where the map rounds the clearance up (a foreign
  waveguide 2.9 um beside the line of a port at 3 um; it used to route
  with a warning at 2.9 um); a corridor between two foreign waveguides
  ends as `No route found` on the grid of 2 um, as before.
- The logic check of the obstacle map compares the owner of every shape
  with the layout, read a second way (per instance the shapes below it,
  and the shapes of the top cell, by layer, box and number), so a wrong
  owner is an error `obstacle_map.shape_owners_differ` also where the
  parts still add up to the map. The finding of a run that ended with a
  net without a route keeps the whole line of the error, with every
  blocked port.
