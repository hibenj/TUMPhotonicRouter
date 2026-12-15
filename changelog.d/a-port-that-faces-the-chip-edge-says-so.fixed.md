- A net that finds no route because one of its ports faces the chip edge
  says so (issue 180). The chip is the box of the components with no
  margin, and a port that looks at an edge needs the bend radius and two
  cells of the grid in front of it (10 um with the defaults; measured:
  fails below, routes from there on). The `No route found` message now
  names the port, the edge, the room there is and the room needed, and the
  switch that adds it (`--chip-add-x-um` or `--chip-add-y-um`), and the run
  ends with exit code 1 and no traceback. The default chip has no margin as
  before, and no routed result moves.
