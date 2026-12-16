- A net whose two ports face each other with a sideways offset that two
  bends cannot make now says so. Two bends move a route sideways by twice
  the bend radius or more (6 cells, 12 um with the defaults); below that
  the route has to go around the line between the ports, and in a chip
  without room beside them the search finds nothing. The run ended with
  `No route found` and the grid states only; it now adds one line that
  names the two ports, their distance, the offset, the smallest offset
  two bends make and `--chip-add-x-um` or `--chip-add-y-um` as the way to
  give room. The exit code stays 3.
- A failed endpoint correction no longer speaks of meanders in a run that
  asked for no matching ("no axis-aligned centerline segment is suitable
  for meander insertion"): it says that no straight piece of the route can
  take up the offset between the grid and the port, names the net's two
  ports, how far the route on the grid passes beside each and, for two
  ports that face each other, their distance and sideways offset. Such a
  run still ends as a defect (exit code 70): two facing ports whose
  offset is exactly twice the bend radius in cells get a route of two
  bends back to back that the correction does not join to ports off the
  grid (issue 213).
