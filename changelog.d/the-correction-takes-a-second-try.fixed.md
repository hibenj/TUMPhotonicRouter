- Two ports that face each other with a sideways offset of twice the bend
  radius in cells (6 cells with the defaults; 12 um and 13 um in the
  cases measured) are routed. The search joins them with two turns back to back, and the
  endpoint correction found no straight run between the turns to take up
  the offset between the grid and the ports: the run ended as a defect
  (exit code 70). The kernel now takes a second try for a route whose
  correction found no straight piece, and only for such a route: it
  lengthens and shortens the straight pieces inside the turns and puts a
  straight piece between two turns, both ends of the net solved
  together, and moves every bend as it is. A route with a kink and a
  port more than two cells from its end of the route get no second try.
  Its line is taken only when it ends on the ports, bends nowhere more
  sharply than the route, does not cross itself, stays in the chip and
  is free; at a port its last step lies along the port's heading or is
  the first chord of a bend that starts along it (1.0 degree off the
  heading for a turn of the default radius). It then passes the photonic
  verification and the check of the written file like any route; the
  verification checks contact with the ports, overlap, distance,
  self-crossing and the chip, and no radius and no heading, which the
  kernel alone guards. Each correction the flow takes from the second
  try is counted as the fallback `endpoint.pieces_inside_turns` and
  named in the log. Of 55
  cases (two straights 25 to 100 um apart, 0 to 25 um beside each other)
  the 11 that ended as a defect are routed and the other 44 end as before
  (issue 213).
- Still not joined: a route whose pieces would have to get shorter than
  they are, for example two quarter turns back to back between ports
  25 um apart and 11.8 um beside each other. The run ends as a defect as
  before; its message now also says why the second try gave no line.
- The kernel has an error of its own for a correction that finds no
  straight piece ("no straight piece of the route can take up the offset
  between the grid and the port") in place of the one of the meander
  search, and the Python flow no longer rewrites the kernel's text.
