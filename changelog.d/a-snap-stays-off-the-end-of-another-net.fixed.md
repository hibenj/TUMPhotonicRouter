- Two nets into two ports of one component that are closer together than
  a grid cell (the inputs of an `mmi2x2`, 1.25 um apart) ended with
  "Negotiated repair did not converge" when the port at the other end of
  one of them lay up to two cells beside its own: the hand-off moved that
  net's end onto, or past, the cell in which the other net ends. A moved
  end now stays off the ends of the other nets, and the other end of the
  net is moved instead. No pinned benchmark changes (issue 243).
