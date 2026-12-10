- The logic harness compares the arrivals of the drawn layout
  (`realized.group_not_matched`, `realized.outputs_not_matched`) on the
  length of the centre line each polygon is drawn from, the meander's
  points included, to 0.001 um. It took the area of the polygon by the
  route width before, to 0.5 um, and that measure is off by up to a
  micrometre on a net with a meander of 10 mm (issue 148). No pinned
  finding moves.
