- Where a mirrored placement without an anchor stands is written down and
  held by a test (issue 248): the router mirrors left to right at `x = -left`
  of the component's box, then turns, then moves, which is not where
  `gf.read.from_yaml` puts the same placement. The convention is kept; the
  user guide (section 7.2) and the docstring of `layout_from_schematic` say
  it and how a placement of gdsfactory is said to the router. No placement
  moved.
