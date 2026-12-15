- The written GDS holds the centre line of every routed net as a `PATH`
  on a layer of its own, (201, 0) (`routing_layers.CENTERLINE_LAYER`,
  `records/centerline_paths.py`; decision 0018): the points are the
  record's line on the grid of the file in whole database units, the
  width is the route width, the ends are flush, property 0 is the net's
  name and property 1 the number of the piece from 0. A line of more than
  4000 points is written as several paths that each begin with the last
  point of the one before. The length of a path is the length the net
  books. `--centerline-paths false` (`OutputOptions.write_centerline_paths`)
  writes the file without the layer; the route layer is the same either
  way. A circuit read from a GDS gets the paths in its own file with the
  routes; a circuit that draws on (201, 0) itself is refused with the
  layer and the flag named. Measured on `cascade_16_folded`: 177 nets in
  233 paths, the file 44 % larger (5.7 to 8.3 MB). No stage reads the
  paths yet.
