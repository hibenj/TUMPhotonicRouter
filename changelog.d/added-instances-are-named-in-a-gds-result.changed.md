- The routed result of a circuit read from a GDS (the file with the routes
  added) now holds, for every instance the router added (a crossing
  component; with pre-placed grids a tile, a bend or a straight piece),
  its name as property 0 of the instance and the records of its cell as
  meta info (`kfactory:ports:<n>` and the cell's other `kfactory:`
  entries), as the layouts the router writes itself do. The cells and
  instances of the file itself are unchanged. The check of the circuit
  in the written file reads these to find the crossings. A run stopped
  by `debug_stop_after_route_index` does not make that check and says so
  in its log.
