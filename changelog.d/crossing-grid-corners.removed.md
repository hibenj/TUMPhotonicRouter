- The setting `crossing_grid.corners` and its variable
  `PHOTONIC_ROUTER_CROSSING_GRID_CORNERS` are removed. The tile builder
  always pre-wires both corners of a moving lane, which was the default;
  nothing chose `auto` or `router`.
