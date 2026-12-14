- The pre-placed crossing tiles of an X array are snapped to the grid the
  routing session builds (issue 154). `_router_grid_origin` took the box of
  the whole layout minus the security margin; the obstacle map takes the
  box of the obstacle layers and the ports, plus `chip_add_x_um` and
  `chip_add_y_um`. The two differed when the layout held a shape on a layer
  that is no obstacle (a frame of a circuit read from a GDS) and when a
  chip margin was added (`benes_4x4_flat --chip-add-x-um 1.3
  --chip-add-y-um 0.7`: 0.7 um off the cell boundaries in x and y). Both
  now come from `static_obstacle_builder.grid_spec_of_component`. For the
  13 public benchmarks that place such tiles the origin is the one it was,
  so no routed result moves.
