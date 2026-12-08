- `build_realization_router` is removed. The verifier and the realization
  built a whole kernel router, with an obstacle map of the size of the
  grid, to call one method that reads nothing of it (review finding
  `B4-12`). The method `realize_centerline_polygon_with_terminal_tangents`
  is a static method of the kernel's router class now;
  `realization_router()` returns that class. `RealizationGeometry` and
  `RealizedRouteGeometry` lose `allow_45_degree_turns` and
  `bend_radius_cells`, which only fed the router that was built.
