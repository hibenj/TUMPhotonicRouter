- Eleven modules of the package are named after what they hold and no
  longer after the move of the router into Rust (issue 52):
  `crossings/route_rust_crossing_components.py` is
  `crossing_components.py`, `crossings/route_rust_crossing_plan.py` is
  `crossing_plan_record.py`, `crossings/route_rust_crossing_verification.py`
  is `crossing_verification.py`, `gds/route_rust_debug_artifacts.py` is
  `debug_artifacts.py`, `plm/route_rust_meanders.py` is
  `meander_planning.py`, `records/route_rust_geometry.py` is
  `grid_geometry.py`, `records/route_rust_obstacle_config.py` is
  `obstacle_config.py`, `records/route_rust_realization.py` is
  `polygon_realization.py`, `records/route_rust_records.py` is
  `route_records.py`, `records/route_rust_types.py` is `route_types.py`,
  `verify/route_rust_endpoint_correction.py` is `endpoint_correction.py`.
  Five test files follow. An import of an old module path fails.
