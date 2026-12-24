# Configuration reference

<!-- GENERATED FILE. Do not edit by hand. Regenerate with
     `.venv/bin/python scripts/generate_config_reference.py`
     and verify with `--check` (also asserted by
     `tests/test_config_reference.py`). -->

Every knob the router takes, generated from the dataclasses themselves by
`scripts/generate_config_reference.py`. Two trees configure a run and nothing
else does:

* `RoutingConfig` (`python/photonic_router/config.py`) -- the router's own
  settings. Its `router` subtree mirrors Rust `RouterConfig`
  (`src/config.rs`) field for field and default for default, and is what
  `RouterConfig.to_rust` hands to `rust_backend.PyPhotonicRouter`.
* `FlowOptions` (`python/photonic_router/flow_options.py`) -- the flow-level
  choices: which benchmark, which stages run, which artifacts are written.
  It is the second argument of `photonic_router.flow.route_benchmark`. Its
  `electrical.electrical_config` field is a third dataclass,
  `ElectricalRoutingConfig` (`python/photonic_router/electrical/types.py`), 37 fields deep
  and given its own section below rather than appearing inline.

Precedence, lowest to highest (`python/photonic_router/config_loading.py`,
`python/photonic_router/cli.py::main`): the dataclass defaults below, then the
benchmark's `[config]` table (`benchmarks/<name>.toml`), then the command line's
`--set <group>.<field>=<value>`, for example
`--set router.negotiation.budget_first=500000`. The table and `--set` name a
setting by its path, the path column below, and read its value by the rules of
`python/photonic_router/setting_values.py`: a switch takes `true` or `false`, a
list its items between commas, and `none` unsets a setting that may be unset. A
value that does not fit its setting ends the run before it routes. No environment
variable sets a setting, and a run prints every setting that differs from its
default. The command-line column names the flag `photonic_router.run_arguments::flow_options_of`
fills a field of `FlowOptions` from; a field with no flag is set in Python only.
A field of the `router` subtree with an empty description is documented by its
Rust twin's doc comment in `src/config.rs`, which these dataclasses mirror.
`ElectricalRoutingConfig` is no part of `RoutingConfig` and has no paths, so its
section below has a command-line column only, like `FlowOptions`.
See `docs/ARCHITECTURE.md` for how the trees reach the stages.
The switches a run is traced and debugged with are the last part of this
document, apart from the settings.

Totals: 71 `RoutingConfig` fields, 57 `FlowOptions` fields (45 with a command-line flag), 37 `ElectricalRoutingConfig` fields (7 with a command-line flag), 165 in total.

## `RoutingConfig` -- the router's settings

### `RoutingConfig` -- `RoutingConfig`

The top-level Python-side configuration tree, threaded explicitly from `route_benchmark` down to `RouteNetsRustSession` (whose `.router` field is `RouterConfig`, the Rust-boundary configuration).

| field | type | default | path | description |
| --- | --- | --- | --- | --- |
| `write_gds_on_photonic_verification_failure` | `bool` | `False` | `write_gds_on_photonic_verification_failure` | Write the GDS of a run although its photonic verification failed (`python/photonic_router/flow_verification.py`). |

### `router` -- `RouterConfig`

Mirrors Rust `RouterConfig`: the top-level configuration tree passed explicitly into `rust_backend.PyPhotonicRouter`.

No fields of its own.

### `router.negotiation` -- `NegotiationConfig`

Mirrors Rust `NegotiationConfig`.

| field | type | default | path | description |
| --- | --- | --- | --- | --- |
| `budget_first` | `int` | `2000000` | `router.negotiation.budget_first` | the iteration cap of a fresh net's first attempt in the two-step sequence (first attempt, then one retry at `budget_first_retry`). Since 2026-11-09 the first attempt runs at the retry budget right away and this cap decides whether a failed first attempt still gets the retry: only when every search of the attempt stayed within it. Routes are identical to the two-step sequence. |
| `budget_first_retry` | `int` | `10000000` | `router.negotiation.budget_first_retry` | expansion budget of a fresh net's merged first attempt and of its retry. |
| `budget_retry` | `int` | `30000000` | `router.negotiation.budget_retry` | expansion budget of every attempt of a net that has already failed a round; the last round is unbounded. |
| `crossing_free_unplanned` | `bool` | `True` | `router.negotiation.crossing_free_unplanned` | -- |
| `disable_braid_repair` | `bool` | `False` | `router.negotiation.disable_braid_repair` | -- |
| `disable_source_column_widening` | `bool` | `False` | `router.negotiation.disable_source_column_widening` | Ablation switch: in the post-rip-up guided search (the mixed case: the probe reported legal and illegal partners) price only the legal partners the probe named, without the source-column widening. |
| `disable_post_ripup_guidance` | `bool` | `False` | `router.negotiation.disable_post_ripup_guidance` | Ablation switch: run the post-rip-up search unguided even when the probe reported legal partners. |
| `disable_simple_route_probe` | `bool` | `False` | `router.negotiation.disable_simple_route_probe` | Ablation switch: skip the engine's straight/L/Z probe before the A* search. |
| `history_on_first_attempt` | `bool` | `False` | `router.negotiation.history_on_first_attempt` | Ablation switch: weight the history cost on every attempt, not only after a net has failed once. |

### `router.search` -- `SearchOverrides`

Mirrors Rust `SearchOverrides`. `None` means "no override" for every field, not any particular value.

| field | type | default | path | description |
| --- | --- | --- | --- | --- |
| `astar_timeout_ms` | `int \| None` | `None` | `router.search.astar_timeout_ms` | -- |
| `max_dense_states` | `int \| None` | `None` | `router.search.max_dense_states` | -- |
| `long_straight_congestion_weight` | `float \| None` | `None` | `router.search.long_straight_congestion_weight` | -- |
| `engine` | `str` | `'astar'` | `router.search.engine` | which Rust `NetSearch` engine routes a single net -- `"astar"` (default) or `"grid-dijkstra"`. Unlike the three above this one is never "unset"; the Rust binding rejects any other value. |

### `crossing_plan` -- `CrossingPlanConfig`

The prices of a crossing in the search (`python/photonic_router/crossings/crossing_plan_record.py`). A field that is unset keeps the default named with it.

| field | type | default | path | description |
| --- | --- | --- | --- | --- |
| `collision_crossing_search_loss_um` | `float \| None` | `None` | `crossing_plan.collision_crossing_search_loss_um` | Finite and not negative. Unset: 200.0 (`DEFAULT_COLLISION_CROSSING_SEARCH_LOSS_UM`). |
| `planned_crossing_search_loss_um` | `float \| None` | `None` | `crossing_plan.planned_crossing_search_loss_um` | Finite and not negative. Unset: 0.0 (`DEFAULT_PLANNED_CROSSING_SEARCH_LOSS_UM`). |

### `crossing_grid` -- `CrossingGridConfig`

The geometry of the pre-placed crossing grids (`python/photonic_router/crossings/preplaced_crossing_grids.py`, `crossing_grid_geometry_from_config` and `place_column_grid`). A length that is unset keeps the default of `CrossingGridGeometry`, named with it.

| field | type | default | path | description |
| --- | --- | --- | --- | --- |
| `band_margin_um` | `float \| None` | `None` | `crossing_grid.band_margin_um` | Unset: 50.0. |
| `bend_radius_um` | `float \| None` | `None` | `crossing_grid.bend_radius_um` | Unset: 5.0. |
| `column_lead_um` | `float \| None` | `None` | `crossing_grid.column_lead_um` | Unset: 14.0. |
| `column_pitch_um` | `float \| None` | `None` | `crossing_grid.column_pitch_um` | Unset: 16.0. |
| `corner_margin_um` | `float \| None` | `None` | `crossing_grid.corner_margin_um` | Unset: 14.0. |
| `router_layers` | `frozenset[int]` | `frozenset()` | `crossing_grid.router_layers` | The layers the standard router routes in place of a tile structure; empty by default. |
| `trace_column_grid` | `bool` | `False` | `crossing_grid.trace_column_grid` | Print the placement of the column grid. |

### `fanout` -- `FanoutAccessConfig`

How the ports of a dense fan-out are reached (`python/photonic_router/routing/`).

| field | type | default | path | description |
| --- | --- | --- | --- | --- |
| `dense_fanout_instances` | `frozenset[str] \| None` | `None` | `fanout.dense_fanout_instances` | Instance names. Unset means no override. The pre-placed crossing-grid stage computes this set and the flow folds it into the configuration of the routing stage (see `python/photonic_router/crossings/preplaced_crossing_grids.py`'s `_derive_crossing_tiles`). |
| `dense_fanout_min_ports` | `int \| None` | `None` | `fanout.dense_fanout_min_ports` | At least 2. Unset: 3. |
| `fanout_access_mode` | `str \| None` | `None` | `fanout.fanout_access_mode` | Set, it wins over the fan-out access mode of the session's options; unset, that one is used. Aliases are resolved where it is read. |
| `fanout_stub_bend_degrees` | `str \| None` | `None` | `fanout.fanout_stub_bend_degrees` | One of the words of `fanout_stub_bend_steps`. Unset: `"90"`. |
| `fanout_stub_forward_cells` | `int \| None` | `None` | `fanout.fanout_stub_forward_cells` | Not negative. Unset: `max(3, bend_radius_cells + 3)`. |
| `fanout_stub_x_offset_cells` | `int \| None` | `None` | `fanout.fanout_stub_x_offset_cells` | Not negative. Unset: 1. |
| `stub_port_lane_half_width_cells` | `int \| None` | `None` | `fanout.stub_port_lane_half_width_cells` | Not negative. Unset: 0. |
| `stub_port_lane_length_cells` | `int \| None` | `None` | `fanout.stub_port_lane_length_cells` | Not negative. Unset: 0. |

### `search` -- `SearchTuning`

The tuning of the single-net search that the package sets (`python/photonic_router/routing/`).

| field | type | default | path | description |
| --- | --- | --- | --- | --- |
| `min_bend_weight` | `float` | `12.0` | `search.min_bend_weight` | -- |
| `heap_tie_breaker` | `str \| None` | `None` | `search.heap_tie_breaker` | `"smaller_g"` or `"larger_g"`. Unset: the tie breaker of the session's options. |
| `long_straight_exempt_dense_fanout` | `bool \| None` | `None` | `search.long_straight_exempt_dense_fanout` | Unset, the flow sets it to True when the pre-placed crossing grids are enabled; where it is read, only True counts. |
| `routing_window_max_expansions` | `int \| None` | `None` | `search.routing_window_max_expansions` | Not negative. Unset: the kernel's default, which since 2026-11-05 is 0, the first window only. The paper's ladder is 3 (with the fallback below switched on); the ablation variant `paper_ladder` sets both. |
| `routing_window_fallback_full_grid` | `bool \| None` | `None` | `search.routing_window_fallback_full_grid` | Unset: the kernel's default, off since 2026-11-05. On restores the paper's full-grid fallback after the ladder. |

## `FlowOptions` -- the flow-level choices

### `FlowOptions` -- `FlowOptions`

Every flow-level choice, grouped by consuming stage.

No fields of its own.

### `loading` -- `LoadingOptions`

Stage 1, `load_benchmark`: which circuit the flow routes.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `benchmark_name` | `str` | `'benes_16x16'` | -- | the circuit's name: outputs and reports are named after it |
| `circuit_file` | `Path \| None` | `None` | -- | the Python file, the GDS or the placement file the circuit is read from, when it was given by its path; None reads the module `benchmarks.<benchmark_name>` |

### `layout` -- `LayoutOptions`

Waveguide geometry the layout and every routing stage must agree on. Read by the optical stage's primitive library, and `bend_radius_um` also by the pre-placed crossing grid stage's static-fan-out probe, which has to see the routing run's own geometry.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `allow_45_degree_turns` | `bool` | `True` | `--allow-45-degree-turns` | -- |
| `bend_radius_um` | `float` | `5.0` | `--bend-radius-um` | -- |

### `obstacles` -- `ObstacleOptions`

The static optical obstacle map (`map_config`). `include_heater_obstacles` decides whether the heater/metal layers are obstacles at all, so the optical stage, the verification stage and the pre-placed grid probe all read it from here.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `static_obstacle_config` | `StaticObstacleMapConfig \| None` | `None` | -- | a whole map configuration, for a caller that builds its own; it then stands in place of the fields below. None, the default and what the command line gives, has the flow build the map from them. |
| `obstacle_mode` | `str` | `'bounding_boxes'` | `--obstacle-mode` | -- |
| `clear_port_open_cells_from_static` | `bool` | `False` | `--clear-port-open-cells-from-static` | -- |
| `grid_size_um` | `float` | `2.0` | `--grid-size-um` | -- |
| `waveguide_clearance_um` | `float \| None` | `None` | `--obstacle-clearance-um` | -- |
| `heater_clearance_um` | `float \| None` | `10.0` | `--heater-clearance-um` | -- |
| `obstacle_clearance_um` | `float \| None` | `None` | -- | an older name of `waveguide_clearance_um`, taken when the options are built: its value goes into that field where that field is None, and this one reads None afterwards. The clearance is in one field. |
| `chip_add_x_um` | `float` | `0.0` | `--chip-add-x-um` | -- |
| `chip_add_y_um` | `float` | `0.0` | `--chip-add-y-um` | -- |
| `include_heater_obstacles` | `bool` | `True` | `--include-heater-obstacles` | -- |

### `preplaced_grids` -- `PreplacedCrossingGridOptions`

The tile router: the pre-placed crossing grid stage (stage 2b). `standard_router_crossings` is `enable_crossings` of the standard router for this design: what the run uses when the design is not band-layered and the flow routes it with the standard router instead (`flow.STANDARD_ROUTER_FALLBACK`).

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `preplaced_crossing_grids` | `bool` | `False` | `--preplaced-crossing-grids` | -- |
| `standard_router_crossings` | `bool` | `True` | -- | -- |

### `optical` -- `OpticalStageOptions`

`build_optical_routing_stage_config`: the optical routing stage.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `enable_crossings` | `bool \| None` | `None` | `--crossings` | None is the default of the run: crossings are allowed, unless the pre-placed grids resolve every crossing already (`FlowOptions.crossings_enabled`) |
| `crossing_mode` | `str` | `'discover'` | `--crossing-mode` | -- |
| `crossing_half_size_cells` | `int` | `0` | -- | -- |
| `fanout_access_mode` | `str \| None` | `'static-stubs'` | `--fanout-access-mode` | -- |
| `proactive_congestion_weight` | `float` | `0.0` | `--proactive-congestion-weight` | -- |
| `proactive_congestion_radius_cells` | `int` | `0` | `--proactive-congestion-radius-cells` | -- |
| `use_indexed_heap` | `bool` | `False` | `--use-indexed-heap` | -- |
| `enable_simple_routes` | `bool` | `True` | `--enable-simple-routes` | -- |
| `primitive_ordering` | `str` | `'library'` | `--primitive-ordering` | -- |
| `heuristic_mode` | `str` | `'heading_aware'` | `--heuristic-mode` | -- |
| `net_order` | `str \| None` | `None` | `--net-order` | -- |
| `detour_pass_factor` | `float` | `0.0` | `--detour-pass-factor` | > 0 runs the detour pass after routing with this factor; 0 (default) off |
| `heap_tie_breaker` | `str` | `'smaller_g'` | `--heap-tie-breaker` | -- |
| `max_iterations` | `int` | `5000000` | `--max-iterations` | -- |
| `routing_window_scale` | `float \| None` | `0.05` | `--routing-window-scale` | -- |
| `ripup_reroute_config` | `RipupRerouteConfig \| None` | `None` | `--ripup-reroute`, `--ripup-history-weight`, `--ripup-history-increment` | -- |

### `verification` -- `VerificationOptions`

`verify_and_attach_photonic_reports`: the post-route verification stage. Deliberately empty: the stage always runs, and its three inputs come from elsewhere - `obstacles.include_heater_obstacles`, `debug.debug_stop_after_route_index` and `RoutingConfig.write_gds_on_photonic_verification_failure`. The group is named so the boundary is visible in the option tree.

No fields of its own.

### `path_length` -- `PathLengthMatchingOptions`

`attach_and_report_path_length_matching` and the optical stage's path-length requirements.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `enable_path_length_matching` | `bool` | `False` | `--path-length-matching` | -- |
| `path_length_match_outputs` | `bool` | `False` | `--path-length-match-outputs` | -- |
| `path_length_declared_unmatched_groups` | `tuple[str, ...]` | `()` | `--path-length-declared-unmatched-groups` | node names of groups the design leaves unmatched on purpose (decision 11, 2026-11-05): a residual there is reported (SUMMARY plm_over_tolerance), a residual in any other group fails the run; default none (strict) |
| `path_length_output_scope` | `str` | `'all'` | `--path-length-output-scope` | which outputs `--path-length-match-outputs` aligns with each other: ``all`` (every output to the latest) or ``depth`` (only outputs of the same depth) |
| `path_length_meander_height_um` | `float` | `80.0` | `--path-length-meander-height-um` | -- |
| `path_length_claim_rounds` | `int` | `3` | `--path-length-claim-rounds` | how many rounds a matching that fails for lack of room may rip up and route again the nets of its claim (the net without room for a comb, the nets that hold the room beside it, the other nets into the same node), 0 to 3; 0 makes no round |

### `electrical` -- `ElectricalOptions`

`run_electrical_routing_step`: the heater-metal routing stage.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `enable_electrical_routing` | `bool` | `False` | `--electrical-routing` | -- |
| `electrical_config` | `ElectricalRoutingConfig \| None` | `None` | `--electrical-pad-side`, `--electrical-grid-pitch-um`, `--electrical-obstacle-clearance-um`, `--electrical-wire-width-um`, `--electrical-bus-width-um`, `--electrical-terminal-contact-width-um`, `--electrical-pad-pitch-um` | -- |

### `output` -- `OutputOptions`

`write_or_show_routed_layout`: where the routed layout goes, and what it holds beside the routes. `show_routed` and `show_unrouted` are the legacy aliases `resolve_legacy_display_options` folds into `show_klayout`.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `show_klayout` | `bool` | `False` | `--show-klayout` | -- |
| `directory` | `Path` | `PosixPath('build')` | `--output-dir` | the directory the run writes into, relative to where it runs unless it is absolute: the routed GDS, the folders of the reports (verification, crossings) and of the debug artefacts (routes, static_obstacles, electrical). It is made when it is not there. A string given here is turned into a path when the options are built. |
| `write_centerline_paths` | `bool` | `True` | `--centerline-paths` | write each net's centre line on the grid of the file as a path on the layer `routing_layers.CENTERLINE_LAYER` (201/0), beside its polygon; the length of a path is the length the net books |
| `show_routed` | `bool \| None` | `None` | -- | -- |
| `show_unrouted` | `bool \| None` | `None` | -- | -- |

### `stats` -- `StatsOptions`

The optional legacy stats collector filled in place by the stages.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `collect_route_stats` | `bool` | `False` | -- | -- |
| `stats` | `RoutingFlowStats \| None` | `None` | -- | -- |

## `ElectricalRoutingConfig` -- the heater-metal routing stage's parameters

Reached through `FlowOptions.electrical.electrical_config` (`python/photonic_router/electrical/types.py`), and from there passed to every stage of the electrical pipeline by `route_electrical_heaters` (`docs/ARCHITECTURE.md`, "the heater-metal pipeline as stages"). `run_arguments.py::flow_options_of` builds one `ElectricalRoutingConfig(...)` from seven `--electrical-*` flags; every other field is set in Python only.

### `ElectricalRoutingConfig` -- `ElectricalRoutingConfig`

Configuration for the first electrical common-bus routing milestone. ``pad_side`` is the only user-facing side choice. The common bus is placed on the opposite side and later escapes back to the pad side.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `pad_side` | `Side` | `'top'` | `--electrical-pad-side` | The side of the die the individual bondpad row sits on. The common bus is placed on the opposite side (`bus_side`, a derived property) and escapes back to this side. |
| `wire_width_um` | `float` | `20.0` | `--electrical-wire-width-um` | Width of one individual pad wire's realized metal. |
| `bondpad_width_um` | `float` | `80.0` | -- | Width (x) of one individual bondpad. |
| `common_bus_bondpad_width_um` | `float` | `400.0` | -- | Width (x) of the common bus's own bondpad. |
| `common_bus_bondpad_length_um` | `float` | `400.0` | -- | Length (y) of the common bus's own bondpad. |
| `bondpad_length_um` | `float` | `300.0` | -- | Length (y) of one individual bondpad. |
| `bondpad_spacing_um` | `float` | `50.0` | -- | Gap left between adjacent individual bondpads. |
| `pad_pitch_um` | `float` | `130.0` | `--electrical-pad-pitch-um` | Center-to-center spacing of the individual pad slot grid; must be at least `bondpad_width_um + bondpad_spacing_um`. |
| `pad_offset_um` | `float` | `40.0` | -- | Extra clearance added around the pad row when sizing the die and the bus. |
| `pad_access_depth_um` | `float` | `20.0` | -- | Depth of the straight access stub routed into a pad from its slot. |
| `pad_origin_x_um` | `float \| None` | `None` | -- | Fixed x origin of the pad slot grid. `None` (default) lets `pad_slots` compute an origin from the routed topology instead. The automatic origin places the pad row over the bundles; a forced origin far from every bundle's exit side is outside the river-routing design and is served only partially by the per-wire fallback. |
| `pad_empty_slots_between_assignments` | `int` | `0` | -- | Minimum number of unused pad slots left between two assigned slots. |
| `pad_extra_slots_left` | `int` | `0` | -- | Extra unassigned pad slots reserved to the left of the first assignment. |
| `pad_extra_slots_right` | `int` | `0` | -- | Extra unassigned pad slots reserved to the right of the last assignment. |
| `common_bus_pad_position` | `Literal['left', 'right']` | `'right'` | -- | Which end of the pad row the common bus's own bondpad slot is placed at. |
| `routing_grid_pitch_um` | `float` | `10.0` | `--electrical-grid-pitch-um` | Cell size of the electrical routing grid (`GridSpec.grid_size_um`). |
| `metal_layer` | `Layer` | `(125, 0)` | -- | GDS layer the realized wire, bus and contact metal is drawn on. |
| `pad_marker_layer` | `Layer \| None` | `(150, 0)` | -- | GDS layer the pad marker rectangles are drawn on, or `None` to skip drawing them. |
| `heater_layers` | `tuple[Layer, ...]` | `((47, 0),)` | -- | Layers read back from the layout when rendering the metal snapshot debug SVG. |
| `metal_obstacle_layers` | `tuple[Layer, ...]` | `((47, 0), (45, 0), (49, 0), (125, 0), (44, 0), (43, 0))` | -- | Layers the obstacle extractor treats as pre-existing metal/heater obstacles. |
| `obstacle_clearance_um` | `float` | `10.0` | `--electrical-obstacle-clearance-um` | Clearance kept between routed metal and every other obstacle. Must be positive: metal that touches an obstacle is a short, and the verifier rejects touching. |
| `terminal_open_radius_um` | `float` | `15.0` | -- | Radius of the disk of grid cells opened around a terminal so a route may originate or land there. |
| `terminal_contact_width_um` | `float` | `10.0` | `--electrical-terminal-contact-width-um` | Minimum width of the rectangle where a wire contacts a terminal port. |
| `layout_margin_um` | `float` | `80.0` | -- | Margin added around the heaters' bounding box when sizing the electrical die. |
| `bus_offset_um` | `float` | `60.0` | -- | Gap between the heaters' bounding box and the near edge of the common bus stripe. |
| `bus_width_um` | `float` | `400.0` | `--electrical-bus-width-um` | Width of the common bus stripe and its realized metal. |
| `bus_x_margin_um` | `float` | `80.0` | -- | Extra horizontal margin the common bus stripe and pad-slot grid keep past the heaters' bounding box. |
| `common_bus_routing_strategy` | `Literal['greedy_tree', 'local_trunk_then_greedy']` | `'local_trunk_then_greedy'` | -- | Which `common_bus_router` construction runs first: `local_trunk_then_greedy` (column trunks) or the plain `greedy_tree` BFS. |
| `common_bus_terminal_selection` | `Literal['path_cost', 'median_x_biased', 'local_pair_median_x_biased']` | `'local_pair_median_x_biased'` | -- | Rule choosing, per heater, which of its two terminals joins the common bus: `path_cost`, `median_x_biased`, or `local_pair_median_x_biased` (default). |
| `common_bus_median_bias_weight` | `float` | `1.0` | -- | Weight of the median-x bias term in `common_bus_terminal_selection`'s scoring. |
| `common_bus_local_pair_y_tolerance_um` | `float` | `30.0` | -- | Maximum y difference for two terminals to be treated as a local same-row pair. |
| `common_bus_local_pair_max_gap_um` | `float` | `800.0` | -- | Maximum x gap for two terminals to be treated as a local same-row pair. |
| `individual_route_spacing_um` | `float` | `10.0` | -- | Minimum spacing kept between two individual pad wires' realized metal (added to `wire_width_um` for the river-routing track pitch). Default equals `obstacle_clearance_um`, the clearance the verifier enforces between nets; the requirements allow 5 um between wires, so a 30 um track pitch lets eight lanes fit in 240 um. |
| `heater_component_patterns` | `tuple[str, ...]` | `('straight_heater_metal*',)` | -- | `fnmatch` patterns a placed instance's component name must match to be treated as a heater. |
| `heater_instance_prefixes` | `tuple[str, ...]` | `('heater',)` | -- | Instance-name prefixes that mark a placed instance as a heater. |
| `obstacle_mode` | `Literal['bounding_boxes', 'rasterized_polygons']` | `'bounding_boxes'` | -- | How the electrical obstacle map rasterizes geometry: `bounding_boxes` (default) or `rasterized_polygons`. |
| `clearance_metric` | `Literal['manhattan', 'chebyshev']` | `'chebyshev'` | -- | Distance metric (`manhattan` or `chebyshev`, default) the obstacle map uses for clearance inflation. |

`validate()` requires every width, length, pitch and depth field positive (`wire_width_um`, `bondpad_width_um`, `bondpad_length_um`, `common_bus_bondpad_width_um`, `common_bus_bondpad_length_um`, `pad_pitch_um` itself at least `bondpad_width_um + bondpad_spacing_um`, `pad_access_depth_um`, `routing_grid_pitch_um`, `terminal_contact_width_um`, `bus_width_um`); `obstacle_clearance_um` positive as well (metal that touches an obstacle is a short; the verifier rejects touching); every other offset, margin, clearance, slot count and spacing field non-negative (`bondpad_spacing_um`, `pad_offset_um`, `pad_empty_slots_between_assignments`, `pad_extra_slots_left`, `pad_extra_slots_right`, `terminal_open_radius_um`, `layout_margin_um`, `bus_offset_um`, `common_bus_median_bias_weight`, `common_bus_local_pair_y_tolerance_um`, `common_bus_local_pair_max_gap_um`, `individual_route_spacing_um`); and each of `pad_side`, `common_bus_pad_position`, `common_bus_routing_strategy`, `common_bus_terminal_selection`, `obstacle_mode` and `clearance_metric` one of its listed `Literal` choices.

## Diagnostics -- the switches a run is traced and debugged with

The 45 fields of these groups are for finding a fault: most print a trace, write a file beside the result or draw a picture and change no route. Some change the result of a run: `debug_route_first_instance` and `debug_route_first_nets` change the order of the nets, `debug_execution_limit` and `debug_stop_after_route_index` stop a run early, `crossing_mismatch_fatal` and `verify_stages` end it on a finding. All are off by default. They are set like the settings above and are listed apart from them. Two switches of this kind are fields of a group of settings and stay there: `crossing_grid.trace_column_grid` and `write_gds_on_photonic_verification_failure`.

### `router.diagnostics` -- `KernelDiagnostics`

Mirrors Rust `KernelDiagnostics`. Every field is off/unset by default, except `trace_crossing_candidate_max` (120, matching the kernel's own fallback).

| field | type | default | path | description |
| --- | --- | --- | --- | --- |
| `native_progress` | `bool` | `False` | `router.diagnostics.native_progress` | -- |
| `native_repair_diag` | `bool` | `False` | `router.diagnostics.native_repair_diag` | -- |
| `search_failure_diag` | `bool` | `False` | `router.diagnostics.search_failure_diag` | -- |
| `search_failure_map` | `tuple[int, ...] \| None` | `None` | `router.diagnostics.search_failure_map` | -- |
| `chain_diag` | `bool` | `False` | `router.diagnostics.chain_diag` | -- |
| `hot_loop_timing` | `bool` | `False` | `router.diagnostics.hot_loop_timing` | -- |
| `window_reachability_diag` | `bool` | `False` | `router.diagnostics.window_reachability_diag` | -- |
| `move_diag` | `bool` | `False` | `router.diagnostics.move_diag` | -- |
| `move_diag_cell` | `tuple[int, int] \| None` | `None` | `router.diagnostics.move_diag_cell` | -- |
| `pop_diag_below_y` | `int \| None` | `None` | `router.diagnostics.pop_diag_below_y` | -- |
| `probe_cells` | `tuple[tuple[int, int], ...]` | `()` | `router.diagnostics.probe_cells` | -- |
| `trace_crossing` | `bool` | `False` | `router.diagnostics.trace_crossing` | -- |
| `trace_crossing_net` | `int \| None` | `None` | `router.diagnostics.trace_crossing_net` | -- |
| `trace_crossing_candidates` | `bool` | `False` | `router.diagnostics.trace_crossing_candidates` | -- |
| `trace_crossing_candidate_max` | `int` | `120` | `router.diagnostics.trace_crossing_candidate_max` | -- |
| `trace_crossing_level1` | `bool` | `False` | `router.diagnostics.trace_crossing_level1` | -- |
| `trace_crossing_pending` | `bool` | `False` | `router.diagnostics.trace_crossing_pending` | -- |
| `trace_crossing_pending_threshold` | `int \| None` | `None` | `router.diagnostics.trace_crossing_pending_threshold` | -- |
| `trace_crossing_perp_reject_threshold` | `int \| None` | `None` | `router.diagnostics.trace_crossing_perp_reject_threshold` | -- |
| `trace_partner_net` | `int \| None` | `None` | `router.diagnostics.trace_partner_net` | -- |
| `trace_plain_route_net` | `int \| None` | `None` | `router.diagnostics.trace_plain_route_net` | -- |
| `trace_endpoint_bump_nets` | `tuple[str, ...] \| str \| None` | `None` | `router.diagnostics.trace_endpoint_bump_nets` | `None` (no trace), `config.ALL_NETS` ("*", every net), or a tuple of net-id strings -- see `NetNameTrace` above. |
| `trace_endpoint_correction_net` | `int \| None` | `None` | `router.diagnostics.trace_endpoint_correction_net` | -- |
| `crossing_mismatch_dump` | `bool` | `False` | `router.diagnostics.crossing_mismatch_dump` | -- |
| `crossing_mismatch_dump_net` | `int \| None` | `None` | `router.diagnostics.crossing_mismatch_dump_net` | -- |
| `crossing_mismatch_fatal` | `bool` | `False` | `router.diagnostics.crossing_mismatch_fatal` | -- |
| `analysis_crossing_partner_counters` | `bool` | `False` | `router.diagnostics.analysis_crossing_partner_counters` | -- |

### `diagnostics` -- `FlowDiagnostics`

The diagnostics of the package (`python/photonic_router/routing/` and `python/photonic_router/verify/endpoint_correction.py`).

| field | type | default | path | description |
| --- | --- | --- | --- | --- |
| `debug_execution_limit` | `int \| None` | `None` | `diagnostics.debug_execution_limit` | At least 1. |
| `debug_route_first_instance` | `str` | `''` | `diagnostics.debug_route_first_instance` | -- |
| `debug_route_first_nets` | `tuple[int, ...]` | `()` | `diagnostics.debug_route_first_nets` | Net ids, in the order given; empty by default. |
| `trace_endpoint_correction_nets` | `frozenset[str]` | `frozenset()` | `diagnostics.trace_endpoint_correction_nets` | Net names; empty by default. |
| `trace_fanout_stubs` | `bool` | `False` | `diagnostics.trace_fanout_stubs` | -- |
| `trace_grid` | `bool` | `False` | `diagnostics.trace_grid` | -- |
| `trace_runway_instance` | `str \| None` | `None` | `diagnostics.trace_runway_instance` | The name of the instance whose runways are traced. |
| `trace_terminal_bump_distance_checks` | `frozenset[str]` | `frozenset()` | `diagnostics.trace_terminal_bump_distance_checks` | Net names, `"*"` for every net; empty by default. |

### `debug` -- `DebugArtifactOptions`

Debug artifacts and verbosity: SVGs, timings, per-net prints. `show_debug_svgs` and `show_static_obstacles_svg` are the legacy aliases `resolve_legacy_display_options` folds into `debug_svgs`.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `debug_svgs` | `DebugSvgSelector` | `False` | `--debug-svgs` | -- |
| `show_debug_svgs` | `DebugSvgSelector \| None` | `None` | -- | -- |
| `show_static_obstacles_svg` | `bool \| None` | `None` | -- | -- |
| `open_debug_svgs` | `bool` | `False` | `--open-debug-svgs` | also open the written obstacle, route and electrical SVGs in the browser; without it they are only written |
| `debug_timing` | `bool` | `False` | `--debug-timing` | -- |
| `debug_stop_after_route_index` | `int \| None` | `None` | `--debug-stop-after-route` | -- |
| `debug_meanders` | `bool` | `False` | `--debug-meanders` | -- |
| `verbose_routes` | `bool` | `False` | `--verbose-routes` | -- |
| `collect_attempt_diagnostics` | `bool` | `False` | `--attempt-diagnostics` | -- |
| `verify_stages` | `bool` | `False` | `--verify-stages` | check what every stage hands on (`logic_checks.stages.verify_stages`); an error ends the run |
