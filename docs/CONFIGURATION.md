# Configuration reference

<!-- GENERATED FILE. Do not edit by hand. Regenerate with
     `.venv/bin/python scripts/generate_config_reference.py`
     and verify with `--check` (also asserted by
     `tests/test_config_reference.py`). -->

Every knob the router takes, generated from the dataclasses themselves by
`scripts/generate_config_reference.py`. Two trees configure a run and nothing
else does:

* `RoutingConfig` (`python/photonic_router/config.py`) -- the router's own
  settings, one typed field per former `PHOTONIC_ROUTER_*` environment
  variable. Its `router` subtree mirrors Rust `RouterConfig`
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
benchmark's `[config]` table (`benchmarks/<name>.toml`), then the process environment,
then the command line. Every setting of `RoutingConfig` with a number, a switch or
a text as its value can also be set by its path in this document:
`--set <group>.<field>=<value>`, for example
`--set router.negotiation.budget_first=500000`; it wins over the table and the
environment, and a run prints every setting that differs from its default.
The environment column names the overlay variable that
reaches a field (`python/photonic_router/env_overlay.py`'s `ENV_OVERLAY`); the
command-line column names the flag `photonic_router.cli::_flow_options` fills a
field from. A field with no variable and no flag is set programmatically only.
A field of the `router` subtree with an empty description is documented by its
Rust twin's doc comment in `src/config.rs`, which these dataclasses mirror.
`ElectricalRoutingConfig` has no `PHOTONIC_ROUTER_*` overlay of its own, so its
section below has a command-line column only, like `FlowOptions`.
See `docs/ARCHITECTURE.md` for how the trees reach the stages.

Totals: 78 `RoutingConfig` fields (78 with an overlay variable), 50 `FlowOptions` fields (41 with a command-line flag), 37 `ElectricalRoutingConfig` fields (7 with a command-line flag), 165 in total.

## `RoutingConfig` -- the router's settings

### `RoutingConfig` -- `RoutingConfig`

The top-level Python-side configuration tree. Every `PHOTONIC_ROUTER_*` variable read by the Python modules of this package (outside `env_overlay.py` itself) is a typed field somewhere under this tree, threaded explicitly from `route_benchmark` down to `RouteNetsRustSession` (whose `.router` field is `RouterConfig`, the Rust-boundary configuration).

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `write_gds_on_photonic_verification_failure` | `bool` | `False` | `PHOTONIC_ROUTER_WRITE_GDS_ON_PHOTONIC_VERIFICATION_FAILURE` | `PHOTONIC_ROUTER_WRITE_GDS_ON_PHOTONIC_VERIFICATION_FAILURE` (`python/photonic_router/flow_verification.py`): `.strip().lower() in {"1", "true", "yes", "on"}`, default False. |

### `router` -- `RouterConfig`

Mirrors Rust `RouterConfig`: the top-level configuration tree passed explicitly into `rust_backend.PyPhotonicRouter`, replacing every `PHOTONIC_ROUTER_*` variable the kernel used to read directly.

No fields of its own.

### `router.negotiation` -- `NegotiationConfig`

Mirrors Rust `NegotiationConfig`.

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `budget_first` | `int` | `2000000` | `PHOTONIC_ROUTER_NEGOTIATED_BUDGET_FIRST` | `PHOTONIC_ROUTER_NEGOTIATED_BUDGET_FIRST`: the iteration cap of a fresh net's first attempt in the two-step sequence (first attempt, then one retry at `budget_first_retry`). Since 2026-11-09 the first attempt runs at the retry budget right away and this cap decides whether a failed first attempt still gets the retry: only when every search of the attempt stayed within it. Routes are identical to the two-step sequence. |
| `budget_first_retry` | `int` | `10000000` | `PHOTONIC_ROUTER_NEGOTIATED_BUDGET_FIRST_RETRY` | `PHOTONIC_ROUTER_NEGOTIATED_BUDGET_FIRST_RETRY`: expansion budget of a fresh net's merged first attempt and of its retry. |
| `budget_retry` | `int` | `30000000` | `PHOTONIC_ROUTER_NEGOTIATED_BUDGET_RETRY` | `PHOTONIC_ROUTER_NEGOTIATED_BUDGET_RETRY`: expansion budget of every attempt of a net that has already failed a round; the last round is unbounded. |
| `braid_escalation` | `bool` | `False` | `PHOTONIC_ROUTER_NEGOTIATED_BRAID_ESCALATION` | -- |
| `crossing_free_unplanned` | `bool` | `True` | `PHOTONIC_ROUTER_NEGOTIATED_CROSSING_FREE_UNPLANNED` | -- |
| `disable_braid_repair` | `bool` | `False` | `PHOTONIC_ROUTER_DISABLE_BRAID_REPAIR` | -- |
| `disable_source_column_widening` | `bool` | `False` | `PHOTONIC_ROUTER_NEGOTIATED_DISABLE_SOURCE_COLUMN_WIDENING` | `PHOTONIC_ROUTER_NEGOTIATED_DISABLE_SOURCE_COLUMN_WIDENING`: presence. Ablation switch: in the post-rip-up guided search (the mixed case: the probe reported legal and illegal partners) price only the legal partners the probe named, without the source-column widening. |
| `disable_post_ripup_guidance` | `bool` | `False` | `PHOTONIC_ROUTER_NEGOTIATED_DISABLE_POST_RIPUP_GUIDANCE` | `PHOTONIC_ROUTER_NEGOTIATED_DISABLE_POST_RIPUP_GUIDANCE`: presence. Ablation switch: run the post-rip-up search unguided even when the probe reported legal partners. |
| `disable_simple_route_probe` | `bool` | `False` | `PHOTONIC_ROUTER_NEGOTIATED_DISABLE_SIMPLE_ROUTE_PROBE` | `PHOTONIC_ROUTER_NEGOTIATED_DISABLE_SIMPLE_ROUTE_PROBE`: presence. Ablation switch: skip the engine's straight/L/Z probe before the A* search. |
| `history_on_first_attempt` | `bool` | `False` | `PHOTONIC_ROUTER_NEGOTIATED_HISTORY_ON_FIRST_ATTEMPT` | `PHOTONIC_ROUTER_NEGOTIATED_HISTORY_ON_FIRST_ATTEMPT`: presence. Ablation switch: weight the history cost on every attempt, not only after a net has failed once. |

### `router.search` -- `SearchOverrides`

Mirrors Rust `SearchOverrides`. `None` means "no override" for every field, not any particular value.

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `astar_timeout_ms` | `int \| None` | `None` | `PHOTONIC_ROUTER_ASTAR_TIMEOUT_MS`, `PHOTONIC_ROUTER_ASTAR_TIMEOUT_S` | -- |
| `max_dense_states` | `int \| None` | `None` | `PHOTONIC_ROUTER_MAX_DENSE_STATES` | -- |
| `long_straight_congestion_weight` | `float \| None` | `None` | `PHOTONIC_ROUTER_LONG_STRAIGHT_CONGESTION_WEIGHT` | -- |
| `engine` | `str` | `'astar'` | `PHOTONIC_ROUTER_SEARCH_ENGINE` | `PHOTONIC_ROUTER_SEARCH_ENGINE`: which Rust `NetSearch` engine routes a single net -- `"astar"` (default) or `"grid-dijkstra"`. Unlike the three above this one is never "unset"; the Rust binding rejects any other value. |

### `router.crossing` -- `CrossingEngineConfig`

Mirrors Rust `CrossingEngineConfig`.

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `disable_rust_crossing_validation` | `bool` | `False` | `PHOTONIC_ROUTER_DISABLE_RUST_CROSSING_VALIDATION` | -- |

### `router.diagnostics` -- `KernelDiagnostics`

Mirrors Rust `KernelDiagnostics`. Every field is off/unset by default, except `trace_crossing_candidate_max` (120, matching the kernel's own fallback).

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `native_progress` | `bool` | `False` | `PHOTONIC_ROUTER_NATIVE_PROGRESS` | -- |
| `native_repair_diag` | `bool` | `False` | `PHOTONIC_ROUTER_NATIVE_REPAIR_DIAG` | -- |
| `search_failure_diag` | `bool` | `False` | `PHOTONIC_ROUTER_SEARCH_FAILURE_DIAG` | -- |
| `search_failure_map` | `tuple[int, ...] \| None` | `None` | `PHOTONIC_ROUTER_SEARCH_FAILURE_MAP` | -- |
| `chain_diag` | `bool` | `False` | `PHOTONIC_ROUTER_CHAIN_DIAG` | -- |
| `hot_loop_timing` | `bool` | `False` | `PHOTONIC_ROUTER_HOT_LOOP_TIMING` | -- |
| `window_reachability_diag` | `bool` | `False` | `PHOTONIC_ROUTER_WINDOW_REACHABILITY_DIAG` | -- |
| `move_diag` | `bool` | `False` | `PHOTONIC_ROUTER_MOVE_DIAG` | -- |
| `move_diag_cell` | `tuple[int, int] \| None` | `None` | `PHOTONIC_ROUTER_MOVE_DIAG` | -- |
| `pop_diag_below_y` | `int \| None` | `None` | `PHOTONIC_ROUTER_POP_DIAG_BELOW_Y` | -- |
| `probe_cells` | `tuple[tuple[int, int], ...]` | `()` | `PHOTONIC_ROUTER_PROBE_CELLS` | -- |
| `trace_crossing` | `bool` | `False` | `PHOTONIC_ROUTER_TRACE_CROSSING` | -- |
| `trace_crossing_net` | `int \| None` | `None` | `PHOTONIC_ROUTER_TRACE_CROSSING_NET` | -- |
| `trace_crossing_candidates` | `bool` | `False` | `PHOTONIC_ROUTER_TRACE_CROSSING_CANDIDATES` | -- |
| `trace_crossing_candidate_max` | `int` | `120` | `PHOTONIC_ROUTER_TRACE_CROSSING_CANDIDATE_MAX` | -- |
| `trace_crossing_level1` | `bool` | `False` | `PHOTONIC_ROUTER_TRACE_CROSSING_LEVEL1` | -- |
| `trace_crossing_pending` | `bool` | `False` | `PHOTONIC_ROUTER_TRACE_CROSSING_PENDING` | -- |
| `trace_crossing_pending_threshold` | `int \| None` | `None` | `PHOTONIC_ROUTER_TRACE_CROSSING_PENDING_THRESHOLD` | -- |
| `trace_crossing_perp_reject_threshold` | `int \| None` | `None` | `PHOTONIC_ROUTER_TRACE_CROSSING_PERP_REJECT_THRESHOLD` | -- |
| `trace_partner_net` | `int \| None` | `None` | `PHOTONIC_ROUTER_TRACE_PARTNER_NET` | -- |
| `trace_plain_route_net` | `int \| None` | `None` | `PHOTONIC_ROUTER_TRACE_PLAIN_ROUTE_NET` | -- |
| `trace_endpoint_bump_nets` | `tuple[str, ...] \| str \| None` | `None` | `PHOTONIC_ROUTER_TRACE_ENDPOINT_BUMP_NETS` | `None` (no trace), `config.ALL_NETS` ("*", every net), or a tuple of net-id strings -- see `NetNameTrace` above. |
| `trace_endpoint_correction_net` | `int \| None` | `None` | `PHOTONIC_ROUTER_TRACE_ENDPOINT_CORRECTION_NET` | -- |
| `crossing_mismatch_dump` | `bool` | `False` | `PHOTONIC_ROUTER_CROSSING_MISMATCH_DUMP` | -- |
| `crossing_mismatch_dump_net` | `int \| None` | `None` | `PHOTONIC_ROUTER_CROSSING_MISMATCH_DUMP` | -- |
| `crossing_mismatch_fatal` | `bool` | `False` | `PHOTONIC_ROUTER_CROSSING_MISMATCH_FATAL` | -- |
| `analysis_crossing_partner_counters` | `bool` | `False` | `PHOTONIC_ROUTER_ANALYSIS_CROSSING_PARTNER_COUNTERS` | -- |

### `crossing_plan` -- `CrossingPlanConfig`

Mirrors the env reads of `python/photonic_router/crossings/crossing_plan_record.py`. Every field is `None` when unset, in which case the site keeps its own literal default (named below).

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `collision_crossing_search_loss_um` | `float \| None` | `None` | `PHOTONIC_ROUTER_COLLISION_CROSSING_SEARCH_LOSS_UM` | `PHOTONIC_ROUTER_COLLISION_CROSSING_SEARCH_LOSS_UM`: float, finite and non-negative. `None` = unset (site default `DEFAULT_COLLISION_CROSSING_SEARCH_LOSS_UM` = 200.0). |
| `planned_crossing_search_loss_um` | `float \| None` | `None` | `PHOTONIC_ROUTER_PLANNED_CROSSING_SEARCH_LOSS_UM` | `PHOTONIC_ROUTER_PLANNED_CROSSING_SEARCH_LOSS_UM`: float, finite and non-negative. `None` = unset (site default `DEFAULT_PLANNED_CROSSING_SEARCH_LOSS_UM` = 0.0). |
| `planned_crossing_budget` | `bool \| None` | `None` | `PHOTONIC_ROUTER_PLANNED_CROSSING_BUDGET` | `PHOTONIC_ROUTER_PLANNED_CROSSING_BUDGET`: `"0"` -> False, `"1"` -> True, anything else raises. `None` = unset (site default `DEFAULT_SINGLE_DISCOUNTED_CROSSING_PER_PAIR` = False). |

### `crossing_grid` -- `CrossingGridConfig`

Mirrors the env reads of `python/photonic_router/crossings/preplaced_crossing_grids.py`'s `crossing_grid_geometry_from_config`/`place_column_grid` and `python/photonic_router/crossings/crossing_structures.py`'s `select_layer_structure`. Every float/string field is `None` when unset, in which case the site's own (`CrossingGridGeometry` or literal) default applies.

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `band_margin_um` | `float \| None` | `None` | `PHOTONIC_ROUTER_CROSSING_GRID_BAND_MARGIN_UM` | `PHOTONIC_ROUTER_CROSSING_GRID_BAND_MARGIN_UM` (default 50.0). |
| `bend_radius_um` | `float \| None` | `None` | `PHOTONIC_ROUTER_CROSSING_GRID_BEND_RADIUS_UM` | `PHOTONIC_ROUTER_CROSSING_GRID_BEND_RADIUS_UM` (default 5.0). |
| `column_lead_um` | `float \| None` | `None` | `PHOTONIC_ROUTER_CROSSING_GRID_COLUMN_LEAD_UM` | `PHOTONIC_ROUTER_CROSSING_GRID_COLUMN_LEAD_UM` (default 14.0). |
| `column_pitch_um` | `float \| None` | `None` | `PHOTONIC_ROUTER_CROSSING_GRID_COLUMN_PITCH_UM` | `PHOTONIC_ROUTER_CROSSING_GRID_COLUMN_PITCH_UM` (default 16.0). |
| `corner_margin_um` | `float \| None` | `None` | `PHOTONIC_ROUTER_CROSSING_GRID_CORNER_MARGIN_UM` | `PHOTONIC_ROUTER_CROSSING_GRID_CORNER_MARGIN_UM` (default 14.0). |
| `corners` | `str \| None` | `None` | `PHOTONIC_ROUTER_CROSSING_GRID_CORNERS` | `PHOTONIC_ROUTER_CROSSING_GRID_CORNERS`: string (site default "always"); a blank value is also "unset". |
| `router_layers` | `frozenset[int]` | `frozenset()` | `PHOTONIC_ROUTER_CROSSING_GRID_ROUTER_LAYERS` | `PHOTONIC_ROUTER_CROSSING_GRID_ROUTER_LAYERS`: comma-separated ints (non-digit tokens dropped); default empty. |
| `trace_column_grid` | `bool` | `False` | `PHOTONIC_ROUTER_TRACE_COLUMN_GRID` | `PHOTONIC_ROUTER_TRACE_COLUMN_GRID`: truthy string. |

### `fanout` -- `FanoutAccessConfig`

Mirrors the fan-out-related env reads of `python/photonic_router/routing/`.

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `dense_fanout_instances` | `frozenset[str] \| None` | `None` | `PHOTONIC_ROUTER_DENSE_FANOUT_INSTANCES` | `PHOTONIC_ROUTER_DENSE_FANOUT_INSTANCES`: comma-separated instance names. Unset (`None`) means no override. Also SELF-SET: the pre-placed crossing-grid stage computes this set and the flow folds it into the routing-stage config (see `python/photonic_router/crossings/preplaced_crossing_grids.py`'s `_derive_crossing_tiles`). |
| `dense_fanout_min_ports` | `int \| None` | `None` | `PHOTONIC_ROUTER_DENSE_FANOUT_MIN_PORTS` | `PHOTONIC_ROUTER_DENSE_FANOUT_MIN_PORTS`: int >= 2, else raises. `None` = unset (site default 3). |
| `fanout_access_mode` | `str \| None` | `None` | `PHOTONIC_ROUTER_FANOUT_ACCESS_MODE` | `PHOTONIC_ROUTER_FANOUT_ACCESS_MODE`: today this OVERRIDES the constructor argument (`os.environ.get(NAME, default_or_ctor_arg)`, then alias-normalized). `None` = unset -> the constructor argument/default is used. |
| `fanout_lane_spacing_cells` | `int \| None` | `None` | `PHOTONIC_ROUTER_FANOUT_LANE_SPACING_CELLS` | `PHOTONIC_ROUTER_FANOUT_LANE_SPACING_CELLS`: non-negative int, else raises. `None` = unset (site defaults: 11 at `_build_static_fanout_anchors`, 3 at the three other sites). |
| `fanout_protected_lane_spacing_cells` | `int \| None` | `None` | `PHOTONIC_ROUTER_FANOUT_PROTECTED_LANE_SPACING_CELLS` | `PHOTONIC_ROUTER_FANOUT_PROTECTED_LANE_SPACING_CELLS`: non-negative int, else raises. `None` = unset -> falls back to `fanout_lane_spacing_cells`, then 3. |
| `target_protected_lane_spacing_cells` | `int \| None` | `None` | `PHOTONIC_ROUTER_TARGET_PROTECTED_LANE_SPACING_CELLS` | `PHOTONIC_ROUTER_TARGET_PROTECTED_LANE_SPACING_CELLS`: non-negative int, else raises. `None` = unset -> outermost of that fallback chain. |
| `fanout_stub_bend_degrees` | `str \| None` | `None` | `PHOTONIC_ROUTER_FANOUT_STUB_BEND_DEGREES` | `PHOTONIC_ROUTER_FANOUT_STUB_BEND_DEGREES`: alias table (see `fanout_stub_bend_steps`), site default `"90"`. `None` = unset. |
| `fanout_stub_forward_cells` | `int \| None` | `None` | `PHOTONIC_ROUTER_FANOUT_STUB_FORWARD_CELLS` | `PHOTONIC_ROUTER_FANOUT_STUB_FORWARD_CELLS`: non-negative int, else raises. `None` = unset (site computes `max(3, bend_radius_cells + 3)`). |
| `fanout_stub_x_offset_cells` | `int \| None` | `None` | `PHOTONIC_ROUTER_FANOUT_STUB_X_OFFSET_CELLS` | `PHOTONIC_ROUTER_FANOUT_STUB_X_OFFSET_CELLS`: non-negative int, else raises. `None` = unset (site default 1). |
| `stub_port_lane_half_width_cells` | `int \| None` | `None` | `PHOTONIC_ROUTER_STUB_PORT_LANE_HALF_WIDTH_CELLS` | `PHOTONIC_ROUTER_STUB_PORT_LANE_HALF_WIDTH_CELLS`: non-negative int, else raises. `None` = unset (site default 0). |
| `stub_port_lane_length_cells` | `int \| None` | `None` | `PHOTONIC_ROUTER_STUB_PORT_LANE_LENGTH_CELLS` | `PHOTONIC_ROUTER_STUB_PORT_LANE_LENGTH_CELLS`: non-negative int, else raises. `None` = unset (site default 0). |

### `search` -- `SearchTuning`

Mirrors the search-tuning env reads of `python/photonic_router/routing/`.

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `min_bend_weight` | `float` | `12.0` | `PHOTONIC_ROUTER_MIN_BEND_WEIGHT` | `PHOTONIC_ROUTER_MIN_BEND_WEIGHT`: float, default 12.0. |
| `heap_tie_breaker` | `str \| None` | `None` | `PHOTONIC_ROUTER_HEAP_TIE_BREAKER` | `PHOTONIC_ROUTER_HEAP_TIE_BREAKER`: only exactly `"smaller_g"` or `"larger_g"` override; any other value (including unset) means `None`, and the site computes its own default. |
| `long_straight_exempt_dense_fanout` | `bool \| None` | `None` | `PHOTONIC_ROUTER_LONG_STRAIGHT_EXEMPT_DENSE_FANOUT` | `PHOTONIC_ROUTER_LONG_STRAIGHT_EXEMPT_DENSE_FANOUT`: `== "1"`. `None` = unset -- SELF-SET by `routing_flow.py` to True when pre-placed crossing grids are enabled and this field is still `None`; the site tests `is True`. |
| `routing_window_max_expansions` | `int \| None` | `None` | `PHOTONIC_ROUTER_ROUTING_WINDOW_MAX_EXPANSIONS` | `PHOTONIC_ROUTER_ROUTING_WINDOW_MAX_EXPANSIONS`: non-negative int, `None` = unset = the kernel's default, which since 2026-11-05 is `0`: window 0 only. The paper's ladder is `3` (with the fallback below set to `1`); the ablation variant `paper_ladder` sets both. |
| `routing_window_fallback_full_grid` | `bool \| None` | `None` | `PHOTONIC_ROUTER_ROUTING_WINDOW_FALLBACK_FULL_GRID` | `PHOTONIC_ROUTER_ROUTING_WINDOW_FALLBACK_FULL_GRID`: `0` or `1`, `None` = unset = the kernel's default, off since 2026-11-05. `1` restores the paper's full-grid fallback after the ladder. |

### `diagnostics` -- `FlowDiagnostics`

Mirrors the Python-side diagnostic env reads of `python/photonic_router/routing/` and `python/photonic_router/verify/endpoint_correction.py`.

| field | type | default | environment variable | description |
| --- | --- | --- | --- | --- |
| `debug_execution_limit` | `int \| None` | `None` | `PHOTONIC_ROUTER_DEBUG_EXECUTION_LIMIT` | `PHOTONIC_ROUTER_DEBUG_EXECUTION_LIMIT`: int >= 1, else raises. `None` = unset. |
| `debug_route_first_instance` | `str` | `''` | `PHOTONIC_ROUTER_DEBUG_ROUTE_FIRST_INSTANCE` | `PHOTONIC_ROUTER_DEBUG_ROUTE_FIRST_INSTANCE`: string, default `""`. |
| `debug_route_first_nets` | `tuple[int, ...]` | `()` | `PHOTONIC_ROUTER_DEBUG_ROUTE_FIRST_NETS` | `PHOTONIC_ROUTER_DEBUG_ROUTE_FIRST_NETS`: comma-separated ints, list order kept (non-digit tokens dropped); default empty. |
| `trace_endpoint_correction_nets` | `frozenset[str]` | `frozenset()` | `PHOTONIC_ROUTER_TRACE_ENDPOINT_CORRECTION_NETS` | `PHOTONIC_ROUTER_TRACE_ENDPOINT_CORRECTION_NETS`: comma-separated set of net names; default empty. |
| `trace_fanout_stubs` | `bool` | `False` | `PHOTONIC_ROUTER_TRACE_FANOUT_STUBS` | `PHOTONIC_ROUTER_TRACE_FANOUT_STUBS`: non-empty string (after `.strip()`) is truthy. |
| `trace_grid` | `bool` | `False` | `PHOTONIC_ROUTER_TRACE_GRID` | `PHOTONIC_ROUTER_TRACE_GRID`: truthy string. |
| `trace_runway_instance` | `str \| None` | `None` | `PHOTONIC_ROUTER_TRACE_RUNWAY_INSTANCE` | `PHOTONIC_ROUTER_TRACE_RUNWAY_INSTANCE`: string; truthy then re-read. `None` = unset (a blank value is also "unset"). |
| `trace_terminal_bump_distance_checks` | `frozenset[str]` | `frozenset()` | `PHOTONIC_ROUTER_TRACE_TERMINAL_BUMP_DISTANCE_CHECKS` | `PHOTONIC_ROUTER_TRACE_TERMINAL_BUMP_DISTANCE_CHECKS`: comma set of tokens, `"*"` matches every net; default empty. |

## `FlowOptions` -- the flow-level choices

### `FlowOptions` -- `FlowOptions`

Every flow-level choice, grouped by consuming stage.

No fields of its own.

### `loading` -- `LoadingOptions`

Stage 1, `load_benchmark`: which benchmark module the flow routes.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `benchmark_name` | `str` | `'benes_16x16'` | `<benchmark>` (positional) | -- |

### `layout` -- `LayoutOptions`

Waveguide geometry the layout and every routing stage must agree on. Read by the optical stage's primitive library, and `bend_radius_um` also by the pre-placed crossing grid stage's static-fan-out probe, which has to see the routing run's own geometry.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `allow_45_degree_turns` | `bool` | `True` | `--allow-45-degree-turns` | -- |
| `bend_radius_um` | `float` | `5.0` | `--bend-radius-um` | -- |

### `obstacles` -- `ObstacleOptions`

`build_static_obstacle_config`: the static optical obstacle map. `include_heater_obstacles` decides whether the heater/metal layers are obstacles at all, so the optical stage, the verification stage and the pre-placed grid probe all read it from here.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `static_obstacle_config` | `StaticObstacleMapConfig \| None` | `None` | `--grid-size-um`, `--obstacle-mode`, `--obstacle-clearance-um`, `--heater-clearance-um`, `--chip-add-x-um`, `--chip-add-y-um`, `--clear-port-open-cells-from-static` | -- |
| `grid_size_um` | `float` | `2.0` | `--grid-size-um` | -- |
| `waveguide_clearance_um` | `float \| None` | `None` | `--obstacle-clearance-um` | -- |
| `heater_clearance_um` | `float \| None` | `10.0` | `--heater-clearance-um` | -- |
| `obstacle_clearance_um` | `float \| None` | `None` | -- | -- |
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
| `fanout_access_mode` | `str \| None` | `'legacy-runway'` | `--fanout-access-mode` | -- |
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

### `electrical` -- `ElectricalOptions`

`run_electrical_routing_step`: the heater-metal routing stage.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `enable_electrical_routing` | `bool` | `False` | `--electrical-routing` | -- |
| `electrical_config` | `ElectricalRoutingConfig \| None` | `None` | `--electrical-pad-side`, `--electrical-grid-pitch-um`, `--electrical-obstacle-clearance-um`, `--electrical-wire-width-um`, `--electrical-bus-width-um`, `--electrical-terminal-contact-width-um`, `--electrical-pad-pitch-um` | -- |

### `debug` -- `DebugArtifactOptions`

Debug artifacts and verbosity: SVGs, timings, per-net prints. `show_debug_svgs` and `show_static_obstacles_svg` are the legacy aliases `resolve_legacy_display_options` folds into `debug_svgs`.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `debug_svgs` | `DebugSvgSelector` | `False` | `--debug-svgs` | -- |
| `show_debug_svgs` | `DebugSvgSelector \| None` | `None` | -- | -- |
| `show_static_obstacles_svg` | `bool \| None` | `None` | -- | -- |
| `debug_timing` | `bool` | `False` | `--debug-timing` | -- |
| `debug_stop_after_route_index` | `int \| None` | `None` | `--debug-stop-after-route` | -- |
| `debug_meanders` | `bool` | `False` | `--debug-meanders` | -- |
| `verbose_routes` | `bool` | `False` | `--verbose-routes` | -- |
| `collect_attempt_diagnostics` | `bool` | `False` | `--attempt-diagnostics` | -- |
| `verify_stages` | `bool` | `False` | `--verify-stages` | check what every stage hands on (`logic_checks.stages.verify_stages`); an error ends the run |

### `output` -- `OutputOptions`

`write_or_show_routed_layout`: where the routed layout goes. `show_routed` and `show_unrouted` are the legacy aliases `resolve_legacy_display_options` folds into `show_klayout`.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `show_klayout` | `bool` | `False` | `--show-klayout` | -- |
| `show_routed` | `bool \| None` | `None` | -- | -- |
| `show_unrouted` | `bool \| None` | `None` | -- | -- |

### `stats` -- `StatsOptions`

The optional legacy stats collector filled in place by the stages.

| field | type | default | command line | description |
| --- | --- | --- | --- | --- |
| `collect_route_stats` | `bool` | `False` | -- | -- |
| `stats` | `RoutingFlowStats \| None` | `None` | -- | -- |

## `ElectricalRoutingConfig` -- the heater-metal routing stage's parameters

Reached through `FlowOptions.electrical.electrical_config` (`python/photonic_router/electrical/types.py`), and from there passed to every stage of the electrical pipeline by `route_electrical_heaters` (`docs/ARCHITECTURE.md`, "the heater-metal pipeline as stages"). `cli.py::_flow_options` builds one `ElectricalRoutingConfig(...)` from seven `--electrical-*` flags; every other field is set programmatically only (no flag, no `PHOTONIC_ROUTER_*` overlay variable, since `ElectricalRoutingConfig` is not part of the `RoutingConfig` tree `ENV_OVERLAY` covers).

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
