# Architecture

This document describes the router as the tree is now. It was rewritten from
scratch in the rework of 2026-10; the previous version, with
its milestone narrative and the removal lists, stays reachable in git history
(`git show cdecf9a:docs/ARCHITECTURE.md`). What changed when, and why, is in
[`CHANGELOG.md`](../CHANGELOG.md); the state that produced the paper's numbers
is the tag `date2027-results` (section 11).

Line counts are `wc -l` at the commit that introduced this document, rounded;
they are orders of magnitude, not contracts. Rust paths without a crate
prefix (`src/...`) are relative to `crates/router-core/`.

Contents:

1. [What the router does](#1-what-the-router-does)
2. [The pipeline, stage by stage](#2-the-pipeline-stage-by-stage)
3. [The data model](#3-the-data-model)
4. [The search interface, and how to add an engine](#4-the-search-interface-and-how-to-add-an-engine)
5. [The negotiation loop, its policies, and how to add a policy](#5-the-negotiation-loop-its-policies-and-how-to-add-a-policy)
6. [The configuration surface](#6-the-configuration-surface)
7. [Code layout: the Rust crates and the Python package](#7-code-layout-the-rust-crates-and-the-python-package)
8. [Build, tests and oracles; how to add a benchmark](#8-build-tests-and-oracles-how-to-add-a-benchmark)
9. [Switches for experiments](#9-switches-for-experiments)
10. [Invariants](#10-invariants)
11. [History and provenance](#11-history-and-provenance)


## 1. What the router does

Input: a gdsfactory `Schematic` (instances, their placements, and the nets
between their ports), built by a benchmark module's `build_schematic()`.
Output: a routed gdsfactory `Component`, written as
`build/routed_<benchmark>.gds`, in which

* every net is one waveguide polygon on the routing layer, built from
  straights and circular bends of one bend radius;
* two waveguides overlap only at a crossing, which is a placed crossing
  component, perpendicular, with straight run-outs on both sides;
* nothing overlaps a component or another waveguide's clearance;
* optionally, groups of paths have equal optical length (meanders inserted),
  and heater terminals are wired to pads on a metal layer.

The work is split by cost. Rust (`crates/router-core`) owns the grid
database, the single-net search, the multi-net negotiation, crossing
legality, endpoint correction geometry, polygon realization and the meander
planner: everything that runs per cell or per state. Python
(`python/photonic_router/`) owns gdsfactory, the benchmarks, the stage
sequence, the crossing plan, the path-length analysis, verification against
the realized polygons, the electrical router and every report and debug
artifact. The two meet in the PyO3 extension `photonic_router._rust`, built
from `crates/router-py`, whose only job is to convert at the boundary.

Both sides are organised the same way: one declared interface per
replaceable concern (a Rust `trait`, a Python `typing.Protocol`), one module
per concern, and a top-level function that reads as the sequence of stage
calls (`photonic_router.flow.route_circuit`,
`photonic_router.routing.session.run`, `Router::run_negotiated_batch`,
`photonic_router.electrical.route_electrical.route_electrical_heaters`).


## 2. The pipeline, stage by stage

```text
benchmark module ──build_schematic()──> Schematic
  └─ layout_from_schematic ─────────────> unrouted Component
       ├─ [guided, tiles] placement analysis -> PlacementAnalysis
       ├─ [tiles] its crossing demand -> pre-placed crossing tiles
       └─ routing session (routing/session.py::run, nine phases)
            1 static obstacle map (Python extraction, Rust rasterization)
            2 router setup (PyPhotonicRouter, primitive library, A* config)
            3 route jobs (ports -> grid states, port access, fan-out runways)
            4 crossing plan (placement demand -> events, port footprints)
            5 static handoff (final jobs, net order)
            6 dispatch -> Rust: negotiated loop -> search calls -> A* kernel
            7 finalize: route records, endpoint correction
           7b [optional] detour pass
            8 final repair and verification of the realized crossings
            9 realization, crossing components, debug artifacts
       ├─ path-length matching (analysis, Rust meander planner, re-realization)
       ├─ photonic verification (realized polygons) -> build/verification/
       ├─ [optional] heater electrical routing (twelve stages)
       ├─ GDS write
       ├─ the file read back: its circuit; with matching its lengths
       └─ SUMMARY line
```

### 2.1 Entry points

`python -m photonic_router route <benchmark> [flags]` (`__main__.py`) and
`python routing_flow.py <benchmark> [flags]` (a five-line shim at the
repository root, which the reproduction scripts call) both run
`photonic_router.cli.main`. It reads the benchmark's defaults from
`benchmarks/<name>.toml` (`circuits.find_circuit`), has
`run_arguments.run_settings` build a `RoutingConfig`
(`config_loading.build_config`) and a `FlowOptions`
(`run_arguments.flow_options_of`) from them and its flags (a command
line without flags gives the fields of `FlowOptions()`, those that are
`None` there included, but for `debug_timing`, issue 254), and calls
`photonic_router.flow.route_benchmark(config, options)`, which is
the same run as `run_benchmark` with the layout returned or the error
raised, and reads the
circuit (`circuits.read_circuit`: the schematic of `benchmarks.<name>` and
the tables of its path-length analysis as declared, as one `Circuit`; the
optical stage resolves the internal delays against the schematic it
routes) and calls
`route_circuit(circuit, config, options)`. `photonic_router/circuits/` is
the one place that finds a circuit (design note 0008): by its name, which
stands for `benchmarks/<name>.py`, by the path of a Python file
anywhere, or by the path of a GDS that gdsfactory wrote
(`circuits/gds_source.py`, design note 0009). A GDS gives the components
with the shapes and ports the file holds; its nets are read from a SPICE
netlist of the same name ending in `.cir` beside it (decision 0010). The
defaults of a file are in the `.toml` of the same name beside it. For a
GDS that file also holds what the GDS does not say, in `[kinds.<kind>]`
(the input ports and the internal delay of every component of a kind)
and `[instances.<name>]` (the node type and the internal delay of one
instance), and may give the order of the nets in `[nets]` (`order`, a
list of every net of two ports; without it the nets are in the order of
their first appearance on the instance lines of the netlist);
`circuits/declarations.py` reads them, the reader checks them
against the file, points the nets by them and hands them on as the
circuit's tables for the path-length analysis. What the `.toml` does
not say is derived from the file (`circuits/derived_tables.py`): the
input ports of a kind from the built-in table, the inputs and outputs
of the circuit from the side of the port a coupler's net meets, the
internal delay 0 for an end of the circuit and else from the settings
the file holds, for the few kinds that have a rule
(`gds/gds_circuit_components.internal_delay_um_by_rule`). What neither
says is listed, and a run with path-length matching on ends before it
routes with the entries to add to the `.toml`. A net that ends at a
port which is not optical, not of the router's width or not on the
router's layer is an error of the reader (the router joins no other
port), and a cell on a net without a shape on that layer is a warning
of the run. A
`.toml` with a name at its top that is no table read for its circuit is
an error. What was read of a GDS and derived for it is said in a few
lines of the load step, and in full by `--describe-circuit true`, which
routes nothing (`circuits/description.py`); for a GDS without a netlist
that switch prints one to fill in, after it was read back with the file.
The outputs and reports of a run are named after the circuit's name, for
a file its name without the ending.
A third source names no new circuit: a placement file
(`circuits/placement_file.py`, decision 0026) is a `.toml` given by its
path that names a Python circuit and holds places (`x`, `y`) for some of
its instances. `find_circuit` resolves the circuit it names and takes
its flags and settings; `CircuitSource.read` builds that circuit, copies
its schematic and sets the places, and the `Circuit` has the name of the
placement file. Nothing after the reader knows of the file: the flow,
the checks and the page see a circuit. A placement file that names a GDS
is refused (the routed file of a GDS circuit is the user's file with
the routes added, and its instances stand where that file has them;
issue 42).
The routed GDS of a GDS circuit is the file with the routes added
(`circuits/gds_result.py`): the flat copies the flow routes on do not
reach the result, the cells of the file do.
Nothing below `cli.py` reads the command line of the process
(`run_arguments.py` holds the parser of the flags and is handed the
list to parse, by `cli.main` and by the call from Python); nothing below
`config_loading.py` reads the environment.

**Why this way.** A circuit is read from Python with gdsfactory or from a
GDS because these are the forms users normally have; a netlist file as a
third source and a format of the router's own were not taken for that
reason ([decision 0009](adr/0009-a-circuit-is-read-from-python-or-a-gds.md)).
The nets of a GDS are a SPICE netlist because that pair is what a
comparison of layout and schematic uses and photonic tools write. Not
taken: the nets in the `.toml` (a spelling no other tool writes), LEF/DEF
(it holds the placement itself and knows turns of 90 degrees only),
gdsfactory's netlist in YAML (it repeats the placements of the GDS)
([decision 0010](adr/0010-the-nets-of-a-gds-are-a-spice-netlist-beside-it.md)).

### 2.2 Layout from schematic

`records/layout_from_schematic.py` turns the `Schematic` into an unrouted
`Component`: every instance placed, no route. An instance without a
placement is refused (a `CircuitContentError`, exit code 2). A placement is read as `x` and `y` in um, `rotation`,
`mirror`, and `port` as the point of the instance's bounding box that `x`
and `y` are for (`ANCHORS`). One that says what is not read is refused as a
circuit that says what cannot be (`what_is_not_read`, a
`CircuitContentError`, exit code 2): no `x` or no `y`, an `x` or `y` that is
text (a place relative to another instance) or not finite, a `port` that
is no point of the box, a `dx` or `dy` other than 0, and an `xmin`, `xmax`,
`ymin` or `ymax`. Placed without it, the instance would be somewhere else
than the circuit says. The
grid is sized from what
is extracted from it: the bounding box of the polygons on the obstacle
layers and of the ports (`benchmark_extractor.py`), widened by the security
margin and the chip margin (`static_obstacle_builder.py`).

### 2.3 The placement analysis and the pre-placed crossing grids

`placement_analysis.analyze_placement(schematic, unrouted_layout)` is the
stage between the layout and everything that plans or routes
(`flow._placement_analysis_stage`, step 2a of the flow's output). Its result,
a `PlacementAnalysis`, holds the region graph and the crossing demand
described below. The flow runs it once per placed design and only for a
stage that reads it:

| configuration | analysed design | reader |
| --- | --- | --- |
| `discover` | none | none: the search discovers its crossings and must not be informed by a plan |
| `guided` | the placed design | the routing session's crossing plan (phase 4), through `SessionSettings.placement_analysis` |
| `tiles` | the placed design | `flow._preplaced_crossing_grids_stage` |
| `tiles` with a router fallback | also the derived design (tiles as instances, nets as stubs) | the session's crossing plan, for the fallback nets |

A routing session entered without the flow (`route_match_and_realize`
called directly) analyses its own design with the same function. The
reported tile build time (`preplaced_build_s`) includes the analysis the
tiles are placed from, as it always did.

With `--preplaced-crossing-grids true`, `flow._preplaced_crossing_grids_stage`
reads the analysis's `CrossingDemand` (`crossings/crossing_demand.py`): the
chip is cut into vertical *bands* between *columns* of components (a column
is a maximal set of instances whose placed x-extents overlap or touch); a net
whose two terminals point into one band from its two walls is *confined* to
it; two confined nets must cross iff their top-to-bottom order differs
between the two walls. `CrossingDemand.require_band_layered()` refuses a
design with nets outside that model (same wall, non-adjacent walls, a
vertical port, a port pointing off the chip). The flow does not hand such a
design to the stage: it routes it with the standard router, as
`--configuration discover` does, and logs one warning
(`flow._standard_router_fallback`; owner, 2026-11-22: `guided` and
`tiles` are meant for the Benes and ADEPT designs, the
path-length-matching benchmarks belong to the standard router).
`stage_schedule()` lists the bands with crossing events, left
to right. For each of them `crossings/crossing_structures.py`
(`select_layer_structure`) chooses how the band's crossings are built, from
two structures:

- the *X array*: one 45-degree crossing tile per planned pair, on level
  columns at the midpoint of the two rows that swap. It needs every planned
  pair to move in opposite directions, no lane that reverses, no dense
  source group, and a band wide enough for its columns;
- the *column grid*: axis-aligned "+" tiles where the vertical of one lane
  meets the horizontal of another, with the corners pre-wired. It needs an
  acyclic order of the columns, the 9 um corner floor, and a band wide
  enough for the columns.

Each structure is evaluated on the band and is feasible or not, with the
reason. Of the feasible ones the cheapest is taken: least length over the
octile minimum, then fewest pre-wired corners, then fewest tiles (a rule
of selection, not a proof of optimality). A band with no feasible structure
keeps its nets for the router (`crossings.layer_to_router`, section 2.17).
`crossings/preplaced_crossing_grids.py`
(`derive_preplaced_crossing_layout`) places the chosen structures and
splits every crossing lane into stubs between ports and tiles, which the
session then routes crossing-free. The flow then compares the number of
crossing components placed with the number the structures expect and ends
the run when they differ. No paper benchmark has a net outside the band
model.

The columns, the bands and the free *passages* inside the columns (the
y-intervals of a column that none of its instances occupies) are the
placement's `RegionGraph` (`crossings/routing_regions.py`,
`CrossingDemand.regions`); a *portal* joins a passage to each band beside
its column. A confined net is the path of length one through its band
(`CrossingDemand.paths`), and a band's invariant pairs are the nets whose
ends alternate on its boundary (`crossing_chords`). A net that passes
columns has its way through their passages in
`CrossingDemand.passage_paths` (`crossings/region_paths.py`), as a report:
it stays outside the band model and gets no events yet. On the non-paper
benchmarks (cascades, Clements, the heater circuits) 10 to 35 % of the
nets pass a column and are the reason the graph exists.

**Why this way.** The analysis is one stage with a typed result because
it was built twice before, inside the session's crossing-plan code and
again by the pre-placed crossing grids; the flow now runs it once per
placed design and hands the result on (commit `2e1d364d`). The demand is
counted per band because that count is exact for a routing that keeps
every net in its band, and a lower bound otherwise (the module text of
`crossings/crossing_demand.py`).

### 2.4 Phase 1: the static obstacle map

`routing/obstacle_context.py` calls `static_obstacle_builder.build_static_obstacle_map`:
`benchmark_extractor.py` extracts the component polygons and ports from the
layout (layer selection in `routing_layers.py`), and the Rust builder
(`src/static_obstacle_builder.rs`, through `build_static_obstacle_map_rs` in
`crates/router-py/src/static_obstacle.rs`) does the grid work: grid spec,
bounding boxes (`bounding_boxes`, the default) or rasterized polygons
(`rasterized_polygons`), clearance inflation, port openings, and a
`StaticCellSet` handle that stays in Rust. The keep-out band at the chip
boundary, the cells outside the routable box, is computed in Python
(`static_obstacle_builder.chip_boundary_keepout_rects`) and attached to the
map. The phase also sets up `ShapeOwners` (`routing/shape_owners.py`):
the shapes of the layout on the map's obstacle layers by the top-level
instance each lies below (`gds/instance_shapes.py`, the rule the verifier
reads the owner of a shape from as well). Nothing is read for it here;
phase 5 asks it about the start of a route at a port (2.8), and it then
reads the shapes at that place from the layout, not from the map. The
product is an `ObstacleContext`
(`routing/products.py`: the obstacle map, the shape owners, the grid, the
resolved obstacle configuration and crossing footprint, the debug
directory and the obstacle SVG path). The phase does not take the session
state.

### 2.5 Phase 2: router setup

`routing/router_setup.py` builds the `PyPhotonicRouter` (`GridSpec`,
`PrimitiveLibraryConfig`, `AStarConfig`, the flat `RouterConfig` from
`RoutingConfig.router.to_rust`) and reads the raw static cells and
rectangles out of the obstacle map. The product is a `KernelSetup`
(`routing/products.py`): the router and its two configuration objects, the
grid frame, the clearance radii, the port lane sizes and the raw static
geometry. The bend radius is rounded up to whole grid cells. Like phase 1
it does not take the session state; the session builds the state from the
two products (`SessionState.after_setup`), and the later phases read them as
`state.obstacles` and `state.kernel`.

### 2.6 Phase 3: route jobs

`routing/route_jobs.py` turns every net into a `RouteJob`
(`records/route_types.py`): the net's id and name, its two instances
and ports, and the two `Port` records. The job holds no grid state and no
opened cell; the endpoint states (cell plus heading), the opened cells and
the clearance-exempt cells are computed in phase 5 (2.8). For dense
multi-port instances the phase prepares the fan-out access
(`--fanout-access-mode`: `static-stubs`, which pre-routes stubs to virtual
anchor ports, or `off`; the staggered runways at dense target ports are
reserved in both). It runs in three steps, each
returning one frozen record of `routing/products.py` that the phase stores in
its slot of the state before the next step reads it there: `EndpointIndex`
(`state.endpoints`), `FanoutStubs` (`state.fanout`) and `DenseRunways`
(`state.runways`). Phase 3b
(`apply_long_straight_fanout_exemption`) marks the nets that the tile router
searches without the long-straight congestion penalty.

**Why this way.** A dense target port gets a straight stub, staggered in
length only, and not the two-bend stub of the source side: with that
geometry the net `n_24` of `multiportmmi_8x8` failed to route, because
target stubs on different lateral lanes gave adjacent nets near-duplicate
diagonal paths that collided illegally (the comment at
`_build_static_fanout_target_anchors` in `routing/route_jobs.py`). A stub
at every port, dense or not, was measured and not adopted (2.10).

### 2.7 Phase 4: the crossing plan

`routing/crossing_plan_stage.py` takes the crossing plan when crossings are
enabled. The plan itself is made before the session, in the placement
analysis (2.3): `crossings/crossing_demand.py` sequences the two wall orders
of each band (`crossings/crossing_plan.py`, `build_crossing_plan` over
`LaneRank`s, a bubble sort) into ordered `CrossingEvent`s. Phase 4 reads
that `CrossingDemand` and writes it into the plan's record. Under
`--crossing-mode guided` (the guided router) the planned pairs guide the
search (costs, the crossing-free policy, net order); under `discover`
crossings are discovered during search and the plan is reported
only. The phase runs in four steps: the crossing plan, one footprint per
port and what the port's own net may open of it,
the owner groups of dense port groups (which port a cell in front of the
group belongs to), and the lane offsets of endpoints
that share a grid state. The two rules have to agree: the hand-off lets a
net open only the cells of its own port, so endpoints that share a cell
get the run of adjacent lanes in which the fewest lanes belong to another
port by the rule of the owner groups (`owner_of_lateral_position` in
`routing/products.py`, used by both), and among such runs the one nearest
to the ports. Only runs that stay in the grid and take the cell of no
other endpoint are considered; without one the lanes begin in the shared
cell. For two ports alone in front of their face one of the two runs gives
each its own lane; a port between two others closer than a cell may have
none. The plan's typed record is `CrossingPlanInfo`
(`records/crossing_plan_info.py`), which later phases extend with the
realized crossings; everything about the ports is one frozen
`PortFootprints` (`routing/products.py`, `state.ports`). `tests/fixtures/topology_analysis.py` (graph depth and port
rank) is the older plan, kept as the test oracle
(`tests/e2e/test_crossing_demand_equality.py` holds both equal on the 17
paper benchmarks); the flow does not read it.

**Why this way.** The plan guides the search by price: a crossing of a
planned pair costs 0 and one nobody planned 200 (`docs/COST_WEIGHTS.md`,
section 3; the sweep behind the 200 is not kept). A limit of one
free crossing per planned pair was tried and left off: it changed no
route on any benchmark and cost 7.5 % more search on `benes_32x32`
(quoted from `docs/adr/EARLIER.md`, 2026-09-04, and the comment at
`SINGLE_DISCOUNTED_CROSSING_PER_PAIR` in `crossings/crossing_plan_record.py`).

### 2.8 Phase 5: the static handoff

`routing/handoff.py` produces the jobs exactly as the kernel will see them
(snapped endpoints) in their routing order
(`records/route_order.py`, `--net-order`; without the flag
`default_net_order` chooses: `topological` for the discovering router, which keeps
the order of declaration inside a layer, `plan-crossings-hybrid` for
the guided router and `topological-span` for the tile router). The order is
applied only when rip-up and reroute is on; with it off the jobs keep the
order of their declaration and `--net-order` has no effect, because a
search without repair cannot recover from a net that a changed order
routes into a committed one. The phase then hands the static cells to the
kernel (the obstacle map, the port reservations, the die keep-out, and
the routable box itself, which the second try of the endpoint correction
reads, 2.10) and
precomputes each net's endpoint states and opened cells. Its two frozen
records are `StaticHandoffCells` (`state.static_cells`) and `RunPlan`
(`state.run`).

Before any search the phase refuses a port at which every realised route
of its net lies on a shape of a foreign instance (issue 187, step 2;
`routing/blocked_ports.py`). Foreign is an instance that is neither end
of the net, and a shape the top cell draws. The verifier (2.14) calls
the same shapes foreign, and is stricter with the two instances of the
net: the hand-off exempts them wherever their shapes lie, the verifier
lets a route lie on them inside the window around their port only. A
net whose route has to cross its own other instance away from its port
(100 um of waveguide with the target port at its far end, across the
line of the source port 0.75 um ahead of it) is therefore not refused;
it is searched, and the verifier ends the run with
`waveguide_obstacle_overlap ... on instance b`. That is the whole of
step 2. The cells a net opens (the
lanes of its two ports, 2.7, the cells of its two states and, as
candidates for the endpoint correction, the cells of an endpoint bump
and around a fan-out stub) are the same with and without it, for every
net, mode and configuration, and no port is refused for a distance. A
route closer to a foreign shape than `waveguide_clearance_um` is
reported by the verifier on the realised route
(`waveguide_foreign_distance`, 2.14), whether the placement forces the
distance or the search chose it. The verifier is the judge of a route.
A refusal before the search is certain: every realised route of the net
lies on the shape by more than the verifier's threshold, so where
`main` routes such a net its verifier reports
`waveguide_obstacle_overlap`, and the refusal is that finding earlier,
with the port named. `main` does not route every such net: some end
before its verifier without the port named (an internal error
`reached realization without a corrected centerline`, exit code 70; `No
route found` on the grid of 1 um, with a crossing net 6 um ahead under
`--configuration guided`, and for a routed GDS given back as a
circuit). No circuit that `main` routes without the verifier's error is
refused.

What is asked is read from the code that realises a route
(`_start_at_a_port`). With a fan-out anchor it is the stub from the port
to the anchor, which the finalizer adds to the route as it stands. And
it is the start of the route: the line of the port (or of the anchor)
along the heading of the state for the shortest straight move of the
search, `straight_short_cells` cells, one cell
(`require_terminal_straights` is set for every search in
`engine/search_calls.rs`). A realised route need not lie on that line.
The realisation moves the first run onto the line of the port
(`geometry_realization.rs`), but an offset bump may begin at the port (a
net whose two ports lie in one row and not on one line,
`build_ordered_compact_offset_bump`; the stretch between a port and a
crossing component on the first straight run, which
`verify/endpoint_correction.py` realises by itself), a short run may be
turned onto its port by up to 5 degrees (`anchored_tilt_scale_candidate`),
and a bend may follow at once. All of them begin at the port along the
heading and have no bend tighter than the bend radius of the search, so
`s` um along the line an edge of the route lies at most
`most_a_start_leaves_its_line_um` beside the straight edge: with
`r` the bend radius less half a route width, `r - sqrt(r^2 - s^2)`, or
`s * tan(5 degrees)` where that is more; 0.359 um after one cell at the
default grid of 2 um and radius of 6 um. The start is therefore asked
about in slices, four to a cell, each as wide as a route and that
margin, rounded up to the database unit, to either side
(`_Start.slices`). A route that passes a slice lies in it, so of the
foreign shapes of one layer in a slice the area beyond twice the margin
times the length they lie beside is under the route wherever it runs,
and so is what lies in the middle of the slice that the margin leaves of
a route's width on both sides. The larger of the two, added up over the
slices, is held against the 0.01 um2 the verifier lets a route lie on a
shape (`ShapeOwners.lies_on`). Area and comparison are the verifier's: a
boolean of regions in database units over the shapes of all foreign
owners of a layer, converted and compared by `gds/obstacle_overlap.py`,
which the verifier uses for its own finding. An area of exactly 0.01 um2
is so no overlap to either: a sliver 0.02 um long across the start of a
route 0.5 um wide is not refused, one of 0.021 um is. A slice whose
corners lie on the database unit is measured in whole units; of any
other (a port along a diagonal, a port off the unit) the outline is
rounded to the unit and the area taken less by one unit times the length
of the outline. A waveguide across the line of a port counts with all of
its area under a straight route; a shape that reaches 0.05 um into the
side of a straight route does not count, a route that turns away at the
port lies clear of it. The same is asked at a net whose straight route
gets an offset bump: the margin holds a bump that begins at the port.

The start is asked about only as far as the route comes for certain.
Within the slices a route moves on along the line (it would have to
turn by 90 degrees to do otherwise, which takes `r` along the line), so
it passes every position of them unless it ends first, and it ends at
the other end of its net: the other port, or the end of its fan-out
stub. Where that point lies ahead within the slices, the slices end
before it (`_Start.reaches_um`; whole slices only). A target port 0.5
to 1.5 um ahead of the source port on its line, with a foreign
waveguide 0.4 um behind the target, is so not refused for a waveguide
no route reaches; the search ends it as `No route found`, as on `main`.
An other end beside the slices or beyond them shortens nothing.

Where nothing bounds the route, nothing is asked. The margin is bounded
only below `r` along the line, so the slices end there: with a bend
radius of 2 um on the grid of 2 um the start is asked about for 1.5 um
of its 2 um (a waveguide across the line 0.35 um ahead of the port is
refused there as at the default radius), and with a bend radius of at
most half a route width nothing is asked. Nothing is asked either at a
port without an orientation and at one that does not face along the
heading of its state to 0.01 degrees (`_way_out_of_a_port`; the logic
check `reading.port_not_axis_aligned` reports such a port): how a route
is realised there is not derived. The question does not read the
obstacle map, so it is the same at every clearance and in both obstacle
modes. The shapes are those the verifier reads: the layout without
routes, pre-placed tiles included as instances, by one rule for the
owner of a shape (`gds/instance_shapes.py`).

The logic check `realized.judged_piece_outside_route` (8.1) holds every
end that was asked about against the realised route: the stub lies in
the polygons of its net, and the polygons cover of every slice of the
start what a route that passes it covers, to 0.005 um2. An end at which
nothing was asked is counted by the note `realized.start_not_asked`. The
kernel opens the two state cells of a search by itself
(`anchor_open_cells` in `search/mod.rs`), so a net with a blocked port
must not reach it: phase 5 collects the blocked ports of all nets and
ends the run before any search with one `BlockedPortError` (a
`routing.no_route.NoRouteError`, exit code 3; 2.16), one line of one
sentence per port: `No route for <net>: port <instance,port> at (x, y)
um blocked by instance <name>.` (for a circuit read from a GDS that
draws in its top cell, the instance `shapes_of_the_top_cell`, 2.14) or
`... blocked by a shape the top cell draws.` (no run of the command
line prints this: only a layout handed to `route_nets_rust` can draw in
its top cell), then `The piece its route starts with` (`ends with`, or `Its
fan-out stub`) `lies on a shape of it on layer (l, d) by A um2.`, and at
the end `Nothing was searched.` or `None of N nets was searched.`

What step 2 leaves open of issue 187 (issue 264 since 2026-12-23):

1. The router can route closer to a foreign shape than the clearance
   where it had a choice. `cascade_8_compact`, `cascade_12_compact` and
   `cascade_16_compact`, at a clearance of 3.0 um, have smallest
   distances of 2.524, 4.952 and 2.524 um, with 1, 0 and 5 warnings; a
   net that runs straight on past 4 um of foreign waveguide 18 um ahead
   of its port and 2.5 um beside its route is warned of at 2.500 um, and
   one past 20 um of waveguide from 20 um ahead of its port at
   2.900 um. A rule on the cells of the map cannot repair that without
   closing turns that are legal. The map blocks the cells around a shape
   out to the clearance rounded outward to whole cells (6.25 um to the
   side of a waveguide for a clearance of 3 um on the grid of 2 um). A
   rule that closed the cells a net opens where the map blocks them for
   a foreign shape closed, at a port whose route bends after 3.5 um, the
   column the one turn of the search lands in: with a foreign waveguide
   across the row ahead, 3.093 to 4.493 um from that bend at a clearance
   of 3 um and 1.093 to 2.493 um at 1 um, ten circuits that route
   without a warning ended as `No route found`, and so does any foreign
   shape between the clearance and about 3 um more from the first turn
   at a port.
2. A distance the placement forces stays a warning, by the decision of
   2026-12-22 recorded on issue 187. With end components side by side
   2 um apart, every route into one passes its neighbour at 1.500 um
   and no route can do better: the net routes and the verifier warns
   (twelve such ports in one circuit give twelve warnings).
3. Three cases that held before step 2 and hold after it. A routed
   result gets the warning where the line of a port lies off the centre
   of its row of cells and the clearance is a multiple of the cell: the
   search keeps whole cells, the route lies up to half a cell beside the
   row, and the distance falls short by up to half a route width (a port
   0.87 um above the centre of its row and a foreign waveguide 5.3 um
   above its line at a clearance of 4 um on the grid of 2 um: 3.900 um).
   A corridor with foreign waveguides on both sides, each beyond the
   clearance of a route in its middle, ends as `No route found` on the
   grid of 2 um. And a shape on the start of a route that a route can
   turn away from within the margin is not refused before the search;
   the verifier reports the route that lies on it.
4. What is asked about is one straight move, and may hold further. A
   foreign waveguide across the line of a port 2.05 to 4.75 um ahead of
   it, beyond the 2 um that are asked about and below the bend radius
   of 6 um, ends as `No route found` with the port not named, on `main`
   as here (ten circuits). With the slices drawn out to 5.5 um no
   `realized.judged_piece_outside_route` was raised on seven circuits,
   so the bound of the margin may hold beyond one move; it is not
   derived for more than one.
5. Nothing is asked at a port that does not face along the heading of
   its state, at a port without an orientation and with a bend radius
   of at most half a route width; a route that starts on a foreign
   shape there is searched and reported by the verifier.
6. The two instances of a net are exempt before the search wherever
   their shapes lie, the verifier exempts them at their port only (the
   case above): such a net is searched and ends with the verifier's
   error, not with its port named.

**Why this way.** The default orders rest on findings noted in
`records/route_order.py`, quoted here and not measured again. The stubs
of the tile router have to nest planarly around the grids: `benes_16x16`
and `benes_32x32` fail with tiles under the order of declaration and
complete under the span order (2026-08-27). For the guided router "most
planned crossings first" won on every layer of up to 16 nets and stalled
the 32-net middle stage of `benes_32x32`, so the hybrid applies it to
layers of at most 16 nets; it is recorded as better or equal on every
benchmark (`docs/adr/EARLIER.md`, 2026-09-08).

### 2.9 Phase 6: dispatch to the kernel

`routing/dispatch.py` hands the jobs to
`PyPhotonicRouter.route_many_with_negotiated_repair_and_commit`. The binding
converts the `RouteJob` objects to `NativeRouteJob`s once
(`convert.rs::native_jobs_from_py`) and calls
`Router::run_negotiated_batch` (`src/engine/negotiation/loop_.rs`, section
5). Every search the loop makes is a `SearchCall` value
(`src/engine/search_call.rs`: the job, the radii, `Plain` or `Repair`, the
budget, the history weight, the long-straight override, the crossing-free
flag, the probe-guided partners). One body,
`route_and_commit` (`src/engine/search_calls.rs`), turns a call into a
`SearchRequest`: first the simple-route candidates
(`src/search/astar/simple_route.rs`: straight, L, Z, turnaround, checked cell
by cell), then the engine's `NetSearch::search` (section 4), with a
`LiveCrossingHook` when the request carries a `CrossingSearch` (crossings
enabled) and `NoCrossingHook` otherwise. A found route is committed to
the obstacle map (`src/engine/commit.rs`: footprint, clearance halo,
history, congestion, crossing events and reservations in
`src/engine/crossing_reservation.rs`). The loop's result comes back as a
dictionary; the per-attempt records and trace lines land in the session
state (`routing/diagnostics.py` writes them up under the debug options).

**Why this way.** The crossing hook reads a grid of its own, the physical
occupancy only, and not the kernel's search grid: with the kernel's grid
eleven of the 27 paper cells got shorter by up to one percent and two
failed, because crossing candidates were placed over port-open cells
(`experiments/crossing-hook-kernel-grid/README.md`, not adopted
2026-11-06). A search runs in its first window only, without the ladder
of larger windows and the full-grid search after it: without them 24 of
the 27 cells stayed identical at 0.91 of the wall time
(`experiments/window-ladder/README.md`, adopted 2026-11-05). The numbers
are quoted from the two records.

### 2.10 Phase 7: route records and endpoint correction

`routing/finalize.py` builds one `RoutedNetRecord` per net from the kernel's
results and the native crossing events. A grid route starts and ends on cell
centres; endpoint correction splices its centerline onto the exact physical
port (`verify/endpoint_correction.py` for the crossing-aware
splice, the Rust pass `src/engine/endpoint_correction.rs` for the checked
grid-to-port correction). The flow calls the variant that tests a
correction against the obstacle map and does not commit it
(`apply_checked_endpoint_corrections`): the corrected centerline is written
into the record, the map keeps the grid route. `EndpointCorrectionCategory`
(`records/route_types.py`) names which pass treats which net (fan-out
stubs, crossing nets, plain nets).

The checked correction takes up the offset between a route's end on the
grid and its port with the runs of the route's straight primitives: a
run is shifted or changes its length, and where the route allows it a
dogleg or an offset bump is put in. A run takes an offset only if it
still points the way it did afterwards: the piece of the run next to the
moved end must stay longer than nothing, or the line would fold back on
itself (issue 282). A route that has no such run in the direction an end
needs, or only runs too short for the offset, fails there. Two turns
back to back between two
ports that face each other are the case that was met (issue 213): each
end needs the joint of the two turns, and the chain has one dogleg for
it. For such a route, and only after the chain has failed for it with
the error of no straight piece
(`GeometryError::NoStraightPieceForPortOffset`; any other error of the
chain is returned as it is), the kernel takes a second try
(`src/geometry_realization/second_try.rs`; a direction of 2026-12-16).
It reads every straight piece of the replayed
route: the runs, the straight lead and tail inside a turn, and the joint
of two primitives where no straight piece lies, which is a piece of
length zero that can get longer. It changes the lengths of pieces and
nothing else, so every bend is moved as it is and keeps its radius, and
it solves both ends together: a piece that one end shortens and the
other lengthens is judged by the sum. For each end the four pieces
nearest to it are tried, one piece along the offset or two that span it,
the nearest first; pieces farther from the ends are not tried.

Two things are refused before a piece is tried. A replayed route with a
kink, a point where it turns more than a bend of its primitives does
when it is drawn as chords (a quarter turn of the default 6 um is 44
chords, 2.05 degrees a point), gets no second try: a line made from it
would have the kink too. And a port that lies more than two cells from
its end of the route (`MAX_OFFSET_CELLS`) is no offset between the grid
and a port: a route ends on the centre of the cell in front of its
port's cell, at most one and a half cells from the port along the
heading and about half a cell beside it (1.55 cells at most over the 54
ends of the cases of issue 213, measured 2026-12-16).

A line is taken only when it ends on the ports, turns at no point more
sharply than the replayed route, does not cross or touch itself, stays
in the routable box and is off the static cells and the other nets; a
point may lie half a cell beyond the box, as the photonic verification
allows (2.14), and the flow tells the kernel the box at the handoff
(`set_routable_bbox_um`). At a port the line runs along the port's
heading in the sense the kernel has for every corrected line
(`validate_corrected_endpoint_candidate`): its last step lies along the
heading, or it is the first chord of a bend that starts along the
heading. The second try may use up the whole straight at a port, and the
last step is then such a chord, half a chord step off the heading (1.0
degree for a turn of the default radius); in the 24 lines the second try
gave in the cases of issue 213 the first and the last step lie along the
heading (measured 2026-12-16). The radius of the bends and
the headings at the ports are guarded by the kernel alone: the photonic
verification (2.14) checks that the routes touch their ports, do not
overlap each other or an obstacle, keep their distance, do not cross
themselves and stay in the routable box, and it checks no radius and no
heading. The flow counts each correction it takes from the second try
as the fallback `endpoint.pieces_inside_turns` and logs it
(`_note_second_try` in `routing/finalize.py`), at the place where the
correction becomes the line of its record: a correction the flow cannot
join to a fan-out stub is not counted, and a net that is corrected again
after a reroute is counted again.

What the second try cannot do: it adds no bend. A piece that both ends
together would make shorter than zero stays a failure, for example two
quarter turns back to back between ports 25 um apart and 11.8 um beside
each other, whose joint would have to get 0.2 um shorter. The correction
then fails as before, with the reason of the chain and the reason of the
second try behind it ("none of the 4 straight pieces nearest to each end
gives a line that takes it up"), and the run ends by it: the record of a
net without a fan-out stub loses its line, and the realization stops on
such a record (exit code 70; 2.17). The
unchecked correction (`route_port_corrected_centerline` of the binding)
takes no second try: nothing there checks its line.

A record's line and its length are written together by `with_centerline`
(`records/route_records.py`): `total_length_um` is the length of the line
on the grid of the file (`grid_length_um` in `records/file_grid.py`: every
point goes to the nearest whole database unit, a tie away from zero,
points that fall together become one, and the pieces between the grid
points are summed). That is the length a reader computes from the written
file, whose coordinates are whole database units (decision 0018).
The points are stored as they were computed and the grid line is derived
from them; the polygon is drawn from the stored points (2.12). Storing
the grid points themselves is one statement in `with_centerline`, and is
not in force: the kernel refuses to draw such a line where a net leaves a
port straight into an arc (its tangent check at a port allows 1e-6, the
rounding turns the first chord by about 1e-3 rad; 20 of the 111 nets of
`multiportmmi_8x8`, measured 2026-12-14). A line the kernel would refuse
(fewer than two points, a point that is not finite, a repeated point) and
a line that is one point on the grid are refused in `with_centerline`.
The database unit is read from the layout in one place
(`layout_database_unit_um`) and handed to every caller. The
corrections of this phase, the fan-out stub passes, the splice of a
meander (`with_meander`, 2.13) and the closing of a group on the grid
(2.13) call `with_centerline`. One place
does not: `RouteBookkeeping.record_route`, which stores the line a route
is first recorded with beside the length its caller names; for a route
joined to its source fan-out stub that is the route's own length, without
the stub, until a correction of this phase writes the line again.

Phase 7b, only with `--detour-pass-factor F > 0` (`routing/detour_pass.py`):
every net whose recorded length exceeds `F` times its free lower bound
(Manhattan distance of its port centres plus two bends) is ripped up and the
set is routed again in one negotiated batch, shortest first, up to three
passes while the set shrinks (SUMMARY `detours=`). The reroute itself is
`routing/reroute.py::rip_up_and_reroute`, which the crossing repair of
phase 8 calls too: the nets are ripped up, routed in the order given
against everything else committed and recorded; a net without a crossing
gets the endpoint correction of the first routing and, when it ends at
a target fan-out anchor, the anchor's stub. A batch that does not route
every net leaves them ripped up; the detour pass then raises, the
crossing repair reports a failed attempt.

A rerouted net that has a crossing is not corrected at its endpoints:
the function calls the two passes for nets without a crossing, and the
crossing-aware pass runs in the first routing only. Measured on
`multiportmmi_8x8` with one net named to the detour pass: `n_93` (no
fan-out stub) is left without a centre line and the run ends with
"reached realization without a corrected centerline"; `n_31` (a source
fan-out stub) keeps the search's line, which ends 2.368 um from its
port, and the verification reports `target_port_not_connected`. Either
way the run ends as not in order, with no layout that reads as good. It
was so before the two passes shared the function (the same input at the
commit before fails the same way) and is a limit that is not built yet.
No pinned run reaches it: the detour pass is off by default and no paper
cell takes the crossing repair.

**Why this way.** The endpoint correction exists because no port of the
nine gate cells lies on the axis of a cell centre, so a route is either
corrected after the search or led onto the grid before it. The second, a
static stub with two shallow arcs at every port, was built and run on
the 27 paper cells: all routed and verified, at +0.5 to +1.1 % GDS
length on Benes, +0.1 to +0.6 % on ADEPT, two more crossings on one
cell and four shallow arcs per net. It was not adopted on 2026-11-09 and
the correction stays (`experiments/port-runways/README.md`, the numbers
quoted from it).

### 2.11 Phase 8: final repair and verification of the crossings

`routing/verify_repair.py` checks the realized crossings of the records
(`crossings/crossing_verification.py`). Illegal ones go to the
final crossing repair, which closes a square around each, rips up the nets
of the crossing and routes them again with the same negotiated loop
(`rip_up_and_reroute`, 2.10), for up
to twelve rounds; no paper cell reaches it. What stays illegal is handed to
phase 9 and reported.

**Why this way.** The step stays although no paper cell takes it: that no
benchmark takes a path is not a reason to remove it when it has a role
in the pipeline, and it gets a test that forces it
([decision 0003](adr/0003-final-crossing-repair.md),
[decision 0005](adr/0005-unused-paths-and-dead-code.md)). Decision 0003
names the other reading, the repair as a mask over a kernel bug (the
kernel is meant to commit no crossing its own check rejects, invariant
7 of section 10), and keeps the step. It calls the kernel's negotiated
loop; a repair loop of its own is gone since 2026-09-24
(`docs/adr/EARLIER.md`).

### 2.12 Phase 9: realization

Realization turns every record into polygons
(`records/polygon_realization.py` over the Rust realization in
`src/geometry_realization.rs`: centerline to one closed waveguide polygon)
and places a PDK crossing component at every realized crossing
(`crossings/crossing_components.py`). With crossings enabled
the component is built whether or not a crossing was realized; a PDK that
builds none, or one without a bounding box, ends the run (2.17), and the
error names that PDK. The active PDK is never replaced to get a crossing:
the generic PDK is activated only when no PDK is active at all.

Where it runs depends on the caller. The flow always defers it
(`routing/api.py::route_match_and_realize` sets
`realization.defer_realization`): phase 9 of the session
(`routing/realize.py`) then draws nothing and only assembles the
`RustRouteDebugArtifacts` (route SVGs, failure diagnostics, crossing JSON
and text reports under `build/`), and the records are drawn after the
path-length matching (2.13) by `api._realize`, so that a matched record is
drawn once, with its meander. Every record is drawn the same way: its
centerline, widened by the kernel
(`realize_centerline_polygon_with_terminal_tangents`); a meander is part
of that line. The line that is widened is the record's stored points,
which lie within half a database unit of the grid line the length is
booked on (2.10); each vertex of the polygon is rounded to the grid on
its own when it is added to the layout. Phase 9 draws the records itself only when
the session is called directly without the deferral. `session.run` returns
the routed layout and the debug artifacts.

A session that ran is open: it keeps its state, and with it the kernel's
router with every committed route, until `RouteNetsRustSession.close`.
`route_nets_rust` closes its session before it returns.
`route_match_and_realize` keeps its session open through the path-length
matching (2.13) and closes it before `api._realize` draws, also when the
routing or the matching raises. The open session routes nets again when
the matching asks (`RouteNetsRustSession.reroute`, for the claim of
[decision 0021](adr/0021-the-matching-may-claim-room-back-from-the-routing.md)):
the nets are ripped up and routed in one batch by `rip_up_and_reroute`
(2.10), and everything `run` made from the routes is made again from the
bookkeeping: the records (stage `records` is reported again), phase 8
(stage `verified` again) and the artifacts of phase 9, which replace those
`run` returned; `routing/api.py` makes the port alignment diagnostics again
from them. The search summary, the attempt records and the list of route
SVGs of a debug run still describe the first routing, because a reroute
records no attempts (its time is the timing `path_length_claim_reroute`),
and stage `routed` is not reported again. The two stages that are
reported again are marked as replacements (`replaces_earlier_report`), so
the logic harness counts the findings of the records once
(`logic_checks/stages.py::StageFindings`). A session with crossings on routes no net again
(`why_no_reroute`): a rerouted net with a crossing is not corrected at its
ports (2.10) and the cells a crossing repair closed stay closed. When the
batch does not route every net, the session closes itself, so that nothing
is read from a kernel that holds fewer routes than the records. The cost
of the open session is memory while the lengths are matched: the peak of
`cascade_16_diagonal` went from 799 MB to 861 MB (one run each). A run
without matching closes the session right after the routing.

Beside its polygon every record gets its centre line as a GDS `PATH`
(`records/centerline_paths.py`, decision 0018), when
`RealizationOptions.centerline_layer` names a layer; the flow names
`routing_layers.CENTERLINE_LAYER`, (201, 0), unless `--centerline-paths
false` (`OutputOptions.write_centerline_paths`), and a session called
directly writes none unless asked. The points of a path are the grid line
of the record (`grid_points` of its stored points, whole database units,
written as integers), so the length of the path is the record's
`total_length_um`; its width is the route width and its ends are flush.
Property 0 of a path is the net's name, property 1 the number of the
piece from 0: a line of more than `GDS_MAX_VERTEX_COUNT` (4000) points is
written as several paths, each beginning with the last point of the one
before, because KLayout writes a path as one record of any length and
reads one of more than 4000 points back with a warning or not at all. A
reader joins the pieces before it widens or measures (the union of flush
pieces lacks a wedge at a cut inside an arc). Every routed net gets its
path, matched or not, with a meander or without; a net through a
crossing gets one path that runs through the crossing, while its polygon
is cut at the footprint. With pre-placed crossing grids a net through a
grid is two records, `<net>__from_grid` and `<net>__to_grid`, and gets
two paths under those names: property 0 is the name of the record, which
is the net's name wherever a net is one record. A record whose line is one point on the grid, a
route width that is no whole number of database units and a path layer
equal to the route layer end the realization with an error. The layer is
in no obstacle list (`routing_layers.py`, `records/obstacle_config.py`)
and the photonic verification reads the routes from the records and the
obstacles from those lists, so no stage takes a path for a waveguide. A
circuit that draws on (201, 0) itself is refused before routing while the
paths are on (`routing/api.py::route_match_and_realize`,
`CircuitError`). The checks of the written file read the paths (2.14).

**Why this way.** The file carries the centre line because a check that
reads polygons cannot be tighter than tens of nanometres: on
`cascade_16_folded` the polygon sides of the longest net differ from the
rounded line by 38 nm (quoted from
[decision 0018](adr/0018-the-booked-length-is-the-length-of-the-written-centre-line.md)).
Not taken: rounding before the length is booked without a layer (the
file could still be read from the polygon sides only), and changing
nothing (a check to 0.1 um). The polygon is drawn from the stored points
and not from the grid points because the second needs a change of the
kernel and moves pinned lengths; it is put off as a step of its own
([decision 0020](adr/0020-the-grid-length-is-booked-now-and-the-polygons-follow-later.md)).

### 2.13 Path-length matching (PLM)

`routing/api.py::route_match_and_realize` (the boundary the flow's optical
stage, `flow_optical.py`, calls) continues after the session's `run`, with
the session still open (2.12), when `--path-length-matching true`:

1. `plm/path_length_graph.py` builds the directed graph of the schematic,
   oriented along the light from the benchmark's `input` nodes
   (`port_roles.py` names each generic component's input-side ports; a
   benchmark extends it with `INPUT_PORTS_BY_COMPONENT`), and turns the
   routed lengths into arrivals and the missing length per edge.
2. `plm/path_length_requirements.py` computes the requirements (which edge
   needs how much, per matching group and, with `--path-length-match-outputs
   true`, at the outputs) and the delay-insertion candidates upstream of a
   requiring edge, found by structure.
3. `plm/meander_planning.py` turns that into one request for one
   `MeanderPlanner` (`crates/router-py/src/meander_py.rs`): `register` /
   `register_geometries` once, `plan_in_order` once. Rust (`src/meander/plan.rs`,
   `plan_registered_requirements_in_order`) decides every plan in one
   ordered pass (below); `src/meander/geometry.rs` is
   the analytic comb, `src/meander/search.rs` the obstacle-aware placement.
   The box the placement checks free, reports as `selected_box` and
   reserves (`selected_grid_rect`) is as long as the comb is wide and
   deeper than the comb by `GRID_CLOSING_ROOM_UM` (0.032 um, defined in
   `search.rs`): the tip of a U-turn can be moved away from the run by
   that much and stays inside what was checked. The plan names the comb's
   legs (`leg_point_indices`: per leg, the indices of its two end points
   in the plan's points; a leg ends on the point at which the next arc
   begins).

   Which comb the placement takes for a length on a net (design note
   0011, slice R2; `CombSearch` in `search.rs`). Every number of U-turns
   the net is allowed gives the length at one amplitude
   (`fill_box_multi_bump_footprints` in `geometry.rs`); those within the
   height limit are tried from the fewest U-turns, which is the deepest
   comb, to the most, each beside the straights longest first and on the
   left side before the right, and the first place where the comb plans
   is taken. So the comb has the fewest U-turns for which a place is
   found over all straights and both sides, at the exact amplitude the
   length needs; no list of depths is involved. Every comb is checked
   beside every straight and side by the strip check; the search reads
   nothing from the room report. A number of U-turns whose amplitude
   lies on a limit and misses the length there has no comb: it counts
   as one failed planning and the search goes on to the next number.
   The search is run per endpoint inset, the
   largest first, and the first inset that plans ends it: fewest U-turns
   holds within one inset.

   The one ordered pass (design note 0011, slice R3). The request names
   every requirement with its ways: the delay-insertion candidates, each
   with its nets, the most it adds and the requirement edges it serves.
   The pass reads the room report once, before its first comb. The slack
   of a requirement is, for its best way, the least over the way's nets
   of what one comb adds to the net less what the way asks of it; a
   requirement no way of which has room for one comb has a negative
   slack. The requirements are taken by slack, the least first, then the
   larger need, then what names the net (`edge_identity`), and by their
   place in the list only when all that is equal. A requirement goes
   through the endpoint insets from the largest on and asks its ways in
   their order at each; the first way that plans ends it, so a later way
   at an earlier inset is taken before the first way at a later inset; the nets of a way are planned
   by their margin, the least first. A planned comb is reserved for
   everything after it. A place whose strip the room report shows as
   held by a net that still waits for a comb (a net in a way of a
   requirement not yet taken, or a later net of the same way) is tried
   after the other places of the same number of U-turns; it is still
   taken before a comb with more U-turns. A net that is asked again (a way that serves
   several requirements is credited to each; a net upstream of several
   requirements adds up) is planned for its total with its own comb left
   out, and carries the new comb when the way plans; so a net carries one
   comb, of the total, placed where the total fits. What is not planned
   ends as `no_candidate`: there is no second pass, no retry edge by edge
   and no split of a length over several straights of a net. Python
   commits the combs the nets carry when the pass ends and books the
   report in the order the requirements were handed over.

   The room report (`src/meander/room.rs`, `registered_room`; design note
   0011, slice R1) is read by the pass, from the routes and
   the fixed obstacles, for every net that may take a requirement's
   length: the requirement's own net and the nets of its candidates. Per
   straight run that is long enough for the narrowest comb and per side
   it holds

   * the two ends of the run, which locate the strip;
   * the free depth: how deep the strip beside the run may be so that the
     strip check still leaves a stretch for the narrowest comb, and who
     holds the cells that end it (`free_depth_holders`);
   * one comb that is accepted there with an amplitude within
     `max_meander_height_um`, and what keeps it from being deeper
     (`comb_holders`): the limit alone when the comb's amplitude is the
     limit, so that no net is named where none is at fault, else who
     holds the cells just beyond the comb;
   * one comb that is accepted without that limit.

   A holder is another route (an open cell of it, or a cell it shares,
   read from `shared_route_cells`), a fixed obstacle, the box of a
   meander planned before, or the edge of the grid; it is decided cell by
   cell. Nothing is named for what bounds a comb along the run.

   It is not a second model of the occupancy. The free stretches come
   from `projected_free_interval_segments`, the strip check of the
   search, asked at the deepest strip of each row of cells. Every comb the
   report names is the one `search_accepts_on_run` selected, which
   is the search's own step for one run and one comb (strip check, box
   check, analytic plan of the exact length); its length, amplitude and
   U-turns are those of the step's plan. The width of the narrowest comb,
   the smallest amplitude and the number of U-turns a stretch takes are
   computed by `geometry.rs`, where the planner computes them.

   What a reported length is, and what it is not. It is the length of
   ONE comb that the acceptance step takes when it is asked for that
   length at that depth, read before any comb of the run is planned. So:

   * One comb adds at least this much. Per row of cells the report asks
     for the deepest amplitude with the most U-turns the longest free
     stretch takes (short of the row's deepest by at most 1e-7 um per
     leg, `ROOM_LEVEL_MARGIN_UM`), the longest first, and reports the
     first that is accepted. When the step refuses a comb, a comb with
     fewer U-turns in the same row is not asked for. On `heater_s_mod`
     and `cascade_16_diagonal` no comb was refused (2026-12-15).
   * It is not what the net can take. Several combs on one net add more;
     design note 0011, section 3.1, defines the room "in one comb and in
     several", and the figure for several is not built. On `heater_s_mod`
     7 of the 28 requirements, and on `cascade_16_diagonal` 15 of 64, are
     planned although they ask for more than one comb adds to their own
     net: the length goes to a net upstream.
   * It does not say what is left after the combs of other requirements:
     it is read before any is planned.
   * Asked for exactly a reported length on the same occupancy, the
     search places a comb: the reported one, unless one with fewer
     U-turns or a place earlier in its order takes the length
     (`test_the_planner_places_a_reported_comb_below_the_height_limit`
     in `tests/test_meander_room.py`; before slice R2 the search tried a
     fixed list of depths and missed that comb). For a shorter length
     the report does not say so: the comb of that length can need an
     amplitude the strip does not take.

   The report plans nothing and reserves nothing, and no plan reads it.
   Measured 2026-12-15: 0.04 s on `heater_s_mod` and 0.37 s on
   `cascade_16_diagonal`, of a matching phase of 0.49 s and 1.58 s
   without it; being under half of the phase, it is read in every
   matching run.
4. A planned meander is spliced into the centerline of its record
   (`with_meander` in `records/route_records.py`: the plan's run of points
   is replaced by the comb's, a repeated point dropped, and the line is
   stored through `with_centerline`). The plan kept on the record
   (`meander_auto_plan`) says where the comb is in that line, as indices
   into it: `replaced_run_point_indices` and `leg_point_indices`, the
   kernel's indices moved by `meander_point_indices`, which follows the
   points the splice drops; the harness holds every leg against the line
   (`matching.leg_not_named`, `matching.leg_not_across_the_run`,
   `matching.leg_too_short`). The matched record's
   `total_length_um` is the length on the grid of the line that is drawn,
   the meander included; the routed length before the meander is the
   analysis's `routed_length_um` of the edge. A record takes one meander:
   a second plan for a record that carries one is refused, in
   `with_meander` and in the planner context's commit.
5. The groups are closed on the grid (`plm/grid_closing.py`,
   `close_groups_on_the_grid`, called between the planning and the
   acceptance). The kernel plans a comb for a requested extra length on
   its float model; the length of the line on the grid differs from the
   request by the rounding of its points (up to 8.8 nm per net on the
   thirteen matching circuits). The pass walks the entries of the report
   in their order. An entry that planned a meander and is not satisfied
   through another entry is measured against its group, on the realized
   arrivals the acceptance computes (`realized_arrivals`): the nets into
   the node its edge enters, or the outputs of its scope; the target is
   the latest arrival among the members without a requirement, or the
   latest of all when every member has one. The difference is applied as
   a *tip move* to every planned edge of the entry (a requirement met on a
   bundle of edges upstream moves them alike): the points of one U-turn
   of the comb, from the far end of one leg to the far end of the next
   (`leg_point_indices`), are translated by `k` whole database units
   along the legs. Two legs change by `k`, the arcs keep their shape, and
   the length on the grid changes by exactly `2 k` units; no other move
   is made, so a net lands within one unit of its target. A move that
   would take a point out of the plan's `selected_box` or leave a leg
   under the plan's `min_straight_um` is an error that names the net
   (`GridClosingError`); of the U-turns with room, the one whose shorter
   leg is the longest takes the move. The walk is repeated until one
   moves nothing, and a group that still moves after 8 walks is an error
   with its name. Measured 2026-12-14 on the thirteen circuits: one or two
   walks, at most 19 of 57 nets moved, tip moves of at most 6 units, no
   move refused, at most 0.65 s; the largest spread left is 0.994 nm in
   a group and 1.919 nm over the outputs. The moved records are written through `with_centerline`, and
   the report's extra per physical edge (`realized_extra_by_edge`) and its
   physical totals are read from the records: the record's length less
   the analysis's routed length (the harness holds it,
   `matching.extra_not_the_report`, and that the extra stays within the
   closing room of the request, `matching.extra_not_the_request`). The
   SUMMARY's `meander_inserted_um` stays the sum of the credited requests.
6. The report is a
   `MeanderInsertionReport` of `MeanderEdgeReport`s, stored in the GDS meta
   info as `meander_insertion_report`. It holds the room report as
   `room` (`MeanderRoomReport`, booked by net in `plm/meander_room.py`):
   the smallest comb (the straight it replaces, the depth of strip it
   needs, the length it adds), the limit on the amplitude, and per net
   its longest straight, the two lengths one comb adds at least
   (`one_comb_extra_um`, `one_comb_extra_without_height_limit_um`: the
   longest comb of its strips, not what the net can take, see step 3) and
   its strips, each with the two ends of its straight, its free depth,
   its two combs (`MeanderRoomComb`: length, amplitude, U-turns) and the
   names of its holders. `plm/meander_room.py` refuses an answer of the
   kernel that is not that of the request or that names a holder it does
   not know. `plm/path_length_diagnostics.py` and
   `flow_plm.py` check acceptance: a group's realized spread, on the grid
   lengths, is at most 2 nm, the limit included
   (`REALIZED_PATH_LENGTH_TOLERANCE_UM`; a spread may read 1e-6 um more,
   the float noise of a difference of two sums,
   `REALIZED_SPREAD_FLOAT_ALLOWANCE_UM`). Two database units, because a
   tip move reaches even changes only: two nets that are each within one
   unit of a target are within two of each other. Groups a benchmark declares unmatched on purpose
   (`--path-length-declared-unmatched-groups`, decision 11 of 2026-11-05) are
   reported (`plm_over_tolerance` in the SUMMARY) instead of failing the run;
   a residual in any other group fails it, before the layout is drawn:
   `routing/api.py` raises `MatchingFailedError`
   (`plm/matching_failure.py`), which carries the analysis, the report
   and the claim (`room_claim`). The claim is what the rule of
   `plm/room_claim.py` names for
   [decision 0021](adr/0021-the-matching-may-claim-room-back-from-the-routing.md):
   for every requirement without a plan whose slack is below zero (no
   way has a net with one comb for what is asked; the planner keeps the
   slack on such a requirement), in a group that is not declared
   unmatched, the net itself, the nets that hold the strips beside its
   straights (the room report gives a holder that is a net by its key
   too) and the other nets that enter the node it enters. The
   requirements stand by need, the larger first, then by
   `edge_identity`, and a net is named once; more than twelve nets
   (`MAX_CLAIM_NETS`, the number of the crossing repair, not measured
   for a claim) are named and marked as over the bound. A requirement
   with room on a way makes no claim. The group of a requirement is
   found by the net's `edge_identity`, not by its name
   (`group_by_failed_edge`). What the rule does not name it says per
   requirement, so that an empty list is not read as "none": `room_read`
   is false when the room report has no entry for the net (its holders
   are then unknown), and `partners_named` is false for a net that
   enters an output of the circuit alone, whose group is the other
   outputs: the rule leaves them out (an outputs group can be sixteen
   nets), which is narrower than the "group partner" of decision 0021
   (design note 0011, 3.2). The log line says both.
   The rule routes nothing. The rounds that act on the claim are
   `plm/claim_rounds.py::match_with_room_claims`, called by
   `routing/api.py::_match_with_room_claims` with the matching and the
   reroute of the open session (2.12) as two callables, for at most
   `--path-length-claim-rounds` rounds (`path_length_claim_rounds`, 0 to
   3; the default is 3, and at 0 the first failure ends the run as it
   is). A round takes the claim of the failure that is left, has
   its nets ripped up and routed again together, in the claim's order
   (the named second way `plm.room_claim`, counted per round), and
   matches again from scratch on the new records: analysis,
   requirements, planner with its room report, closing on the grid,
   acceptance. A round must lower the number of nets that keep a
   residual in a group that is not declared unmatched
   (`MatchingFailedError.unmet_count`). The loop ends matched; or
   without a further round when the failure names no claim, the claim
   is over the bound of twelve nets, the session routes no net again
   (crossings on) or the bound of rounds is reached; or with a round
   that fails: its batch did not route every net, every net came back
   on the line it had (the matching is then not run again), or the
   matching after it left as many nets unmet or more. The run then ends
   by the failure of the last matching that was not worse than the one
   before it (the first, when no round lowered the count), with the
   rounds as `MatchingFailedError.claim_rounds` and as a paragraph of
   its text after the planner's reasons. Nothing is restored after a
   failed round: the session holds the routes of that round, and the
   run ends there without a layout. A matching after a round that
   raises another error (`GridClosingError`) ends the run by that error
   with the paragraph of the rounds added to its text. Every round is one line of the log;
   a run that made a round has them as the entry `room_claims` of
   `path_length_analysis` (in the GDS meta info of a matched run and in
   the report of a failed one), and a run that made none has no such
   entry. The SUMMARY line has no field for the rounds. The timings of
   the matchings are added up over the rounds and the reroutes are
   `path_length_claim_reroute`; the static map of the meander planning
   is built again for every matching.
   Its text (`failed_matching_text`) names the groups and then says what
   the room report measured for each requirement without a plan
   (`room_lines_of_failed_requirements`): the group, the need, and per way
   the planner tried (the net itself or nets upstream; the planner keeps
   them on the requirement as `MeanderCandidateRequest`, which the GDS
   meta info does not carry) what was asked of each net, that one comb
   adds "at least" so much to it, each strip by the two ends of its
   straight, and who holds it: a net by its name, anything else in words
   ("a component or a kept-free area"; the kernel gives the kind, not the
   component; the names of the kinds are written once, in
   `plm/meander_room.py`). A way is one the planner tried: a
   candidate that was asked at the requirement's turn. For a requirement without a recorded way the net itself is
   described and no way is named. The ways stand by how close one comb per net comes to what
   was asked, so a way in which every net reads enough is first, and each
   way ends with what its figures come to: the net that reads less, or
   that every net reads enough and the plan failed all the same. That can
   be, because the figure was read before the first meander was planned
   and a meander planned since can hold the room, and because the figure
   is that of the strip's longest comb: a shorter length can need a comb
   of another height than the strip takes. The text says so and does not
   say that there is no room. A
   comb whose bound is the
   height limit names the limit and what was read without it (a height
   and a length), and promises nothing of a raised limit: before slice R2
   of design note 0011, when the planner tried a list of heights, each of
   the four heights read on `cascade_16_folded_compact` at pitch 700 left
   the run failing (measured 2026-12-15); with the exact amplitude no
   run with a raised limit has been made. The closing advice names
   what a user of the tool can change: the placement of the components a
   named net connects, the order of the nets in the circuit, a larger chip
   or pitch, or the declaration of the group as unmatched. The text
   describes the first 3 requirements, the 3 closest ways of each and 2
   strips of a net, names a way of an earlier requirement without
   describing it again, counts the rest, gives the planner's own reason
   per requirement last and names the file with the whole report. An
   error while the room is put into words leaves a line in its place and
   a warning in the log (the named second way
   `plm.failure_room_not_worded`); the failure keeps its text. How such a
   run ends is in 2.16. Path-length matching with the
   crossing-aware search on is not a supported combination (decision 10):
   every stable configuration runs crossings off, and the flow warns when
   both are requested.

A run with matching checks the written file twice over one view: its
lengths and its circuit (2.14).

The timers and per-candidate attempts (`MeanderPlanningProfile`) exist only
under `--debug-meanders`; no SUMMARY token or acceptance decision depends on
that flag.

### 2.14 Photonic verification

`flow_verification.py` runs the verifiers on the realized geometry:
`verify/photonic_verification.py` (on the realized polygons, with klayout
and shapely: cross-net waveguide overlaps, waveguide-obstacle overlaps,
crossing-component overlaps, routes outside the chip, self-intersections,
missing, extra or duplicate route records, endpoint-correction errors) and
the crossing report (`crossings/crossing_verification_report.py`). The JSON
reports go to `build/verification/<benchmark>_{photonic,crossing}_verification.json`;
their error count is the SUMMARY's `verifier_errors`. A failing verification
does not write the GDS unless the setting
`write_gds_on_photonic_verification_failure` is set. The two checks of
a net's own line (outside the chip, self-intersection) read the record's
centerline, which holds the meander of a matched net. The
self-intersection check accepts a line that GEOS finds simple and asks
its rule (adjacent segments and a touch of two segment ends are
permitted) only of the pairs of segments whose boxes overlap, found in
an R-tree: a meandered line is tens of thousands of points. What
of this is measured on geometry and what is read from the router's own
data is listed in `PURPOSE.md` section 2.

The check of waveguide-obstacle overlaps knows whose shape a route lies
on. The owners are the top-level instances of the layout without routes,
by name. A shape drawn in the top cell is no port's: it has no owner, or,
in a circuit read from a GDS, the instance `shapes_of_the_top_cell` that
the reader makes of such shapes (`circuits/gds_source.py`) and that has
no port. A route may cover a shape
of an obstacle layer in a legal crossing region, and inside the window
around one of its two ports where the shape belongs to the instance of
that port: the waveguide the route continues, the heater it leaves from
under. The window is a square around the port centre; its half side is
the larger of the route width and the grid size on the route layer and
`port_obstacle_exemption_radius_um` (25 um) on every other obstacle
layer. A shape of another instance inside the window is not legal (a
waveguide 2 um in front of a port, issue 179; metal drawn in the top
cell over a component and reaching past its port), and neither is anything
inside the window of a port whose instance name the layout does not hold.
What a route covers beyond that on one layer is a
`waveguide_obstacle_overlap` when it is more than
`min_obstacle_overlap_area_um2`, 0.01 um2: on 23 public circuits in their
default configuration, 2,761 nets, no route needed any such area (measured
on `main` at b4511b92 on 2026-12-14), the smallest wrong clip found by
hand was 0.125 um2, and the margin is for slivers of polygon rounding. The
threshold holds for all a route covers of one layer together. The check
measures overlap, not distance: a route that passes a foreign shape
without touching it is not an issue of this check. The issue's details name the instances
touched (`obstacle_instances`), the layer, the area and the box. Run on a
routed layout alone (`unrouted_layout` not given), the check reads the
owners from the routed layout and leaves out the route layer, which holds
the routes themselves.

The distance is measured apart from that, in every run that has the
layout without routes: edge to edge on the route layer, between each
route and the shapes of every instance that is foreign to it in the sense
above. The route's own two instances are exempt everywhere, and so is an
instance whose shapes the route covers in legal crossing regions only;
crossing components are not in that layout; pre-placed tiles are, as
instances (the flow hands the verifier the layout with the tiles), and
are measured like any other; a shape
drawn in the top cell without an instance is not measured. The search is
exact and not limited to a window (at most 0.2 s per run on six public
circuits). The report's `metrics` carry the smallest distance of the run
with its net and instance (`smallest_foreign_distance_um`, `..._net`,
`..._instance`; null without a foreign shape) and the resolved
`waveguide_clearance_um`. A route closer than that number to an instance
is a `waveguide_foreign_distance` issue of severity warning, one per net
and instance, printed on standard error as a line `WARNING: ...` and
counted in `verifier_warnings`; at 0.0 nothing falls short. It is a
warning and not an error: the search can route closer to a foreign shape
than the number where it had a choice (`cascade_8_compact`, at 3.0 um,
has one net 2.524 um from a foreign MMI), and a distance the placement
forces stays a warning by the decision of 2026-12-22 recorded on issue
187 (2.8 lists what is open). Before the search a port is refused for an
overlap only, never for a distance (2.8); the area of an overlap in um2
and its comparison with `min_obstacle_overlap_area_um2` are
`gds/obstacle_overlap.py` for the verifier and for that refusal, and
the threshold is one constant there (`VerificationChecks` gives it as a
property, not as a field a caller could set apart from the hand-off).
The owner of a shape is read once for both (`gds/instance_shapes.py`):
a shape is transformed by the placement of its instance and the
placements below it together and rounded to the database unit once,
which is the shape `Component.get_polygons` gives. Transformed in two
steps, as before issue 187, a shape comes out up to 1 dbu beside that
where the top-level instance and a placement below it are both at an
angle that is no multiple of 90 degrees (and, with one of them at such
a multiple, at a corner that falls on half a database unit in the cell
of the instance). A foreign instance at 315 degrees whose cell holds a
rectangle at 30 degrees, 3 um beside a route at a clearance of 3 um,
was measured at 3.000 um without a warning and is at 2.999 um with one
`waveguide_foreign_distance` warning. No public benchmark and no
generated circuit of the pin has a top-level instance at such an angle
(50 and 62 circuits).

`verify/gds_lengths.py` measures the length of every net in a written
GDS, from the file and the circuit's nets alone (design note
[0010](design/0010-a-yardstick-for-path-length-matching.md), sections
3.1 and 3.1a). Its view of a file (`GdsFileView`) holds the ports of the
top cell's instances, the merged polygons of the route layer and, per
name, the paths of the layer `CENTERLINE_LAYER` joined into one line of
integer points (the pieces in the order of property 1; names whose
pieces are not the numbers from 0 once each, do not join or differ in
width carry the reason instead, as does a name the file holds two paths
of). What a file is measured from is decided per file (`has_paths`):

- **A file with paths.** The length of a net is the sum over the points
  of the path that has its name, times the database unit
  (`NetLength.measure == "path"`); the path has to end at the net's two
  ports, to 1 nm per axis. A net whose path is missing, broken or ends
  beside a port is not measured and is not read from the polygon
  instead. `net_drawing` compares the drawing with the path: the polygon
  that ends at the two ports, XOR the path widened to its own width with
  flush ends, shrunk by one database unit, has to be empty (equal to
  under 2 nm); a path of another width than the polygon has at the
  ports is unequal. A net through a crossing component has a whole path
  and a polygon cut at the component; the file shows it by two polygons
  at the net's two ports that each end at a port of an instance that is
  no end of the net, and such a net is measured and its drawing "not
  checked", with the instances named.
- **A file without paths** (`--centerline-paths false`, or another
  tool's file). The polygon of a net is the merged polygon that ends at
  its two ports, and its length is the mean of its two side lengths
  (`measure == "sides"`). A polygon that is more than one strip (a third
  end, a hole, an area that is not the strip's) and a net drawn in
  pieces through a crossing component are not measured, with the
  reason. No drawing is checked.

With pre-placed crossing grids a net through a grid is several records
and several paths (`<net>__to_grid`, `<net>__via<i>`, `<net>__from_grid`)
and the file holds no line for the way through a tile: the net is not
measured, and `grid_pieces` finds the two ports of each piece by their
place in the file (the first and the last piece have to end at a port of
the net), after which a piece is measured and checked like a net.

The command `python -m photonic_router lengths <circuit> <gds file>`
prints both measures (`report_net_lengths`).

**The check of the lengths in the written file** (`verify/gds_length_check.py`, called by
`flow_gds_check.check_written_gds`; decision
[0015](adr/0015-the-written-gds-is-checked-in-every-matching-run.md)).
A run with path-length matching that writes a GDS reads the file back
from disk after it is written and makes four statements on it (the file
is read once, for this check and for the check of the circuit below):

1. Every net of the circuit as it was routed is measured (`net_length`).
2. The length of the file is the length the record of the net books
   (`total_length_um`), to `RECORD_LENGTH_TOLERANCE_UM`, 1e-6 um: the
   two are the same sum over the same integer points.
3. The arrivals are walked again with the lengths of the file
   (`plm.path_length_diagnostics.arrivals_with_net_lengths`, the walk
   `realized_arrivals` of the acceptance makes, here with a whole length
   per net and no routed length of the analysis), and the spread of every
   node with two or more incoming nets, and of the outputs of one scope
   when they are matched (the widest scope is reported, under the name
   `output_arrivals`), is judged by the predicate of the acceptance
   (`realized_spread_within_tolerance`: 2 nm, the limit included). A
   group the benchmark declares unmatched is counted and shown and does
   not fail.
4. The drawing of every net is its path (`net_drawing`). A net through a
   crossing component is counted as not checked and does not fail.

Of the run the check takes the schematic (which two ports a net joins),
the graph of the matching (`routing.products.MatchedLengths`, handed on
in `RouteRustPipelineResult.matched`), the declared groups, the scope of
the outputs, and the booked length per net for statement 2. A net that
is not measured fails the check, and the spreads are then not recomputed
(a second failure says so). A file that cannot be read fails it too.

A file without paths is measured from the polygon sides; the check
takes the fallback `verify.lengths_from_polygon_sides` and says
`measure=sides`. Statement 2 is then held to 5 nm + 5 ppm of the booked
length (`SIDES_LENGTH_TOLERANCE_UM`, `SIDES_LENGTH_TOLERANCE_PART`; note
0010, section 3.3), statement 3 is **reported and not judged**
(`spreads=reported_not_judged`: the sides give a group to tens of
nanometres, and no tolerance is decided for that case), and statement 4
is not made. A file without paths of a run that wrote them
(`options.output.write_centerline_paths`) fails the check, so that a
lost layer does not turn it into the weaker one unseen.

The result is one line of the log,

```text
gds length check: passed=... nets=... measured=... groups=... largest_spread_um=...
output_spread_um=... spreads=judged over_tolerance=... declared_unmatched=...
largest_length_difference_um=... drawings_equal=... drawings_unequal=...
drawings_not_checked=... measure=path failures=... gds_length_check_s=...
```

(one line in the output; `groups` counts the matching groups without the
outputs, `over_tolerance` the groups and the outputs over the tolerance,
the declared ones included), a warning per failure, the report
`build/verification/<benchmark>_gds_verification.json` (key `lengths`:
`summary` with the counts, `failures`, `times_s`, and one entry per
group and per net under `groups` and `nets`), the entry
`gds_length_check` of the layout's info in memory (the file is written
before the check, so it does not hold it), and
`RoutingFlowStats.gds_length_failures`, which the verdict reads, with
`RoutingFlowStats.gds_measured_spread_um`
(`GdsLengthCheck.largest_judged_spread_um`); the SUMMARY line prints the
two as `gds_length_errors` and `plm_measured_spread_um` (2.16).
A run with matching that writes no file logs `gds length check: not run
(...)` with the reason: the layout was shown (`--show-klayout`), or the
run ended by an error before the GDS (a failed photonic verification, a
group that is not matched, a net without a route).

Measured on the thirteen matching circuits (2026-12-15, one run each):
the check takes 0.3 s of a run of 4 s on `cascade_8_compact` and 3.6 s
of 24 s on `cascade_16_folded` (8.3 MB), 5 to 16 % of a run; half
of it is the comparison of the drawings and the rest reading and merging
the file. Measuring by path and walking the arrivals take under 0.1 s.
Since the file is read once for both checks (2026-12-16) the read is
counted with the check of the circuit and no longer here: 0.16 s on
`cascade_8_compact` and 0.30 s on `heater_s_mod`. The time
is the last field of the line (`gds_length_check_s`), the entry
`gds_length_check` of `RoutingFlowStats.step_times_s`, and a cell of
`scripts/results/plm_table.py` beside `plm_phase_s`, for information and
not compared. What the table does compare of the check
(`docs/plm_baseline.json`, the PLM gate of 8.1): `gds_length_errors` and
`measure` exactly, and the largest spread of a group and of the outputs
measured in the file (`measured_group_spread_um`,
`measured_output_spread_um`, read from the line) to 1e-6 um.

**Why this way.** The written file is checked in every run with matching
because the acceptance compares booked lengths with booked lengths. Not
taken: the check in the gates and the logic harness only (a run outside
the gates would keep a verdict that rests on booked lengths), and a flag
that is off by default (the check would be missing where nobody thinks
of it)
([decision 0015](adr/0015-the-written-gds-is-checked-in-every-matching-run.md)).
The verifier takes the polygon of a record straight from the kernel and
not through a scratch component: that round trip was 12 s of 26 s on
Benes 64x64 with the tile router (measured 2026-09-25, quoted from the
comment at `_realized_record_region` in `verify/photonic_verification.py`).

**The check of the circuit in the written file** (`verify/gds_connectivity.py`,
called by `flow_gds_check.check_written_gds`; decision
[0023](adr/0023-the-circuit-is-checked-in-every-written-gds.md)).
Every run that writes a GDS makes it, with or without matching, on the
view of the file the length check reads; the command
`python -m photonic_router connectivity <circuit> <gds file>`
(`report_connectivity`; exit 0, 1 for a finding, 2 for a file or circuit
that cannot be read; last line `CONNECTIVITY ...`) makes it on any file. It takes of the
circuit the two ports of each net and the instance names, and everything
else from the file through the same `GdsFileView`; a named instance the
circuit does not name is an *added instance* (a crossing component, a
tile, a bend or a straight piece between tiles). `check_connectivity`
makes three statements, each finding a
`FileFinding` of `GdsConnectivityCheck`:

- **Connectivity** (`not_connected`): from a net's first port one merged
  route polygon after the other is one strip between two port places,
  and the walk passes an added instance from a port to the port straight
  across (opposite heading to 0.5 degree, at most 2 nm off the line)
  until it ends at the net's second port. A port with none straight
  across leads to the one other port of its instance that has none
  either: the two ports of a bend, and the bend in a tile whose other
  two ports are straight across. On every such way the instance's own
  shapes on the route layer, merged, must have one polygon with a cap at
  both ports (`instance_joins`), and a port carries one net. Where no
  route polygon ends at the port the walk leaves by, it goes on through
  the one added instance whose port abuts: the same place to 1 nm per
  axis, the opposite heading. A port with neither, or with both, is a
  finding. In a file with paths the polygons of the walk are the net's
  paths widened, less the strips between ports straight across, to
  2 nm; this covers the nets whose drawing the length check leaves
  unchecked, and no path may lie on a bend.
- **Crossings** (`meet_without_crossing`): one merged polygon that ends
  at ports of two nets, or, in a file with paths, an area two widened
  paths cover that is not inside an added instance both run through. A
  crossing is known by its ports that pair up straight across, not by a
  name. Which two of the ports of a crossing the instance joins inside
  is not read from its shapes: all its ports are on one polygon.
- **Overlaps** (`route_on_instance`, `route_shape_of_no_net`): a route
  on a shape of an instance, on any layer but the centre-line layer,
  that owns none of the net's ports and that the net does not run
  through; and a merged route polygon that belongs to no net.

A file without paths is checked from its polygons alone (`paths=no`).

For a circuit read from a GDS whose top cell draws on the route layer
itself, those shapes are part of the circuit as given: the check reads
them from the given file (`given_top_shapes`), sets aside each shape of
the result's top cell that is one of them, point for point, and treats
them as the foreign instance `shapes_of_the_top_cell`, so a route that
overlaps or touches one is a `route_on_instance` finding and every other
shape of the route layer is still a route polygon (a direction of
2026-12-16; a result written on another database unit than the given
file sets nothing aside; a given file that cannot be read any more or
has no single top cell leaves the check `not_checked`, with the reason).

In a run the check gets the circuit as the run was given it
(`Circuit.schematic`, before the pre-placed grids replace the design),
and no record of the routing: a net that was routed again and ends short
of its port is caught by the file. The length check beside it reads the
circuit as it was routed, since it compares with the lengths booked for
exactly those nets. The result is one line of the log,

```text
gds connectivity check: passed=... nets=... connected=... crossings=...
nets_through_a_crossing=... findings=... paths=... gds_connectivity_check_s=...
```

(one line in the output), a warning per finding
(`gds connectivity check: <kind>: <text>`), the report
`build/verification/<benchmark>_gds_verification.json` under the key
`connectivity` (`summary`, `findings`, `notes`, `times_s`, `nets`,
`crossings`; a run with matching has the key `lengths` beside it), and
`RoutingFlowStats.gds_connectivity_failures`, one line per finding,
which the verdict reads (2.16). The SUMMARY line has no field for it. A
file that cannot be read, and a circuit with a net that has no name or
no two ports, is the one finding `not_checked`. The check is not run,
and the log says `gds connectivity check: not run (...)` with the
reason, in three cases: the layout was shown (`--show-klayout`); the run
ended by an error after the circuit was read and before the GDS (a net
without a route, a refused result, a failed matching; a circuit that
cannot be read, and a GDS circuit whose tables have gaps for the
matching, end the run before the routing starts and without this
line); and the run was stopped after one
route for debugging (`debug_stop_after_route_index`), whose file holds
only the nets routed up to the stop and is no result (a direction of
2026-12-16: the photonic verification allows for the stop in the same
way, `gds_connectivity_failures` stays None, and no other setting turns
the check off). A run with `write_gds_on_photonic_verification_failure`
set whose verification failed writes its file and checks it like any
other; its verdict is `ok=no` by the verification. The time of the check, the read of the file
included, is the last field of the line and the entry
`gds_connectivity_check` of `RoutingFlowStats.step_times_s`; the entry
`gds_length_check` then holds the length check without the read.

Measured in runs (2026-12-16, one run each, no finding in any; the check
in seconds of the run in seconds): `benes_4x4_flat` 0.13 of 1.9
(discover), 0.6 (guided) and 0.7 (tiles); `benes_8x8_flat` 0.5 of 14.4,
2.3 and 2.7; `benes_16x16_flat` guided 2.2 of 32.6; `multiportmmi_8x8` 0.6 of 7.8, 4.7 and 3.2 (with tiles: 40
nets through 33 tiles and the bends and straight pieces between them);
`multiportmmi_16x16` with tiles 1.6 of 8.6; `heater_s_mod` 1.3 of 5.9;
`cascade_16_diagonal` with matching 2.2 of 22; `benes_32x32_flat` with
tiles (896 nets, 416 crossings) 12.3 of 37.7, of which 9.8 in the
overlaps; a circuit read from a GDS
(`docs/examples/own_gds`) 0.02 of 0.1; `benes_4x4_flat` written without
paths 0.11. Most of the time is the overlaps (one boolean per layer of
the file). Making the check cheaper is
[issue 202](https://github.com/hibenj/TUMPhotonicRouter/issues/202).

**Why this way.** Every run that writes a GDS is checked, not only a run
with matching, because the three statements need no matching and the
file is the result of every run
([decision 0023](adr/0023-the-circuit-is-checked-in-every-written-gds.md)).
Directions of 2026-12-16, not decisions: the SUMMARY line gets no field
(a field would move the pinned lines of eleven files for a number that
the verdict, its phrase and the log line already say); the check reads
the circuit as given; the file is read once for both checks.

### 2.15 Heater electrical routing: the heater-metal pipeline as stages

With `--electrical-routing true` (off by default; the files of thirteen
benchmarks, `heater_s_mod` and the twelve cascades, switch it on),
`flow_electrical.py::run_electrical_routing_step` calls
`electrical/route_electrical.py::route_electrical_heaters`, a literal
sequence of twelve stages, each
returning a frozen product from `electrical/types.py`:

| # | stage | module | product |
| --- | --- | --- | --- |
| 1 | terminal extraction | `terminal_extraction.py` | heater terminal pairs |
| 2 | electrical obstacle map | `obstacle_extraction.py`, `port_access.py` | `ElectricalObstacleMap` |
| 3 | common bus | `common_bus_router.py`, `column_trunks.py`, `bus_search.py` | `CommonBusRoutingResult` |
| 4 | bus trim | `common_bus_router.py` | trimmed bus |
| 5 | escape topology | `individual_topology.py` | `IndividualEscapeTopologyResult` |
| 6 | pad slots | `pad_slots.py` | `PadPlan` (6b trims the bus again to the pad plan) |
| 7 | pad-side reconciliation | `pad_side_reconciliation.py` | `PadSideReconciliation` |
| 8 | bus escape | `escape_router.py` | `CommonBusEscapeResult` |
| 9 | pad wires | `bundle_detail_router.py`, `river_routing.py`, `pad_wire_search.py` | `DetailedBundleRoutingResult` |
| 10 | metal realization | `metal_realization.py`, `rect_geometry.py` | routed `Component` |
| 11 | verification and metrics | `verification.py`, `net_geometry.py`, `metrics.py` | `ElectricalVerificationResult` |
| 12 | debug artifacts | `debug.py`, `debug_grid_svg.py`, `metal_snapshot_svg.py` | SVG paths |

A stage whose inputs are not ready is skipped (no heaters: return after
stage 2; no successful bus: no pad planning; no pad plan: no escape or pad
wires); stage 12 runs whenever there is a heater. The electrical router shares the grid
vocabulary with the optical side but not its kernel; the optical stages do
not import `photonic_router.electrical`. Its parameters are
`ElectricalRoutingConfig` (seven `--electrical-*` flags reach it).

### 2.16 GDS and the SUMMARY line

`flow_reporting.write_or_show_routed_layout` writes
`build/routed_<benchmark>.gds` (or opens KLayout with `--show-klayout`)
and returns the file it wrote. `build` here and in the other paths of
this document is the default of `OutputOptions.directory`
(`--output-dir`), the one directory a run writes into: the flow hands it
to every stage that writes (`FlowRun.output_directory`, the debug
directory of the routing session and its `output_dir` for the record of
the crossings), and no stage names `build` itself
(`routing.options.DEFAULT_OUTPUT_DIR`). The run then reads that file back once
and checks the circuit in it, and with path-length matching its lengths
as well (2.14).
The width of a route (0.5 um) and the layer of its polygons ((1, 0))
are said in one place, `routing_layers.ROUTE_WIDTH_UM` and `ROUTE_LAYER`;
the options of a run, the drawing, the verifier, the readers of the
written file, the optical obstacle layer, the tiles' width and the reader
of a GDS take them from there. Neither is a setting of a run. A test
changes the one place in a process of its own and routes a circuit of
another waveguide (`tests/e2e/test_another_waveguide_in_the_one_place.py`);
what does not follow is listed in issue 241 (the tiles' own pieces take
the cross-section `strip` of the active PDK, the crossing is gdsfactory's,
the heater and metal layers are a list).
The file holds the routes on (1, 0) and, unless `--centerline-paths
false`, the centre line of every net as paths on (201, 0) (2.12). For a
circuit read from a GDS the paths go into the user's file with the
polygons, as paths with their properties (`circuits/gds_result.py`),
and an instance the router added (a crossing component; with
pre-placed grids a tile, a bend or a straight piece; the wires and pads
of the electrical routing are polygons of the top cell) stands there as in the router's own file: with its name as
property 0 and the port records of its cell as meta info
(`kfactory:ports:<n>`), which the check of the circuit reads; the
user's own cells and instances get neither (a direction of 2026-12-16:
the writer was changed, not the rule of the check). An instance of the
user's file without a name stays without one; the reader
(`circuits/gds_source.py`) and the view of the written file
(`GdsFileView`) name it by one function,
`gds.instance_names.name_of_instance`: `<cell>_<x>_<y>` in database
units, with `_A<angle>` and `_M`, the name kfactory gives it. Two such
instances with one name are refused by the reader, and in a file the
check reports the net at them ("the file has two instances named
..."). A
file that holds a shape or a text on (201, 0) already ends the run there
with a `CircuitError` that names the layer and the switch. Every run, a failed one too, ends with one line from
`flow_stats.format_flow_summary_line`:

```text
SUMMARY benchmark=... ok=... nets=... failed_attempts=... detours=... verifier_errors=...
verifier_warnings=... plm_groups=... plm_over_tolerance=... meander_inserted_um=...
gds_length_errors=... plm_measured_spread_um=...
electrical_heaters=... electrical_pads=... electrical_failed_wires=... electrical_ok=... total_s=...
```

(one line in the output). A stage that did not run prints `-`, never a
guessed zero. `ok` is the verdict of the run (`flow_stats.run_is_ok`,
[decision 0006](adr/0006-the-verdict-of-a-run.md)): `no` when the run ended
by an error, when the photonic verification counted an error or did not
run although the run has nets, when path-length matching was asked for and
did not finish, when the check of the written GDS of a run with matching
found something that does not hold (2.14; the phrase of the verdict names
the first three nets or groups with their numbers and counts the rest),
when the check of the circuit in the written GDS has a finding (2.14;
`RoutingFlowStats.gds_connectivity_failures`, a part of its own, "the
written GDS does not hold the circuit: ..." with the first three
findings and the number of the rest; no field of the SUMMARY line,
[decision 0023](adr/0023-the-circuit-is-checked-in-every-written-gds.md)),
or when
electrical routing was asked for and its own verification did not pass. A
group declared unmatched does not enter. The check of the lengths in
the written file is no part of its own: "the path-length matching is in order" rests on
the booked acceptance and on the file
([decision 0015](adr/0015-the-written-gds-is-checked-in-every-matching-run.md)),
and the SUMMARY line shows it in two fields that enter no verdict of
their own: `gds_length_errors`, the number of failures of the check
(`len(RoutingFlowStats.gds_length_failures)`), and
`plm_measured_spread_um`, the largest spread measured in the file over
the matching groups and the matched outputs that are held to the
tolerance (`RoutingFlowStats.gds_measured_spread_um`, printed to 1e-6 um
as in the line `gds length check:` above it, which has the rest). A group
declared unmatched enters neither: it is no failure, its spread is left
out of the largest one, and it stays visible in `plm_over_tolerance` and
in `over_tolerance=` and `declared_unmatched=` of the line of the check.
For a file measured from the polygon sides the spread is the measured
number, reported and not judged. Both print `-` when the check did not
run (no matching, `--show-klayout`, a run that ended before the GDS);
the spread prints `-` too when no group is held to the tolerance. The
exit code follows the
field: a run that finishes without an error and is `ok=no` ends with
`run_result.RunNotInOrderError`, raised after the line is printed and the GDS is
written, and the two entry points (`routing_flow.py`, `python -m
photonic_router`, `python -m photonic_router.cli`) turn it into exit code
1 with one line on standard error (`cli.run_as_program`). A result the
crossing report or the photonic verification refuses before the GDS is
written (`flow_verification.ResultRefusedError`, 2.14) ends there the
same way. A circuit that
cannot be read as it was given (`circuits.CircuitError`) ends there with
exit code 2 and one line. So does a circuit that was read and says what
cannot be (its subclass `circuit_error.CircuitContentError`, a
`ValueError` too): a placement that says what is not read (2.2), a net
at an instance or a port the layout does not
have (`gds/route_gds.py`, with the net named by `routing/route_jobs.py`),
and a port that is an end of two links of the optical netlist
(`route_jobs.refuse_a_port_in_two_nets`, before the jobs are built). A
setting of `--set` that is not known or does not fit ends `cli.main` with
exit code 2 as well. A net that finds no route
(`routing.no_route.NoRouteError`) ends there with exit code 3 and its
message; when one of its ports faces
the chip edge without room to turn (the subclass `NoRoomAtChipEdgeError`)
the message names the port, the edge and the switch that adds room, and
when the bounding boxes of its two instances overlap it names the
overlap. An error of no named class is a defect: it keeps its
traceback, one line `internal error: <Type>: <message>` follows, and the
exit code is 70. The four codes are the constants `EXIT_...` of `cli.py`
([decision 0022](adr/0022-the-exit-codes-of-a-run.md)); which end an
error is, is sorted in one place, `run_result.end_of_error`, and
`cli.EXIT_CODE_OF` gives each end its code. A caller of
`route_benchmark` from Python gets the error itself in place of a
returned layout; `RunNotInOrderError` carries the layout as its
`routed_layout`. A caller of `run_benchmark` or `python_call.run_file` gets a
`run_result.RunResult` in every case, also for a circuit that cannot
be read and for a circuit file that raises (no run began then, and no
SUMMARY line is printed, by a name as by a path): its `end` is that
same sorting, `ok` and `summary` are the verdict and the fields of the
SUMMARY line (as the run printed it; of a line no stage filled when no
run began),
`error` is the error that ended the run as text (class name, message,
traceback) and `gds_file` the written file. The value holds no object
of the run, no layout and no exception with its frames, so it crosses
a process boundary; the error is logged in one line, a defect with its
traceback. The counters and timings of a run are not in it
([decision 0004](adr/0004-statistics-are-not-an-interface.md)). The
collector of a run (`options.stats`) is set back to an empty one when
the run begins.

A run whose path-length matching fails its acceptance ends by
`MatchingFailedError` (2.13), raised before the layout is drawn: no GDS is
written, because a layout without the meanders that are missing would
read as matched. `flow.route_circuit` reports it first
(`flow_plm.report_failed_path_length_matching`): `plm_groups` is counted
as for a matching that passed, `plm_over_tolerance` is the number of
groups the acceptance failed (the group of the outputs included, which
`plm_groups` does not count, so the second number can be the larger),
`meander_inserted_um` stays `-` because nothing was drawn, and
`gds_length_errors` and `plm_measured_spread_um` are `-` because no file
was written to check. The log has one line for the groups (how many
there are and which the acceptance failed, without an `over_tolerance=`
of another meaning beside it) and gives the planner's totals as a plan
that was not drawn. What the layout's info would have carried
(`path_length_analysis`, `meander_requirements`,
`meander_insertion_report` with the room report as `room`) is written
with the text of the failure, and with what the planner asked of each
candidate of a requirement without a plan (`candidate_requests`, which
the GDS meta info of no run carries) and the claim the rule names
(`room_claim`: its nets and, per requirement, the need, the slack, the
holders and the partners; null when the rule names none), to
`build/verification/<benchmark>_failed_matching.json`. The log names
the nets of the claim in one line that says no net is routed again, or,
when the rounds of the claim ran (2.13), that it is the claim they left. The line
`gds length check: not run (the run ended before a GDS was written)`
follows, then the SUMMARY line with `ok=no`. `cli.run_as_program` turns
the error into exit code 1 and its text on standard error, without a
traceback; a caller from Python gets the error with `analysis_info`,
`meander_report` and `report_file`. The text ends with
`No layout was written by this run.` and, when the routed GDS of an
earlier run lies where this run would have written its own
(`flow_reporting.routed_gds_file`), names that file as not this run's;
the file is left in place. An error of the reporting itself is logged as
a warning and the run still ends by the failure of the matching, with
what was reported until then (the named second way
`plm.failure_not_reported`). The
report file belongs to the run that failed: every run with path-length
matching removes the one of an earlier run when it starts
(`flow_plm.forget_failed_matching_report`), so it does not lie beside
the result of a later run that passes. `scripts/results/run_and_archive.sh`
copies it into the archive with the run log.

**Why this way.** The verdict is one field because a run said it with
four fields that had to be read together: a heater whose pad wire failed
gave `electrical_ok=no` and an exit code of 0. Not taken: keeping the
four as named parts (whoever reads one field still misses the other
three), and the exit code alone (a run that is read later from its log
has no exit code) ([decision 0006](adr/0006-the-verdict-of-a-run.md)).


### 2.17 What a stage does when it cannot do its work

What a stage guarantees to the next one is the list of statements of the
logic harness (section 8.1, one module per stage). This table adds the
other half: the second ways a stage has, each a named fallback of
`records/fallbacks.py`, and what ends the run. A stage has no other second
way; a case that is in neither column is a defect
([`PURPOSE.md`](PURPOSE.md) section 6).

| stage | statements (8.1) | second way, by its name | ends the run |
| --- | --- | --- | --- |
| reading (2.1, 2.2) | `reading.py` | none | a benchmark module that is missing, has no `build_schematic()` or returns no schematic; an instance without a placement, or a placement that says what is not read (2.2: no `x` or `y`, a place relative to another instance, a port of the instance as `port`, a shift, an edge); a circuit's `.toml` that is not valid TOML or holds a name at its top that is no table read for the circuit; for a GDS (`circuits/gds_source.py`, `circuits/declarations.py`): a file or a netlist that cannot be read as a circuit, and an entry of `[kinds]` or `[instances]` with an unknown key, a value of the wrong form, or a kind, an instance or a port the GDS does not have, and an `order` of `[nets]` that is not every net of two ports of the netlist once; for a placement file (`circuits/placement_file.py`): a file without `circuit`, an unknown key, a place without `x` or `y` or with an `x`, a `y` or a `rotation` that is no finite number or a `mirror` that is neither true nor false, an instance its circuit does not have, a name that is its circuit's or that of a circuit beside it, and a file that names a GDS or another placement file; a GDS circuit with path-length matching on whose tables have gaps (`flow.py`, the message lists the entries to add); a GDS circuit with a net at a port that is not optical, not 0.5 um wide or not on layer (1, 0) |
| placement analysis, pre-placed grids (2.3) | `crossing_plan.py` (demand) | `flow.standard_router`: a design outside the band model is routed by the standard router; `crossings.layer_to_router`: a layer without a feasible crossing structure keeps its nets for the router | a mixed run whose tiles and router crossings do not add up to the plan; a number of placed crossing components unequal to the number the structures expect (`flow.py`); a chosen structure that cannot be placed (a `ValueError` of `preplaced_crossing_grids.py`, for example lanes not ordered by their source rows or a planned crossing between two level lanes); a guided session whose design cannot be analysed (`crossing_plan_record.py`) |
| 1 obstacle map (2.4) | `obstacle_map.py` | none | the kernel extension is missing or too old |
| 2 router setup (2.5) | `router_setup.py` | none | the kernel extension is missing or too old |
| 3 to 5 route jobs, crossing plan, handoff (2.6 to 2.8) | `route_jobs.py`, `crossing_plan.py` (plan info) | none | a net at an instance or a port the layout does not have, and a port that is an end of two nets (`CircuitContentError`, exit code 2 and one line; 2.16); the nets with a port at which every realised route lies on a shape of a foreign instance, with the start of the route or with the fan-out stub, all in one error (`BlockedPortError`, a `NoRouteError`, `port ... blocked by ...`, exit code 3; 2.8); a net order that needs a plan when no plan was made; with crossings on and no half size given, a crossing component that the active PDK cannot build |
| 6 dispatch (2.9) | `routing.py` | inside the kernel the negotiated loop rips up and reroutes (section 5; that is the algorithm, not a fallback); `routing.full_grid_search`: the search on the full grid when the windows find no route, only with `routing_window_fallback_full_grid` | a net the loop gives up on ends the run by `NoRouteError` (`No route found`, exit code 3, one line), with the diagnostics and the failed log written first; when a port of that net faces the chip edge with fewer cells in front of it than the bend radius plus two, the error is its subclass `NoRoomAtChipEdgeError`: the same message plus the port, the edge, the room and the `--chip-add-*-um` switch; a `NoRouteError` that is neither that subclass nor the error of overlapping instances has, when the net's two ports face each other with a sideways offset below twice the bend radius in cells, one more line with the two ports, their distance, the offset, the smallest offset two bends make and the same switch |
| 7 records, endpoint correction (2.10) | `records.py` | `endpoint.checked_segment_rejected`: an end whose checked correction the kernel rejects keeps its baseline; `endpoint.pieces_inside_turns`: a route for which the chain of the checked correction finds no straight run is corrected by the kernel's second try, with the straight pieces inside and between its turns (per correction taken) | a checked correction that fails: the error is written on the record (`endpoint_correction_error`); the record of a net without a fan-out stub loses its line with it, and the realization stops the run on a record without a line (`records/polygon_realization.py`, exit code 70); a record that still has a line (a net with a fan-out stub keeps the line it had) is counted by the photonic verification as an error |
| 7b detour pass (2.10) | `records.py`: the stage `records` is reported after the pass | none | a re-routing batch that does not route every net the pass ripped up |
| 8 final repair (2.11) | `realized.py` (`illegal_crossing_left`) | `routing.final_crossing_repair`: up to twelve rounds of rip-up and reroute for illegal realized crossings | nothing here: what stays illegal goes to phase 9 |
| 9 realization (2.12) | `realized.py` | none | an illegal realized crossing that phase 8 left; a crossing component that the active PDK cannot build; for the centre-line paths (`records/centerline_paths.py`): a route width that is no whole number of database units, a record whose line is one point on the grid, a path layer equal to the route layer, and, before anything is routed, a circuit that draws on the layer of the paths itself (`routing/api.py`, `CircuitError`) |
| path-length matching (2.13) | `matching.py` | `plm.room_claim`: unless `--path-length-claim-rounds` is 0, a round that rips up and routes again the nets of the claim of a matching that failed for lack of room, and matches again (per round); for a matching that failed its acceptance, `plm.failure_room_not_worded`: the text of the failure with one line in place of the room, when the room cannot be put into words, and `plm.failure_not_reported`: the run ends by the failure without the rest of its report, when the reporting raises an error (2.16) | a residual over the tolerance in a group the benchmark did not declare unmatched (`MatchingFailedError`, before the layout is drawn: the run writes its report of the matching and no GDS, 2.16); in the closing on the grid (`grid_closing.py`, `GridClosingError`): no room for a tip move, a plan that does not describe its line, a group that does not settle in 8 walks; a layout that names no database unit (`file_grid.py`) |
| photonic verification (2.14) | the verifier itself | none | any error of the crossing report or of the photonic verification, before the GDS is written (unless the setting `write_gds_on_photonic_verification_failure` is set): `ResultRefusedError`, exit code 1 without a traceback |
| electrical routing (2.15) | `electrical.py` | `electrical.pad_wire_full_grid`: the full-grid search for a pad wire the channel router cannot place; a stage whose inputs are not ready is skipped | no routed component |
| check of the written GDS (2.14; with a written file: the circuit in every run, the lengths only with path-length matching) | none: the check is the statement | `verify.lengths_from_polygon_sides`: a file without centre-line paths is measured from the sides of its polygons, each net to 5 nm + 5 ppm, the spreads of the groups reported and not judged. A file without centre-line paths is checked for connectivity, crossings and overlaps from its polygons alone; the comparison of the drawing with the paths is then not made, and the check says `paths=no` (no fallback: the three statements are made) | nothing here: a net that is not measured, a length off its record, a group over the tolerance that is not declared unmatched, a drawing that is not its path, a net that is not connected, two nets that meet outside a crossing, a route on a foreign instance, a route shape of no net and a file that cannot be read are failures of the check, and the run ends `ok=no` (next row) |
| GDS, SUMMARY (2.16) | none | `output.flat_copies`: the GDS of a GDS circuit that cannot be written as the file with the routes added is the routed layout with its flat copies | a run that finished and is `ok=no`: `RunNotInOrderError`, after the SUMMARY line and the GDS; a failed run ends with its SUMMARY line too, and one whose matching failed with its matching fields filled and exit code 1 without a traceback; an error of no named class is a defect: traceback and exit code 70; a GDS circuit whose file holds a shape or a text on the layer of the centre-line paths while the run wrote paths (`circuits/gds_result.py`, `CircuitError`) |

The statements of 8.1 are tested by the harness and under
`--verify-stages`; a normal run does not test them and relies on the
photonic verification at the end.

Known gaps, as of 2026-12-01:

* The detour pass has no statement of its own: nothing says that a net it
  re-routed is not longer than before.
* A branch that is a second way without a name is not in this table and
  nothing finds it. Known ones are in the kernel, around a route whose
  centerline cannot be replayed from its primitives
  (`realized_centerline_for_route` in `src/engine/crossing_reservation.rs`
  falls back to the grid path, which six unit tests with hand-built routes
  rely on; after a commit, the registration of the crossing events and the
  list of crossed partners go on with the grid waypoints or with nothing,
  where the commit before them already needed the same centerline). No
  required cell and no private circuit reaches them.
* Five fallbacks are taken by no benchmark and by a test each
  (`tests/test_fallbacks_taken.py`): the full-grid search, the full-grid
  pad wire and phase 8's repair, which stays a step of the pipeline
  ([decision 0003](adr/0003-final-crossing-repair.md)), and the two of a
  failed matching (`plm.failure_room_not_worded`,
  `plm.failure_not_reported`). Those two keep an error of the reporting
  from taking the place of the failure; no input of the flow is known
  that reaches them.
* The matching has no fallback of its own since the one ordered pass
  (2.13): the retry edge by edge and the same-edge split went with the
  final pass they followed, and with them the key of the split
  and the reason "the meander sequence did not plan and no edge needed a
  split". A fourth fallback, `plm.meander_per_edge`, was removed on
  2026-12-08 ([decision 0008](adr/0008-the-meander-fallback-nothing-took.md)).
  Several combs on one net are open (design note 0011, slice R4).

## 3. The data model

**Grid and cells.** One single-layer grid per run: `GridSpec { width,
height, grid_size_um, origin_x_um, origin_y_um }` (`src/config.rs`; 2 um per
cell by default, `--grid-size-um`). A cell is `(x, y)` with `0 <= x < width`;
sets of cells use the packed key `CellKey = u64`, `pack_xy(x, y) = (x as u32)
<< 32 | (y as u32)` (`src/obstacle_map.rs`), reversible by `unpack_xy`.

**Headings and states.** Eight headings in 45-degree steps, `angle` 0 = east,
counter-clockwise (`DIRECTIONS` in `src/primitives.rs`: 1 = north-east, 2 =
north, ..., 7 = south-east). A search state is `State { x, y, angle }`
(`src/search/state.rs`), angle taken modulo 8.

**Primitives.** `create_photonic_primitive_library` builds, per start
heading, a short and a long straight, the two 90-degree bends and, when
`allow_45_degree_turns` (the CLI default; `--allow-45-degree-turns false`
turns it off), the two 45-degree bends. Every `Primitive` carries its id
(`u16`), start and end heading, grid displacement, the conservative
`footprint` cells the search checks, its length, its bend cost and a
`PrimitiveGeometry` (`Straight { length_um }` or `Bend { radius_um,
angle_delta }`) that realization draws. All bends share the one bend radius
in cells.

**The obstacle map** (`ObstacleMap`, `src/obstacle_map.rs`) is the routing
database: one dense record per in-bounds cell, stored column-wise as planes
-- `flags: u8` (static, static-rectangle, dynamic, dynamic-core bits, always
allocated), static and dynamic reference counts, the dynamic `owner`
(`NetId`), `history_cost` and `congestion_cost` (allocated on first write,
shared copy-on-write between clones) -- plus the static rectangles as given,
an overflow map of second and later owners, and per-net cell lists
(`net_routes`, `net_core_routes`). "Is this cell free" is the flags byte
alone. Static obstacles and committed nets are separate, so a net can be
ripped up and rerouted without rebuilding the layout geometry.

**Route jobs.** Python's `RouteJob` (`records/route_types.py`) is the
per-net input; the binding's `#[pyclass] RouteJob`
(`crates/router-py/src/types.rs`, keyword-only, read-only) carries the net
id, source and target `State`, the opened and the clearance-exempt
cells and the two port centres in um, and becomes the engine's
`NativeRouteJob` (`src/engine/jobs.rs`).

**Route results.** `RouteResult` (`src/search/state.rs`): the `states`, the
`primitives` (ids), the grid `cells`, the `compressed_waypoints`, total
length and cost, the requested and reached target, and `RouteSearchStats`
(window attempts, full-grid fallback, expanded states, heap traffic,
crossing candidate and reject counters, timings). On the Python side one
`RoutedNetRecord` per net holds the route, its centerline in um, the
correction and crossing metadata that realization and verification read.

**Crossing events and verdicts.** A committed crossing is a `CrossingEvent`
(`src/engine/crossing_reservation.rs`: the two net ids, the point, the two
grid segments and headings, the reserved cells). Every realized intersection
also gets a `CrossingVerdictRecord` with the `CrossingCandidate` (the two directions,
the four straight runs, the point, the nearest other crossings), the
`CrossingLegalityRule` (`half_size_cells`, `bend_runout_cells`) and the
`CrossingVerdict`: `Legal`, `NotPerpendicular`, `MarginShort { side }`,
`TooClose { other }`, `FootprintBlocked` or `MissingEvent`, spelled in
reports as `legal`, `not_perpendicular`, `margin_short_{route_before,
route_after,partner}`, `too_close_{same_route,registered}`,
`footprint_blocked`, `missing_event`. `PyPhotonicRouter.crossing_verdicts()`
reports them. The planning side's `CrossingEvent` (`crossings/crossing_plan.py`)
is a different record: a planned pair of edges, its band (`source_depth`,
`target_depth`: the two wall-column indices), level and order.

**Meander plans.** The requirements with their ways (candidate bundles in
order, each with its nets and the most it adds) go to
`MeanderPlanner.plan_in_order`; the answer names per requirement which
way planned, or none, and per net the comb it carries, with the analytic comb
geometry per edge (`src/meander/geometry.rs`: boxes, U-turn count, exact
inserted length, footprint and the legs of the comb as point indices). The report side is `MeanderEdgeReport`
(edge, requested, credited and physical inserted length, planned edges,
status, reason) inside a `MeanderInsertionReport`.

**Session options, settings and state.** A caller hands a session one
`SessionOptions` (`routing/options.py`): five frozen groups by reader
(`search`, `crossings`, `port_access`, `debug`, `realization`) and five
values of the session itself; `route_match_and_realize` also takes a
`MatchingOptions` and the benchmark's `CircuitMetadata`. The flow builds them
in `flow_optical.build_optical_routing_stage_config` from its `FlowOptions`
and from what the earlier stages decided (`OpticalStageInputs`: the
negotiated crossing setup with the placement analysis, the net order, the
obstacle configuration). `SessionSettings` (`routing/settings.py`,
`from_options`) validates the options and holds the resolved,
frozen inputs of the session. Phases 1 and 2 return frozen products
(`routing/products.py`: `ObstacleContext`, `KernelSetup`), phase 3 stores
three frozen step records, phase 4 one and phase 5 two. `SessionState`
(`routing/state.py`, 13 fields) holds the layout, the kernel module, those
eight records, and the three things that are still mutated after their
phase: the crossing plan (phases 7 to 9 add the realized crossings), the
search's log (`SearchLog`: bookkeeping, attempt records, counters, timing
buckets; phase 5 starts it, phases 6 to 8 write to it) and the pipeline's
timing buckets. Every field
names its writing, mutating and reading phases (`w:`, `m:`, `r:`).


## 4. The search interface, and how to add an engine

Every single-net search goes through one trait (`src/search/mod.rs`):

```rust
pub trait NetSearch {
    fn search(&self, env: &SearchEnvironment, request: &SearchRequest) -> SearchOutcome;
}
```

* `SearchEnvironment { obstacle_map, primitives }`: what the search runs
  against. Every request against the same environment sees the same map
  and primitive set.
* `SearchRequest { source, target, port_open_cells, dynamic_expansion,
  crossing, config }`: one net's question. The optional
  `DynamicExpansion { radius_cells, clearance_exempt_cells }` widens the
  clearance halo (repair uses it to let a route brush past a net it is
  about to rip up); the optional `CrossingSearch { config,
  reservation_open_cells }` asks for a route that may cross partner nets.
* `SearchOutcome { route, stats }`: `route` is `None` on any failure
  (infeasible, timed out, budget exhausted); `stats` carries the real
  counters on every path.

Two implementations exist. `AStarSearch` (`src/search/astar/`) is the
production engine: `search` calls `run_search`, which sets up the routing
window driver (`window.rs`: one window around source and target; with
`routing_window_max_expansions` above its default of 0, larger windows
after it, and with `routing_window_fallback_full_grid`, off by default, the
full grid at the end, which is the named fallback
`routing.full_grid_search`; with `use_routing_window` off there is no
window and the one search runs on the full grid) around the kernel loop `kernel::run`, generic over a
`CrossingLegalityHook` (`NoCrossingHook` or `LiveCrossingHook`,
`crossing_rules.rs`): seed, pop, goal test, candidate moves
(`expansion.rs`), legality (`move_is_legal` returning a `MoveVerdict`),
cost (`cost.rs`: length, bend, history, long-straight and proactive
congestion terms; the price of a crossing is added by the crossing hook,
`crossing_rules.rs`: the crossing loss, or the price the guidance sets
for a planned crossing with that partner), heuristic (`heuristic.rs`: plain, diagonal and
heading-aware estimates), push-or-improve on dense per-search storage
(`dense.rs`). `GridDijkstraSearch` (`src/search/grid_dijkstra.rs`) is the
uniform-cost oracle: f = g, full grid, no window, no crossing hook, built
from the kernel's own building blocks; it refuses a crossing request with
the `unsupported_request` stat.

The router holds one engine as `search_engine: Box<dyn NetSearch + Send +
Sync>` (`src/engine/mod.rs`), chosen once at construction by
`search_engine_for(&RouterConfig)` from `RouterConfig::search.engine`
(`SEARCH_ENGINE_ASTAR = "astar"`, `SEARCH_ENGINE_GRID_DIJKSTRA =
"grid-dijkstra"`; the setting `router.search.engine`).

**To add an engine.** (1) Write it as a module under `src/search/`
implementing `NetSearch`; reuse the kernel's building blocks (grid setup,
`candidate_moves`, `move_is_legal`, push-or-improve, goal test) as
`grid_dijkstra.rs` does. (2) Decide what it does with a request shape it does
not support and report it in the stats (`unsupported_request`) instead of
failing silently. (3) Add a name constant in `src/config.rs` and a branch in
`search_engine_for`. (4) Accept the name in `PyRouterConfig::new`
(`crates/router-py/src/types.rs`), which rejects unknown values, and in
`SearchOverrides.engine` (`python/photonic_router/config.py`). (5) Test it
against the interface, not against A*'s internals: the Dijkstra tests (cost
equal to A* on the plain fixtures, crossing request refused, the negotiated
loop runs on it, `tests/e2e/test_search_engine.py` routes a benchmark end to
end) are the pattern.


## 5. The negotiation loop, its policies, and how to add a policy

`Router::run_negotiated_batch(jobs, params)` (`src/engine/negotiation/loop_.rs`)
is the loop every paper row runs, and the repository's only batch routing
entry point.

"Negotiated" here means an ordered rip-up and reroute. It is not the
negotiated congestion of PathFinder: two nets never hold the same cell at
a price, a net is routed around every committed net or crosses it where
a crossing is legal, and history is added at every commit, not only
where two nets wanted the same place. So the order in which the nets are
routed enters the result (section 2.8 and
`docs/reviews/2026-12-23-logic-pass.md`, steps 1 and 3).

Read as a sentence: route the nets in the order given; when one
fails, ask the probe who is blocking it; rip up what the local rip-up rule
names and search once more (guided by the probe's legal crossing partners
when it reported both legal and illegal ones); requeue whoever did not
resolve, rip up at round end what the probes blamed for the nets still
failing, and iterate until every net routes or `max_rounds` is exhausted.

The code has the same shape. `run_negotiated_batch` is the rounds;
`route_net_this_round` is one net's turn and returns `Routed`, `Failed` or
`ProbeAborted`; `global_ripup_round` is the round end (LiDAR's
`ripupfailedNets`). Around it:

* the batch starts by clearing history and congestion
  (`begin_negotiated_batch`);
* a net that has not failed yet is searched once, at the budget
  `budget_first_retry`, before the probe runs (unbounded in the last
  round). Until 2026-12-24 a second try followed a first that failed
  within the smaller budget `budget_first`; it repeated the first search
  on an unchanged map and is gone (design note 0013, slice 2). The
  setting `budget_first` is the budget of the search after the rip-up in
  the turn a net fails first. A simple route that the crossing judgement refuses is no failed attempt
  since 2026-12-23: it is taken back before its congestion marks and its
  history are added, and the same call goes on to the searches (in
  every plain call: first try, after a rip-up, braid pass)
  (`docs/design/0013-a-rollback-takes-back-all-a-commit-added.md`);
* the probe is diagnostic only; a probe that finds no path at all aborts the
  batch naming the failed net (the loop's only early exit);
* a braid pass (`braid.rs`, the local swap of two crossing routes) follows
  every committed route;
* two epoch resets, both as in the paper's runs: the global rip-up clears
  the history map and the once-per-epoch set exactly once per batch, on its
  second call; and after `RESET_AFTER_ROUNDS_WITHOUT_PROGRESS = 2` rounds
  without a committed route the loop clears the history and the failure
  counts;
* a batch that does not converge is returned with whatever routed and a
  `failed_net_id` / `failed_error` (the soft failure).

The rules are values, one module each, chosen once in `batch_context`
before the first round:

| policy | types (`src/engine/negotiation/`) | what it decides |
| --- | --- | --- |
| Budget | `BudgetSchedule`, `LadderBudgets` (`budget.rs`) | the expansion budget of one attempt from its `AttemptKind` (`First`, `PostRipUp`), the net's failure count and the round (`NegotiationConfig.budget_first`, `budget_first_retry`, `budget_retry`); the braid passes use the constant `NEGOTIATED_BUDGET_BRAID` (`src/engine/jobs.rs`) |
| Crossing-free | `CrossingFreePolicy`, `PlannedPairsOnly`, `Never` (`crossing_free.rs`) | whether this net's searches run crossing-free this round (the guided router: nets the plan gives no crossing; `Never` without guidance) |
| Rip-up | `ripup_illegal_crossing_partners` (`ripup.rs`), behind `if no_ripup` in the loop | which committed nets a blocked net displaces; it does the ripping and returns the ids. `no_ripup` with `max_rounds = 1` is the no-repair mode (`RipupRerouteConfig(enabled=False)`) |
| Queue | `NetQueue` (`queue.rs`) | the work order plus the tables the other rules read: failure counts, the nets already ripped this epoch, each net's most recent probe blockers |

`attempt.rs` builds each attempt's `SearchCall` from the batch's
`SearchArgs` (radii and flags, plus the two weights chosen per net: the
history weight once a net has failed, the long-straight override for the
exempt fan-out nets) and writes its `native_negotiated_search` trace line;
`probe.rs` answers "who blocks this net"; `trace.rs` holds the other
lines of `router.diagnostics.native_repair_diag`.

The loop accepts any legal path, however long, and never revisits a routed
net unless a later net rips it up. Two opt-in measures outside the loop
address the detours that leaves: `--net-order span` (nearest ports first
across the depth layers) and the detour pass (2.10). Both leave the defaults
unchanged.

**To add a policy.** (1) Declare the decision as a trait in its own module
under `src/engine/negotiation/`, with today's behaviour as the first
implementation and a method signature limited to what the decision needs.
(2) Construct it once in `batch_context`; the loop body asks the policy and
never re-derives the decision. A decision with two outcomes and no state is
an `if` on a `NegotiationParams` field, not a trait (the rip-up switch is the
example). (3) If a configuration field selects it, add the field to
`NegotiationConfig` on both sides (`src/config.rs`,
`python/photonic_router/config.py`), to `RouterConfig.to_rust` and
`PyRouterConfig`, and its smallest value to `MINIMUM`
(`python/photonic_router/setting_values.py`) when it has one; regenerate
`docs/CONFIGURATION.md` and the stub (section 8). (4) Test the policy
directly and the loop through `run_negotiated_batch`, which needs no Python
(`cargo test -p router-core`).


## 6. The configuration surface

| object | file | what it carries |
| --- | --- | --- |
| `RouterConfig` (Rust) | `src/config.rs` | the kernel's parameters in three groups: `negotiation` (`NegotiationConfig`), `search` (`SearchOverrides`), `diagnostics` (`KernelDiagnostics`); plain data, no algorithm reads the environment |
| `RouterConfig` (Python) | `python/photonic_router/config.py` | the frozen mirror, field for field and default for default; `to_rust` builds the binding's flat-keyword `RouterConfig` |
| `RoutingConfig` | `python/photonic_router/config.py` | the Python-side tree: `router`, `crossing_plan`, `crossing_grid`, `fanout`, `search` (`SearchTuning`), `diagnostics` (`FlowDiagnostics`) and `write_gds_on_photonic_verification_failure` |
| `FlowOptions` | `python/photonic_router/flow_options.py` | the flow-level choices in eleven frozen groups, one per consuming stage: `loading`, `layout`, `obstacles`, `preplaced_grids`, `optical`, `verification`, `path_length`, `electrical`, `debug`, `output`, `stats` |
| `ElectricalRoutingConfig` | `python/photonic_router/electrical/types.py` | the electrical pipeline's parameters, inside `FlowOptions.electrical` |
| `SessionOptions`, `MatchingOptions`, `CircuitMetadata` | `python/photonic_router/routing/options.py` | what a caller chooses for one routing session, in frozen groups by reader; the arguments of `route_nets_rust` and `route_match_and_realize` |
| `SessionSettings` | `python/photonic_router/routing/settings.py` | one routing session's validated, resolved inputs, built from its `SessionOptions` |

Precedence, lowest to highest (`config_loading.build_config`, `cli.main`):

1. the dataclass defaults (`config.py`, `flow_options.py`, the `SCRIPT_*`
   constants of `flow_config.py` that the parser uses as defaults);
2. the benchmark's file `benchmarks/<name>.toml`: its `[flags]` table
   (flag names without `--`, in file order) is prepended to the command
   line, its `[config]` table (paths of settings, `<group>.<field>`) is
   read by the rules of `setting_values.py`; under
   `--preplaced-crossing-grids true` the `--crossings` / `--crossing-mode`
   flags of the file are dropped (`stable_flags_for_configuration`);
3. the command line: `--configuration`'s flags are inserted after the
   benchmark's flags and before the user's own, so an explicit flag wins;
4. `--set <group>.<field>=<value>`, applied after the benchmark's
   `[config]` table and in the order given: it wins over the table, reads
   the value by the same rules, and needs no flag of its own.

The process environment sets nothing: no `PHOTONIC_ROUTER_*` variable is
read, so a run is determined by its command line and its benchmark's file.

The three configurations are pinned in `run_arguments.py`'s
`_CONFIGURATION_FLAGS` (`discover` = `--crossing-mode discover`,
`guided` = `--crossing-mode guided`, `tiles` =
`--preplaced-crossing-grids true --verbose-routes`), exactly the flags
`scripts/results/reproduce_paper.sh` passes; changing one changes what the
numbers of `docs/routed_results.json` mean. Exactly one runs at a time. The
crossing modes are `CROSSING_MODES = ("discover", "guided")`
(`crossings/crossing_modes.py`); placing tiles first is a flow flag, not a
mode. The older names (`baseline`, `contribution1`, `contribution2`;
`lidar-pure`, `lidar-guided`) are aliases at the command line and in a
benchmark file, mapped in `run_arguments.py` and `crossing_modes.py`; a run that uses
one prints a line that names the new value.

[`docs/CONFIGURATION.md`](CONFIGURATION.md) lists every field of
`RoutingConfig`, `FlowOptions` and `ElectricalRoutingConfig` with its type,
default, the path that sets it and, for a flow-level choice, its flag. It
is generated by `scripts/generate_config_reference.py` from the dataclasses
and the parser, and `tests/test_config_reference.py` fails when the
checked-in file differs from a fresh generation.


## 7. Code layout: the Rust crates and the Python package

### 7.1 The Cargo workspace

The root `Cargo.toml` is the workspace: members `crates/router-core` and
`crates/router-py`, shared package fields and dependency versions
(`pyo3 0.22` with `abi3-py38`, `rustc-hash 2`), and the clippy lints of the
workspace. `rust-toolchain.toml` selects `stable`.

### 7.2 `crates/router-core` (about 50,000 lines, tests included)

Pure Rust, depends on `rustc-hash` only, so `cargo test -p router-core` runs
without a Python interpreter. `src/lib.rs` declares the modules and
re-exports the public names; it contains no logic.

| module | lines | responsibility |
| --- | ---: | --- |
| `config.rs` | 360 | `RouterConfig` and its three groups, `GridSpec`, the search-engine names |
| `error.rs` | 30 | `RouterError` (`Config`, a Python `ValueError` at the binding) |
| `obstacle_map.rs` | 2,100 | the routing database (section 3); `tests/obstacle_map_tests.rs` (180) is its integration test |
| `static_obstacle_builder.rs` | 1,860 | grid spec, rasterization, clearance inflation, port openings, `StaticCellSet` |
| `primitives.rs` | 390 | headings, primitives, the primitive library |
| `crossings.rs` | 200 | `CrossingConfig`, `CrossingContext`, `CrossingPair`: crossing settings and expected pairs, independent of the A* hot path |
| `geometry_realization.rs` | 5,460 | route to centerline to polygon, waypoint compression, endpoint snapping |
| `geometry_realization/second_try.rs` | 530 + 620 tests | the second try of the endpoint correction: the straight pieces of a route, the ways they take up the offsets of both ends, what it refuses (a kink in the route, a port too far) and the checks of its line (2.10) |
| `search/mod.rs` | 130 | the `NetSearch` interface (section 4) |
| `search/state.rs`, `geometry.rs` | 250, 270 | `State`, `RouteResult`, `RouteSearchStats`; grid-polyline geometry |
| `search/grid_dijkstra.rs` | 450 | the uniform-cost oracle engine |
| `search/astar/` | 15,000 + 3,100 tests | the A* engine: `mod.rs` (940, `AStarSearch`, `run_search`), `kernel.rs` (1,470), `expansion.rs` (2,440), `crossing_rules.rs` (2,240, plus `crossing_rules/tests.rs`), `simple_route.rs` (3,340), `dense.rs` (1,560), `window.rs` (660), `cost.rs` (550), `heuristic.rs` (440), `config.rs` (390, `AStarConfig`, `AStarParams`), `diagnostics.rs` (830, trace printers over `&mut dyn Write`), `svg.rs` (120) |
| `engine/mod.rs` | 370 | `Router`: the obstacle map, primitive library, crossing context, committed routes, history bookkeeping, `RouterConfig`, the search engine, the generation counters the meander planner syncs on |
| `engine/api.rs` | 270 | the plain-data operations the binding forwards to (static cells and rectangles, the routable box, port openings, net cells, raw views, rip-up) |
| `engine/jobs.rs`, `cells.rs`, `commit.rs` | 420, 670, 470 | job and batch types; footprint and port cell arithmetic; committing a route |
| `engine/search_call.rs`, `search_calls.rs` | 260, 1,870 | the `SearchCall` value and the one `route_and_commit` body |
| `engine/crossing_reservation.rs` | 3,130 | crossing events, reservations, partner sets, realized-crossing validation, verdict records |
| `engine/crossing_geometry.rs` | 1,250 | segment geometry and the crossing-legality predicate |
| `engine/endpoint_correction.rs` | 1,470 with its tests | the checked grid-to-port correction pass; it takes the second try when the chain of the correction finds no straight piece |
| `engine/diagnostics.rs` | 250 | trace records and batch timers |
| `engine/negotiation/` | 4,120 | the loop (`loop_.rs`, 1,200 with its tests) and its rules: `budget.rs`, `crossing_free.rs`, `ripup.rs`, `queue.rs`, `attempt.rs`, `probe.rs`, `braid.rs` (930), `trace.rs` |
| `meander/` | 6,980 | `geometry.rs` (1,240 with its tests, analytic comb and its legs), `search.rs` (2,500 with its tests, obstacle-aware placement with the closing room `GRID_CLOSING_ROOM_UM`, and occupancy prefix), `plan.rs` (1,830 with its tests, the registered PLM planner: the one ordered pass and every plan decision), `room.rs` (1,370 with its tests, the room report: free depth, one accepted comb and holders per strip); `mod.rs` re-exports |

Test fixtures live in `search/test_support.rs` and `engine/test_support.rs`
(`#[cfg(test)]`); production code does not use them.

### 7.3 `crates/router-py` (about 4,600 lines)

The PyO3 surface, built by maturin into `photonic_router._rust`
(`pyproject.toml`: `manifest-path = "crates/router-py/Cargo.toml"`,
`module-name = "photonic_router._rust"`, `python-source = "python"`).

| module | lines | responsibility |
| --- | ---: | --- |
| `lib.rs` | 1,140 | `PyPhotonicRouter { inner: Router }` and its `#[pymethods]` (about forty methods), the `#[pymodule]`, `py_err` (`RouterError` to Python) |
| `types.rs` | 940 | the `#[pyclass]` configuration, job and result types (`RouterConfig`, `AStarConfig`, `GridSpec`, `State`, `RouteJob`, `RouteResult`, ...) and their conversion into the core's structs |
| `convert.rs` | 590 | conversions in both directions (route results, timing dictionaries, `native_jobs_from_py`) |
| `meander_py.rs` | 1,500 | `MeanderPlanner` (`register`, `register_geometries`, `open_cell_count`, `profile`, `plan_in_order`, `plan_centerline`) and `auto_meander_search_config_rs` |
| `static_obstacle.rs` | 200 | `build_static_obstacle_map_rs`, `PyStaticCellSet` |
| `tests.rs` | 240 | binding tests that read a Python result (need `PYO3_PYTHON`) |

The rule: bindings convert and delegate, they do not decide. The planner
holds a router's path-length-matching state and syncs on the router's
`obstacle_generation` (bumped wherever the obstacle map changes) and
`static_reset_generation` counters, so a commit after registration drops its
occupancy prefix and a static reset drops the registration.
`python/photonic_router/_rust.pyi` (760 lines) is the generated type stub.

### 7.4 The Python package `python/photonic_router/` (about 60,500 lines)

Top-level modules (29 files, 8,600 lines) and `circuits/`:

| module | lines | responsibility |
| --- | ---: | --- |
| `__main__.py`, `cli.py` | 180, 160 | `python -m photonic_router route`, `lengths`, `connectivity` and `ui`; `main` (the settings of the run, what was applied, `--describe-circuit`, the run), the exit codes and `run_as_program` |
| `run_arguments.py` | 1,090 | the parser of the flags, `flow_options_of`, the defaults of a benchmark, `--configuration`; `run_settings`, the one function that says what a run is routed with, for the command line and for the call from Python |
| `flow.py` | 980 | `run_benchmark` (a run as a `RunResult`, in every case), `route_benchmark` (the layout or the error), `route_circuit` (the stage outline) |
| `python_call.py` | 170 | `run_file` and `route_file`, the call from Python: what the `.toml` beside the circuit sets (`run_arguments.run_settings` with and without it) laid under what the caller set (decision 0024) |
| `run_result.py` | 190 | `RunResult` (the end, the verdict, the fields of the SUMMARY line, the error as text and the written file of one run; a value without an object of the run), `RunError`, `RunEnd`, `end_of_error` (the one sorting of an error into the ends of decision 0022), `RunNotInOrderError` |
| `circuits/declarations.py` | 230 | `declarations_of_toml`: the tables `[kinds.<kind>]`, `[instances.<name>]` and `[nets]` of the `.toml` beside a GDS, their keys and values checked |
| `circuits/gds_result.py` | 210 | `write_file_with_routes`: the routed result of a GDS circuit as the file with the shapes and instances the router added in its top cell |
| `circuits/derived_tables.py` | 330 | `derive_tables`: the tables of the path-length analysis for a GDS circuit, from its `.toml`, the built-in table and the file, the entries nothing says, and for each instance on a net what says each of its values |
| `circuits/description.py` | 290 | `short_report` (the lines of the load step of a GDS), `describe` and `full_report` (what `--describe-circuit true` prints): what was read, what was derived and from what, what is missing; for a GDS without a netlist the one to fill in |
| `circuits/gds_source.py` | 960 | `netlist_to_fill_in` (a netlist of open ends for a GDS that has none, read back before it is handed out) and `circuit_of_gds`: the circuit of a GDS written by gdsfactory, each cell copied flat and registered with the active PDK under its kind (the copy says the kind and the settings of its cell, so a circuit written from what was read is read again), the nets from a SPICE netlist in the order of the instance lines, or in the order and with the names `[nets] order` gives, and pointing along the light; what the `.toml` declares is checked against the file |
| `circuits/gds_writer.py` | 640 | `what_is_not_kept` says what of a circuit the written form does not hold (the ports a schematic names for the circuit as a whole, and the texts of the top cell of a GDS, which the reader does not read), which a caller shows and no check refuses; `write_circuit`: a circuit as the three files the reader of a GDS reads (the placed layout, in which what a top cell drew itself, the instance `shapes_of_the_top_cell`, is written flat into the top cell where it stands and compared, when read back, with what the layout drew before; the netlist with the instance lines along the nets, without a line for that instance; a `.toml` with the flags, the settings and the order of the nets), read back with the reader before it is put in place: what the tables then lack is written under `[kinds]` and `[instances]`, and a circuit that does not come back as it was given (instances, layout, nets, tables as the analysis takes them, flags, settings) is not written (design note 0014). Nothing is written over; the GDS is put in place last. `netlist_of` is the one speller of a netlist, also for the tests; `along_the_light` points a net nobody gave a direction (one drawn on the page) the way the reader will read it, by the node types and then the sides of its two ports |
| `circuits/placement_file.py` | 430 | the form of a placement file (decision 0026): a `Place` is where an instance is put and, when the file says so, how it is turned and mirrored; `read_placement_file` with its refusals, `write_placement_file` (whole or not at all, never over a file that is no placement file), `apply_places` (the places into a schematic), `check_the_name` |
| `circuits/reader.py` | 420 | `is_gds_circuit` (the one place that says whether a circuit is given as a GDS), `find_circuit` (the defaults of a run and, for a GDS, the declarations of its `.toml`; for a placement file the circuit it names and its places; nothing built), `read_circuit` (the `Circuit`: schematic, the tables as declared or derived, what is missing for the matching, and the warnings of the reader) |
| `flow_options.py`, `flow_config.py` | 330, 160 | `FlowOptions`; the `SCRIPT_*` defaults and option resolution |
| `flow_optical.py`, `flow_verification.py`, `flow_plm.py`, `flow_electrical.py`, `flow_gds_check.py` | 250, 380, 420, 230, 260 | the flow's stage helpers; `flow_plm.py` also reports a matching that failed its acceptance (2.16); the last one is the two checks of the written GDS, the circuit in every run and the lengths in a run with matching (2.14) |
| `flow_reporting.py`, `flow_stats.py`, `flow_component_info.py`, `reporting.py` | 660, 420, 30, 40 | console output, GDS write; `RoutingFlowStats`, `FlowRun` and the SUMMARY line; component info; the console handler of the reports (`show_reports`) |
| `config.py`, `config_loading.py`, `setting_values.py` | 320, 80, 180 | the configuration trees, their precedence, the reading of a value from text |
| `static_obstacle_builder.py`, `benchmark_extractor.py`, `routing_layers.py` | 990, 180, 150 | obstacle extraction and the `ObstacleMapBuilder` Protocol; geometry and port extraction; layer and port access tables |
| `schematic_protocols.py` | 30 | `SchematicLike` and `PlacedSchematicLike`, the two read-only views of a schematic the analysis modules take |
| `placement_analysis.py` | 80 | the placement analysis stage: `analyze_placement` -> `PlacementAnalysis` (region graph, crossing demand), section 2.3 |
| `port_roles.py`, `benchmark_metadata.py` | 150, 230 | input-side ports; benchmark metadata (`NODE_TYPES`, `INTERNAL_DELAYS_UM`, `INPUT_PORTS_BY_COMPONENT`) |

Sub-packages:

| package | files, lines | responsibility |
| --- | --- | --- |
| `routing/` | 25, 10,870 | the routing session: `session.py` (the nine-phase `run`), `options.py`, `settings.py`, `products.py`, `state.py`, one module per phase (`obstacle_context`, `router_setup`, `route_jobs` 1,590, `crossing_plan_stage`, `handoff` 740, `dispatch`, `finalize` 1,330, `detour_pass`, `verify_repair` 480, `realize`), `blocked_ports.py` (400, the refusal of a port whose route starts on a foreign shape: the start of a route in slices with its margin, the error and its text), `shape_owners.py` (300, the shapes of the layout by their instance, and whether a route lies on a foreign one wherever it passes some slices), `no_route.py` (the error of a net without a route), `reroute.py` (the one function that rips nets up and routes them again, for the detour pass, the crossing repair and the session's `reroute`), `diagnostics.py` (840, the debug write-ups), `job_diagnostics.py` (450, the text file of one job), `timing.py`, `api.py` (`route_match_and_realize`) |
| `crossings/` | 12, 5,880 | `crossing_demand.py` (bands, invariant pairs, the lower bound), `routing_regions.py` (the region graph: columns, bands, passages, portals, the chord test), `region_paths.py` (the way of a net that passes columns through their passages; a report), `crossing_plan.py` (bubble-sort events), `preplaced_crossing_grids.py` (1,680, the tile router's tiles), `crossing_structures.py`, `crossing_modes.py`, the realized-crossing plan record, components and verification (`crossing_plan_record.py`, `crossing_components.py`, `crossing_verification.py` with 560), `crossing_verification_report.py` |
| `plm/` | 10, 5,770 | `path_length_graph.py`, `path_length_requirements.py`, `path_length_diagnostics.py`, `meander_planning.py` (1,780), `meander_room.py` (210, the kernel's room report checked and booked by net), `room_claim.py` (230, the rule that names the nets a requirement without room has routed again), `claim_rounds.py` (340, the rules of the rounds that act on the claim, given the matching and the reroute as callables), `matching_failure.py` (620, the error of a failed matching with the claim and the rounds it carries, the entries of the analysis it reads and its text: what failed, the room, what can be changed, the planner's reasons), `grid_closing.py` (460, the groups closed on the grid of the file) |
| `verify/` | 6, 4,680 | `photonic_verification.py` (1,720, the geometry verifier), `endpoint_correction.py` (820), `gds_lengths.py` (930, the view of a written GDS, `GdsFileView`: the length of every net measured from its centre-line path or its polygon sides, the polygon compared with the path, the instances by the name of `gds/instance_names.py`, what the top cell of a given GDS drew on the route layer set aside, and the report of the command `lengths`), `gds_length_check.py` (490, the check of the written GDS of a run with matching against the booked lengths and the tolerance of the matching), `gds_connectivity.py` (700, the check of the circuit in a written GDS: connectivity, crossings, overlaps, a route on what the given top cell drew, the finding `not_checked` for a file the rules could not be applied to, and the report of the command `connectivity`) |
| `records/` | 13, 4,540 | `route_types.py` (1,850, the shared records), `route_keys.py` (`PortRef`, `RoutedEdgeKey`), `route_records.py`, `file_grid.py` (points and lengths on the grid of the file, the database unit of a layout), `grid_geometry.py`, `polygon_realization.py`, `centerline_paths.py` (the centre line of a net as GDS paths on (201, 0)), `obstacle_config.py`, `route_order.py` (`NET_ORDERS`), `layout_from_schematic.py`, `fallbacks.py` (the named fallbacks and their counts) |
| `gds/` | 12, 3,010 | GDS write options, the routes overview SVG, debug artifacts, the port lookup of a placed instance (`route_gds.py`), the name of an instance of a GDS from the file alone (`instance_names.py`, one rule for the reader of a GDS circuit and the view of a written file), the shapes of a layout by top-level instance (`instance_shapes.py`, one rule for the verifier and the refusal of a port), the area of a route on a shape in um2 and its comparison with the threshold (`obstacle_overlap.py`, one for the verifier and that refusal), the rules of the internal delay of a kind (`gds_circuit_components.py`, asked by the reader of a GDS too), and circuit extraction and rebuild from a foundry GDS (`gds_circuit_extraction.py`, `gds_circuit_rebuild.py`, `gds_circuit_components.py`) |
| `electrical/` | 28, 10,600 | the heater-metal pipeline (2.15); `__init__.py` is its public surface |
| `ui/` | 12, 3,540 and `page.html` (1,670) | the local page (issue 42): `rules` says once what the page checks of a change before it is saved (the pattern of a name, four sentences), as functions the server refuses with and as the texts it sends the page; `circuit_data` gives a circuit as the page draws it (the kinds of component with box, outline and ports in the coordinates of the cell; the instances with kind, place, angle and mirror; the nets by their two ends), and refuses a net that ends where the layout has no port; the Starlette application of `create_app` serves the page, the circuits to pick and the loaded circuit as that data, to requests that carry the token of the session and name 127.0.0.1 or localhost as their host (the page itself is a shell without the token, served to any request under those host names; a token in a query opens nothing); `serve` ends a run that goes on when it is asked to end by SIGINT, SIGTERM or SIGHUP; `serve` is the command `ui`. The page draws on a canvas and moves, zooms and picks without a request; the server draws nothing. `server.py` needs the optional extra `ui`; a run from the page: `form_fields` describes the settings of the technology and of the task from the parser of their flags, `form_for` with what a run of the loaded circuit takes for each (its `.toml` applied; a `.toml` that cannot be taken is said in the form), and `arguments_of` turns a filled form into the arguments of the command line; `run.start` starts `python -m photonic_router.ui.child` as a process of its own, whose `result_of` is the run of the command line for those arguments (`run_arguments.run_settings`, `flow.run_benchmark`) and writes the `RunResult` pickled into a file; a `Run` reads the stages from the log of that process, says whether it is running, done, stopped or lost, and ends it; `written_data` reads the centre lines of the written GDS, smoothed to 0.02 um, and the components the run added (the instances of the top cell at the place of no instance of the circuit); the process of a run ends with the server that started it (`child.end_with_the_parent`); `result_data` gives what a run found out about its layout: per net the length `verify.gds_lengths.rows_of_the_file` measures in the written GDS and their sum, and from the report of the file check beside it the crossings and findings of its part about the circuit and the failures, counts and groups of its part about the lengths; the report is taken only when it is not older than the layout, a part only when it names this layout; the process of a run makes these data after its run and writes them as JSON beside its result (`child.found_by`, `run.FOUND_FILE`), and the server hands the file on; the process of a run writes the name of the layout it is about to write beside its result (`run.LAYOUT_NAME_FILE`), and a `Run` whose process has ended removes the unfinished file of that process under that name (`flow_reporting.unfinished_files_of`); placing by hand: the page moves, turns and mirrors instances and sends how far each was moved and, for one it turned or mirrored, the angle and mirror it is drawn with (the terms of the layout); `placing.placement_of_moves` makes the placement file of that, with the one rule that turns a transformation of the layout into a placement of the schematic (`circuits/gds_source.placement_of_transformation`), (`circuits/placement_file.py`, decision 0026: the circuit the loaded one is, and the places of the moved instances, with those of a loaded placement file kept), `placing.file_named` says where a name of the user is saved (the directory the page offers circuits from, or the path given), `Session.save_placement` writes it and loads it, a file that is there only when the request says so; `placing.placing_of` tells the page with the loaded circuit which instances cannot be turned or mirrored by hand and why (`why_not_turned`, the one rule a save is refused by too), and the page says it when the turn is tried; the loaded circuit is never written; a circuit given as a GDS is placed like any other, and no placement file names one: `placing_of` says `whole` for it and proposes the next number as its name, and refuses only one whose top cell draws shapes of its own (design note 0014, slice 4); nets by hand (design note 0014, slice 2): the page draws a net between two ports and removes the picked one, in one list of steps with the moves, and sends the removed nets by name and the drawn ones by their two ends; `changes.changed_circuit` applies them to a copy of the loaded schematic (removed first; a drawn net named `net_<n>`, last in the order, pointed by `gds_writer.along_the_light`) and refuses what does not fit the circuit, `Session.save_changes` (`POST /api/changes`) has `gds_writer.write_circuit` write the whole circuit under the name the user gives and loads it; which of the two a save writes (a placement file for places alone, the whole circuit from the first net or instance on and always for a GDS) the page says before the save; instances by hand (design note 0014, slice 3): the page adds a copy of an instance the loaded circuit has (`circuit_data` names each kind by what its component is called, and the page proposes `<kind>_<n>`) and removes the picked one with the nets that end at it as one step, and sends the removed instances by name and the added ones with the instance they copy and where they are drawn; `changes.changed_circuit` applies them after the removed nets and before the drawn ones (a removed instance takes its nets and its entries in the tables, the nets that stay keep their order; an added one gets the component, the settings and the entries in the tables of the one it copies, at the place `placing.place_where_drawn` gives); kinds of the PDK (design note 0014, slice 5): `pdk_kinds.kinds_of_the_pdk` offers the kinds of the generic PDK that are built as an instance of a schematic without a setting of the user's and have a port the router joins (`circuits/gds_source.why_not_joined`, the one place of that rule, which the reader refuses a net by), each built once per process, and says how many it leaves out by which reason; `GET /api/kinds` and `GET /api/kind` hand that and one kind as the page draws it to the page, which asks when the list is first used; an added instance of such a kind is `pdk_kinds.instance_of(kind)` and has no entry in the tables |

A stage module takes `(settings, state, <its input>)` and returns its
product; it does not see the command line, the environment or a session
object. Code outside `routing/` reaches the session through `routing/api.py`
or the `photonic_router.routing` re-exports.

### 7.5 Around the package

| path | contents |
| --- | --- |
| `benchmarks/` | one module per benchmark (`build_schematic()`), `benchmarks/<name>.toml` defaults, shared builders (`benes.py`, `cascade.py`, `elite.py`), `generated.py` (circuits made from a seed, no benchmark of its own), `data/` (mesh YAML; `data/elite/`: seven cases of ELITE as its repository has them, under its BSD 3-Clause licence), `private/` (git-ignored) |
| `scripts/` | `check.sh` (the one entry to every check), `check_page.sh` (the browser tests of the local page, which alone run its JavaScript; a skipped test or no browser is a failure), `hooks/pre-commit` (the fast stage, and `check_page.sh` for a commit that stages a file under `python/photonic_router/ui/` or one of those tests), `check_installation.py` (a wheel in a fresh environment routes a circuit of one's own, on every platform a wheel is built for; `check_installation.sh` calls it), `lint.sh`, `test_baseline.sh`, `quality_ratchet.py`, `logic_check.py` (the logic harness on benchmarks), the generators (`generate_config_reference.py`, `generate_rust_stubs.py`), `benchmark_photonic.py`, `benchmark_electrical.py`, `profile_astar.py`, `extract_private_benchmark.py`, `make_mesh_slice_benchmark.py`, `crossing_benchmark_report.py`, `lidar_bridge/`, `path_investigation/` (an exploratory harness kept as written) |
| `scripts/results/` | the oracles and the archive tooling (section 8) |
| `tests/` | unit tests by module, `e2e/` (full runs, marker `e2e`), `electrical/` (one module per electrical stage), `fixtures/` (synthetic layouts, sessions, PLM fixtures), `baselines/` (pinned numbers) |
| `docs/` | this document, the generated configuration reference, the reproduction documents and their pinned tables, `history/` (earlier states) |


## 8. Build, tests and oracles; how to add a benchmark

The commands, with the lint and commit conventions, are in
[`CONTRIBUTING.md`](../CONTRIBUTING.md). In short:

```bash
.venv/bin/pip install -e ".[dev]" pytest        # first build
.venv/bin/maturin develop --release             # after a change under crates/
cargo test --release -p router-core             # the engine, no Python
PYO3_PYTHON="$PWD/.venv/bin/python" cargo test --release -p router-py
.venv/bin/python -m pytest -q -m "not e2e" tests
.venv/bin/python -m pytest -q tests             # with the end-to-end runs
scripts/test_baseline.sh                        # both suites against tests/baselines/test_baseline.txt
scripts/lint.sh                                 # ruff, generated files, quality ratchet, rustfmt, clippy, cargo doc
scripts/check.sh --full                         # every stage its header lists, in one command
```

### 8.1 The oracles

Two pinned reproductions guard behaviour; a change that may move a routed
result runs them.

* **The paper gate**, `scripts/results/gate_short.sh` (about two minutes):
  routes the nine smallest paper cells (Benes 4x4 and 8x8 flat, ADEPT 8x8;
  `discover`, `guided`, `tiles`) through
  `reproduce_paper.sh short` into a temporary root and compares them with
  `compare_results.py` against `docs/routed_results.json`: the verdict
  of the run (`ok=yes`), crossing count and GDS length exact (to 0.01 um),
  zero verifier errors. It prints
  one `ok` row per cell and `all reproduced cells match`, and exits non-zero
  otherwise. It also holds the work and the time of the nine cells
  (`scripts/results/run_time.py`, the block `run_time` of the pin file):
  their count of search attempts is the pinned one on every machine, and
  on the machine of the pin the sum of their routing-loop times is at
  most 15 % above its pinned value. A sum above the limit is run again, up
  to three runs, and the smallest counts: work beside the run raises the
  time (16.5 % between five runs with a full check beside them). The
  largest peak memory of a cell is printed and not judged. The full 27 cells are `reproduce_paper.sh` (about 2.5 h, into
  `results_paper/`, never `results/`) followed by `compare_results.py
  results_paper docs/routed_results.json`; `--with-bounds` adds
  the placement lower bound (`docs/paper_crossing_bounds.json`) and the
  excess per cell. [`docs/reproduction/PAPER.md`](reproduction/PAPER.md)
  records the provenance and every full re-verification.
* **The PLM gate**, `scripts/results/plm_gate.sh` (two to three minutes):
  routes `heater_s_mod` and `cascade_8_compact` and compares GDS length,
  meander length, group count, groups over tolerance, realized spreads, nets,
  rc, the verdict of the run (`ok`) and verifier errors against `docs/plm_baseline.json` (`plm_table.py
  --compare`), ending with `all PLM cells match`. Of the check of the
  written file (2.14) it compares the number of failures and the measure
  (`path`) exactly, and the two spreads measured in the file to 1e-6 um
  (the booked spreads and the lengths to 0.01 um); a quantity an entry of
  the baseline does not hold is a mismatch. The full thirteen cells are
  `plm_baseline.sh`; see [`docs/reproduction/PLM.md`](reproduction/PLM.md).

No gate, and no circuit that has to route: **the yardstick for
path-length matching** (design note
[0010](design/0010-a-yardstick-for-path-length-matching.md), section 4;
decisions 0016 and 0017). Nine cases, each with a pinned state `matched`,
`routed and not matched` or `not routed` in `docs/plm_yardstick.json`:
seven circuits after ELITE's cases (`benchmarks/elite.py` builds them
from ELITE's `path.yml`, vendored unchanged under `benchmarks/data/elite/`
with its BSD 3-Clause licence), `cascade_16_folded_compact_700` and
`heater_s_mod_netlist_order`. `scripts/results/plm_yardstick.sh` routes
them, each once; `plm_yardstick_table.py` reads the state from that one
run, its exit code and three fields of its SUMMARY line (`ok=yes` with
exit code 0 is matched; `ok=no` is routed and not matched when
`plm_groups` and `plm_over_tolerance` are filled, as a failed matching
fills them (2.13), and not routed when both are `-`), and
`--compare` holds it against the pin (`plm_yardstick_gate.sh`, about a
quarter of a minute, the end-to-end test of `tests/test_plm_yardstick.py`). That a
case does not match is its pinned state; a state that changes in either
direction is a re-pin with its reason. A matched case is compared on the
quantities of the PLM gate. `plm_yardstick_report.py` prints the columns
that are shown and not judged (bends per net, the U-turns and the box
area of the drawn combs, read by `run_counting_combs.py` from the plans
on the records, the reference line from ELITE's committed paths) and,
for whichever case is routed and not matched, why: the nets over the
tolerance with their need and the room of one comb, read from the
`<case>_failed_matching.json` its run archived;
`compact_fold_pitch_sweep.py` gives the smallest column pitch at which
`cascade_16_folded_compact` matches. See
[`docs/reproduction/PLM_YARDSTICK.md`](reproduction/PLM_YARDSTICK.md).

Beside them: `scripts/test_baseline.sh` (the failure list of both suites,
their pass counts as lower bounds, and the fast suite under 60 s),
`scripts/benchmark_electrical.py --suite --check --compare-baseline` (the four
heater cases against their guardrails and
`tests/baselines/electrical_suite_metrics.json`; a stage of
`check.sh --full`; no paper configuration routes electrically), and `scripts/results/compare_verification_reports.sh
<root_a> <root_b>` (byte-compares the verification reports of two roots;
they carry no timing). Routing-loop times are printed as ratios and never
compared: they depend on the machine.

**Circuits outside the families.** `benchmarks/generated.py` makes a
circuit of generic PDK components from a kind, a seed and limits (routing
grid, bend radius, the right angles a component may be turned by, the
density, the counts); the same three give the same circuit. The kinds are
`random` and `tangled` (components between two columns of grating
couplers), `pair` (two couplers into the two inputs of an `mmi2x2`, closer
together than a grid cell), and three with one net: `edge` (a port faces
the chip edge), `obstacle` (a waveguide across the line between two ports)
and `offset` (two facing ports with a sideways offset). A net of `random`
joins two ports that `joinable` accepts: each has the other two bend radii
ahead, and two that face each other are in line or two bend radii beside
each other. The rule looks at the two ports only; that a circuit as a
whole has a solution is not established. `tangled` joins any two ports two
bend radii apart, also two that look away from each other, and is kept
apart so that the share of routed circuits can be read per kind. In both,
of the ports of one instance closer together than a grid cell one carries
a net.
`scripts/generated_circuits_check.py` routes each case through the command
line in a directory of its own and reads how the run ends: the exit code
(decision record 0022) and, for a failure, its whole error line: the name
of the net, the count of nets without a route and the count of verifier
errors are compared, only numbers with a fraction are left out.
`tests/baselines/generated_circuits.json` pins 62 cases and the
gdsfactory version it was written with (the sizes of the components come
from its PDK, so a version that draws one differently makes other
circuits); a known failure is pinned with its issue. The check, a
stage of `check.sh --full`, is red on a new failure, on a pinned failure
that ends in another way, on one that routes (its entry is then out of
date) and on one without an issue. It adds no verification of its own:
the verdict of a run includes the check of the written GDS (decision
record 0023). `--sweep N` routes seeds the pin does not hold and lists the
failures by their end; `--case <kind>-<seed> --keep DIR` keeps the circuit
file and the output of one case.

A change that moves a pinned number on purpose re-pins it in the same
commit and says why in the message (CONTRIBUTING.md).

**The logic harness** (`python/photonic_router/logic_checks/`) sits between
the lint stage, which checks form, and the gates, which check end numbers:
after a stage it tests the stage's product against statements that have to
hold for the next stage to mean anything. A finding is an *error* (the
product contradicts itself) or a *note* (legal, but a later stage has to
handle it). One module per stage, its statements listed in the module
docstring:

* `reading.py`, the schematic and the placed layout: every instance placed,
  every link end a port that exists, on its instance, axis-aligned, optical,
  matching its partner in width and layer; noted are overlapping instance
  boxes, links within one instance and ports recessed from the face they
  point at.
* `crossing_plan.py`, the crossing demand of the placement analysis: every
  link is confined to one band or listed as outside the band model; a
  confined net has an end on each wall of its band and the wall orders run
  top to bottom; the invariant pairs are the inversions between the two
  wall orders, recounted pair by pair; the events are those pairs, each
  once, and as swaps of neighbours they sort the left order into the right
  one. And what phase 4 takes of it: in `discover` mode the plan info
  holds nothing of a plan; in `guided` mode the pairs handed to the
  router are the invariant pairs, as net ids of the jobs.
* `obstacle_map.py`, phase 1's map: the grid holds the die and the die the
  design; every blocked cell, opened cell and rectangle is on the grid;
  every cell under an obstacle's bounding box is blocked (the blocked area
  is `blocked_cells` and the `blocked_static_rects` together); the keep-out
  band stays outside the routable box; the cell in front of every linked
  port is free or opened; `build_stats` counts what the map holds.
* `router_setup.py`, phase 2's product: the grid frame the kernel was given
  is the obstacle map's grid; the bend radius in cells is at least 1, not
  shorter than the radius asked for and the one of the kernel's primitive
  library; no radius is negative and neither the core nor the search's
  block radius exceeds the committed keep-out; with a clearance above zero
  the keep-out covers half the route width plus the clearance; the
  kernel's cap on dense cells holds the whole grid; every raw static cell
  lies on the grid.
* `route_jobs.py`, the jobs and openings after phase 5: the jobs are
  exactly the links, with net ids 1..n and an order that holds each once;
  both grid states of every job are on the grid, on a cell that is free or
  opened for the net, and head the way the port points (the target the
  opposite way); and the target is reachable from the source through cells
  that are free or opened for the net, static cells alone (free areas are
  labelled once with `scipy.ndimage`, every net then walks over its opened
  cells and the areas they touch).
* `routing.py`, the routes after phase 6: the routed nets are the jobs;
  every route starts and ends in the cell and heading of its job's two
  states; its segments are chained, a straight one as long as the distance
  of its two cells and a bend not shorter; the route's length is the sum
  of its segments and the recorded length; its cells are a path of
  neighbour steps through cells that are free or opened for the net; two
  nets' cell paths meet exactly where the kernel recorded a crossing of
  the two, and every recorded crossing is legal.
* `records.py`, the records after phase 7: the records are the links; no
  endpoint correction failed; every corrected centerline runs from the
  centre of its source port to the centre of its target port (to 1 nm),
  without a repeated point, leaving and arriving along the ports'
  directions; the recorded length is the centerline's on the grid of the
  layout and the base length the kernel route's.
* `realized.py`, phase 8's product and the polygons of the routed layout:
  no realized crossing is left illegal; every polygon on the route layer
  is simple and belongs to a net, every net has polygons, one more than it
  has crossing components; a net's port centres lie in its polygons; its
  centerline lies in its polygons and the footprints of its crossing
  components; the polygons' length (area over width) is the centerline's;
  polygons of two nets do not overlap; what the hand-off asked of the
  foreign shapes at each port before the search (2.8) holds of the net's
  polygons and crossing footprints to 0.005 um2: the fan-out stub lies
  in them, and they cover of every slice of the start what a route that
  passes it covers (`realized.judged_piece_outside_route`; it comes with
  the stage as `RealizedNets.judged_at_the_ports_by_net`, and a net
  without a polygon is held against it as well). An end at which nothing
  was asked is a note, one per end (`realized.start_not_asked`), so what
  was not compared is counted. A net with a meander has it in its
  centerline and is checked like every other.
* `matching.py`, what path-length matching hands on once the meanders are
  planned (only a run that matches lengths reports the stage `matched`):
  the nets of the graph along the light are the records; no net is
  shorter than the analysis read it before the meanders, the length a
  record gained is what the meander report booked on its net (to
  1e-6 um) and within 0.064 um of what its plan was asked for (the
  rounding of the comb and the tip moves of the closing, twice the
  kernel's closing room), and a record carries a plan exactly when the
  report booked a meander on it; the legs the plan of a record names are straights of its
  centre line that stand across the run the comb replaced and are at
  least the plan's least straight long; the arrivals over the nets into one node, recomputed from the
  records' lengths and the lengths inside the instances, are equal
  to 2 nm unless the benchmark declared the group unmatched, and so are
  the arrivals at the outputs when they are matched. At `realized` the
  same two statements are made on the centre lines the polygons are
  drawn from, the meander's points included, on the grid of the layout
  and to 2 nm as well. They are
  not made on the polygons: the area of a polygon by the route width is
  off by up to a micrometre on a long meander, and that a polygon is its
  centre line widened is held by `realized.length_not_the_record` to
  0.5 % (a wrong width, a missing or doubled piece; the length to the
  nanometre is held by the check of the written file, 2.14, in a run
  with matching). The orientation of the nets
  along the light is taken from the analysis and not checked.
* `electrical.py`, the result of the flow's electrical step: every heater has one terminal on the common bus and
  the other wired to a pad of its own, by exactly one wire; no pad slot
  holds two nets; a wire is a path of neighbouring grid cells that ends on
  its pad, and two wires share no cell. An error of the electrical
  router's own verification is a finding as well.

The stages are read from a real run: `routing/stage_observer.py` is the
seam (`observe_stages(observer)`; the flow and the session call `notify`
after a stage, and an observer can end the run with `StopAfterStage`).
`logic_checks/stages.py` says which checks read which stage
(`stage_findings`) and has the two readers' common part:

* `--verify-stages` (`verify_stages()` around `route_circuit`) checks
  every stage of a normal run as it is handed on, prints one line per
  stage and ends the run with `StageVerificationError` at the first stage
  with an error. Off by default; a run without it pays one lookup per
  stage.
* `scripts/logic_check.py` runs the flow with the benchmark's stable
  defaults once per router configuration (`--configuration discover`, the
  standard router; `guided`, crossings planned ahead and the search
  guided; `tiles`, pre-placed crossing structures) and collects
  the findings: until every stage has run (stage `done`: the flow's own
  final check of the routed layout has passed, a layout it refuses is the
  error `flow.run_failed`, and the heaters are wired where the benchmark
  asks for it), or, from 16 x 16 on where
  the search takes over a minute, up to the hand-off (`last_stage`;
  `--route-wide` routes those too, on request and outside the pin;
  `--paper` routes the 27 cells of the paper's results table, the designs
  the router has to route, each with the configurations it has there, so
  the 128 x 128 designs only with the tile router; `--plm` routes the 13
  path-length-matching benchmarks with the standard router, the
  configuration they are made for; together `REQUIRED_CELLS`). A run
  the flow ends with an exception is a finding: the error
  `routing.net_not_routed` when the kernel gives up on a net, the error
  `flow.run_failed` for anything else, a matching that fails its
  acceptance included (`MatchingFailedError` is a `RuntimeError`). A run of the tile router on a design
  that is not band-layered is routed with the standard router and gets the
  note `fallback.flow.standard_router`.

`scripts/logic_check.py <benchmark>|--all [--configuration NAME] [--list N]`
prints the findings; `tests/baselines/logic_findings.json` pins their
counts per public benchmark and configuration and
`tests/logic/test_logic_findings.py` compares, as part of the test baseline
(the 64 x 64 and 128 x 128 designs without the session stages, unless
`LOGIC_CHECK_LARGE=1`: their session stages take over a minute each;
`--all --update` always runs everything, about thirteen minutes with
`--jobs 6`); the errors a run may have are named there, per benchmark and
configuration (`KNOWN_ERRORS`), until they are fixed. A new stage is a new module, a
`notify` in the session if the product is not reported yet, its checks in
the script, unit tests that each statement finds what it names, and a
re-pin.

### 8.2 How to add a benchmark

1. Write `benchmarks/<name>.py` with `build_schematic() -> Schematic`
   (gdsfactory's `Schematic`: instances, placements, nets). Reuse a builder
   where one exists (`benes.py`, `cascade.py`); `heater_single.py` is a small
   example. Optional module attributes the analyses read:
   `INPUT_PORTS_BY_COMPONENT` (input-side ports of custom cells, for PLM),
   `NODE_TYPES` and `INTERNAL_DELAYS_UM` (benchmark metadata).
2. If it needs non-default flags or settings, add
   `benchmarks/<name>.toml` with a `[flags]` table (flag names without `--`;
   booleans as `true`/`false`) and a `[config]` table (paths of settings,
   `<group>.<field>`, as `docs/CONFIGURATION.md` lists them). A comment block at the top
   says why. `tests/test_benchmark_defaults.py` loads every TOML through the
   CLI helper.
3. Run it: `.venv/bin/python -m photonic_router route <name>` and read the
   SUMMARY line (`ok=yes`).
4. If it is to be pinned, add it to `scripts/results/plm_baseline.sh` (PLM)
   or a results script, and re-pin the table in the same commit. A
   circuit that is a target of the matching and does not have to route
   goes into `scripts/results/plm_yardstick.sh` instead, with its state
   in `docs/plm_yardstick.json` (8.1).
5. Every public module is in `tests/baselines/logic_findings.json`
   (`scripts/logic_check.py <name>` prints its counts); an error of a run
   that is known and open is named in `KNOWN_ERRORS` of
   `tests/logic/test_logic_findings.py`.

A benchmark built from a foundry GDS goes through
`scripts/extract_private_benchmark.py <name>` into the git-ignored
`benchmarks/private/` and runs as `route private.<name>`; nothing in the
repository names a foundry cell.

### 8.3 Generated files

| file | generator | checked by |
| --- | --- | --- |
| `docs/CONFIGURATION.md` | `scripts/generate_config_reference.py` | `--check`, `tests/test_config_reference.py` |
| `python/photonic_router/_rust.pyi` | `scripts/generate_rust_stubs.py` (reads the built module) | `--check`, `tests/test_rust_stub.py` |
| `docs/paper_crossing_bounds.json` | `scripts/results/crossing_lower_bound.py --all-paper-cells --json docs/paper_crossing_bounds.json` | `compare_results.py --with-bounds` reads it |
| `docs/plm_baseline.json` | `scripts/results/plm_table.py results_plm --json docs/plm_baseline.json` | `plm_gate.sh` |
| `docs/plm_yardstick.json` | `scripts/results/plm_yardstick_table.py results_plm_yardstick --json docs/plm_yardstick.json` | `plm_yardstick_gate.sh`, `tests/test_plm_yardstick.py` |
| `tests/baselines/test_baseline.txt` | `TEST_BASELINE_UPDATE=1 scripts/test_baseline.sh` | `scripts/test_baseline.sh` |
| `tests/baselines/electrical_suite_metrics.json` | `scripts/benchmark_electrical.py --suite --output tests/baselines/electrical_suite_metrics.json` | `--compare-baseline` |
| `tests/baselines/generated_circuits.json` | `scripts/generated_circuits_check.py --update`; the issue of a new failure is written in by hand | `scripts/generated_circuits_check.py` |
| `benchmarks/<slice>.py` + `.toml` | `scripts/make_mesh_slice_benchmark.py` | the slice's own tests |

`docs/paper_table_sources.json` is the paper's `EXPERIMENTS_TABLE_SOURCES.json`
(written by `scripts/results/paper_table.py` next to the paper's sources): the
paper's numbers, not regenerated here and compared with nothing on this
branch. `docs/routed_results.json` holds the numbers this branch is held to:
crossings and GDS length of the 27 cells, read by `compare_results.py` and
changed by hand, with the reason in the same commit.

The reference of the code is generated and not kept:
`scripts/build_reference.py` writes one page per module of the package
from its docstrings (`pydoc` of the standard library, under
`build/reference/python/`) and runs `cargo doc` for the two crates
(`target/doc/`). `scripts/lint.sh` holds the doc comments of the kernel
free of warnings; nothing checks the pages of the package beyond their
being written (`tests/test_build_reference.py`).


## 9. Switches for experiments

These exist to measure alternatives; all are off (or neutral) by default, so
the defaults route the paper's numbers.

* **Crossing legality has no switch.** Since 2026-11-05 (owner decision
  after the 27-cell ablation) the search hook (`crossing_rules.rs`), the
  commit check and the post-commit validation all decide a crossing with the
  one predicate `crossing_geometry::crossing_legality(&CrossingCandidate,
  &CrossingLegalityRule) -> CrossingVerdict`: one perpendicularity test
  (normalised dot product within 1e-6); one margin, `required_margin_cells =
  half_size + bend_runout`, on the grid route (where a bend contributes its
  arms as straight cells) for the route's run before the crossing and both
  sides of the partner; `half_size` cells of pure straight after it; spacing,
  i.e. the candidate's reservation window (every cell within `half_size` of
  its centre on both axes) disjoint from the nearest other crossing of the
  same route and of the registered crossings of other nets; then the
  footprint (no third net's dynamic cell in the window) and, post-commit,
  the registered event. The verdict records are committed state: a rip-up
  drops them and the braid rollback restores them with the events. Python
  (`crossing_verification.py`) classifies realized crossings from
  the verdicts and never re-decides them. The paper's three legacy paths
  live on at the tag `date2027-results`; the cells whose numbers moved say
  so in the `since` of their entry in `docs/routed_results.json`.
* **Negotiation switches** (`NegotiationConfig`, the settings
  `router.negotiation.*`):
  `disable_braid_repair`, `crossing_free_unplanned`
  (default on), and the ablation switches `disable_source_column_widening`,
  `disable_post_ripup_guidance`, `disable_simple_route_probe`,
  `history_on_first_attempt`; plus the three budgets.
* **Search** (`SearchOverrides`): `engine` (`astar` / `grid-dijkstra`),
  `astar_timeout_ms`, `max_dense_states`, `long_straight_congestion_weight`;
  and on the command line `--heuristic-mode`, `--primitive-ordering`,
  `--heap-tie-breaker`, `--use-indexed-heap`, `--enable-simple-routes`,
  `--routing-window-scale`, `--max-iterations`.
* **Order and detours**: `--net-order` (`NET_ORDERS` in
  `records/route_order.py`), `--detour-pass-factor`.
* **Diagnostics**: `--debug-timing true` (stage and per-route timing),
  `--debug-meanders` (the PLM planning profile and per-candidate log),
  `--debug-svgs <selector>`, `--attempt-diagnostics`, `--verbose-routes`;
  the kernel traces of `KernelDiagnostics` (`router.diagnostics.native_repair_diag`,
  `router.diagnostics.trace_crossing*`, ...), the first of which
  `reproduce_paper.sh` turns on for the archived runs. `--debug-stop-after-route N` is the exception
  that does change the result: it routes only the first `N` nets.

`scripts/results/ablation.sh` and `ablation_table.py` run and tabulate the
27-cell ablation over these switches.


## 10. Invariants

Each of these is true of the current code. The line *Checked by* names
what would fail if it stopped being true; where nothing would, the line
says so. `tests/test_architecture_invariants.py` holds the ones a search of
the sources can decide and runs with the fast tests.

1. **No algorithm reads the environment.** No file under `crates/` calls
   `env::var` or `var_os`; on the Python side `os.environ` is read only by
   `__init__.py`, which reads two variables of the platform and none of
   the router. *Checked by* `tests/test_architecture_invariants.py`.
2. **Python and Rust configuration mirror each other.** Every
   `RouterConfig` field exists on both sides with the same default; a field
   is added on both sides together and `docs/CONFIGURATION.md` is
   regenerated. *Checked by* `tests/test_router_config_to_rust.py`
   (`test_router_config_default_to_rust_round_trips_defaults`) and
   `tests/test_config_reference.py`.
3. **A search reads the map, the engine writes it.** No module under
   `src/search/` commits to or rips up the obstacle map outside its tests;
   commitment is `src/engine/commit.rs`, rip-up the negotiation rules.
   *Checked by* `tests/test_architecture_invariants.py`.
4. **One batch entry point.** Every multi-net routing, the first routing,
   the detour pass and the two verify-repair passes alike, goes through
   `run_negotiated_batch`; `routing/dispatch.py::native_route_jobs` is the
   one place that packs the kernel's jobs. A pass that routes nets again
   calls one function for it, `routing/reroute.py::rip_up_and_reroute`:
   the rip-up, the batch, the record of each new route, the endpoint
   correction of a net without a crossing and the stub of a target
   fan-out anchor (a rerouted net with a crossing is not corrected,
   2.10). The claim of the path-length matching reaches it through the
   open session (`RouteNetsRustSession.reroute`, 2.12): the matching
   hands over the nets as a value and calls no binding. *Checked by*
   `tests/test_architecture_invariants.py`: the bindings call
   `run_negotiated_batch` in one place, two modules call the binding (the
   first routing and that function), each packs with `native_route_jobs`,
   and no other module rips up a net.
5. **One search interface.** Every single-net search goes through
   `NetSearch::search`; the oracle engine refuses what it cannot do
   (`unsupported_request`) rather than approximating it. *Checked by* the
   tests of `src/search/grid_dijkstra.rs` for the refusal; that no search
   goes around the interface is read from the code, nothing checks it.
6. **The obstacle map's flags agree with its counts.** `STATIC_BIT` iff a
   static reference exists, `DYNAMIC_BIT` iff a dynamic one does,
   `STATIC_RECT_BIT` iff a static rectangle covers the cell; a cell's owner
   list mirrors `net_routes` exactly. *Checked by* the tests of
   `src/obstacle_map.rs`.
7. **The search never produces a crossing the commit rejects** when unified
   legality is on: the hook, the commit check and the post-commit validation
   call the same predicate with the router's one `crossing_legality_rule()`.
   *Checked by* the unified tests of
   `src/search/astar/crossing_rules/tests.rs` for the hook; that the three
   places call the same predicate is read from the code, nothing checks it.
8. **Bindings convert and delegate.** `crates/router-py` holds no routing
   decision; `router-core` does not depend on `pyo3`. *Checked by*
   `tests/test_architecture_invariants.py` for the dependency (the manifest
   and the sources of `router-core`); that the bindings hold no decision is
   read from the code.
9. **Stages are pure of the outside.** No routing stage reads the command
   line or the environment; the optical stages do not import
   `photonic_router.electrical`. *Checked by*
   `tests/test_architecture_invariants.py`.
10. **Pre-placed grids refuse what they cannot model.** For a design with a
    net outside the band model no tile is placed; the standard router
    routes it (section 2.17). *Checked by*
    `tests/e2e/test_standard_router_fallback.py`.
11. **Tracing does not change results.** `--debug-meanders` changes what
    is printed, not a plan, a SUMMARY token or the acceptance decision; the
    kernel traces change output and time, not routes (`--verbose-routes` is
    part of the tile router configuration). *Checked by* the paper gate
    for one trace: its runs set `router.diagnostics.native_repair_diag`
    (`--set`) and match the pinned numbers. No test compares a run with and without the
    other traces.
12. **Generated files cannot drift.** `docs/CONFIGURATION.md` and
    `_rust.pyi` are compared with a fresh generation. *Checked by*
    `tests/test_config_reference.py`, `scripts/lint.sh` on every commit
    and, with the end-to-end tests, `tests/test_rust_stub.py`.


## 11. History and provenance

The release history is [`CHANGELOG.md`](../CHANGELOG.md): the rework of
2026-10, which produced this layout, is its Unreleased
section, one bullet per step with the evidence that it kept the numbers.
The paper's numbers were produced by the engine at the tag
`date2027-results` (commit `960d0ee`, 2026-09-22; branch `DATE2027-results`);
the archived runs are attached to that tag's GitHub release, and
[`docs/reproduction/PAPER.md`](reproduction/PAPER.md) traces every row
to its commit. Other tags mark earlier states: `baseline-2026-09-03`,
`paper-base-2026-09-07`, `pre-do-over-2026-10-27`. Documents that describe
earlier states of the repository are kept in [`docs/history/`](history/README.md);
they are not descriptions of the current code.
