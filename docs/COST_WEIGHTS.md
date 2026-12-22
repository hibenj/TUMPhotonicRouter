# The weights of the search

What a route costs in the search, which numbers set that cost, what value
each has in a run, and what is known about where the value comes from. It
answers finding `B3-03` of the review of 2026-12-02. The state is that of
2026-12-08 (the row on the hybrid net order: 2026-12-22); no check holds
this document to the code.

"No derivation recorded" means: neither a comment, nor a document, nor an
experiment in the repository says why the number has this value. Such a
number is kept because the pinned results were produced with it.

## 1. The cost of a route

The cost of a route is a length in micrometres. A step of the search adds
(`crates/router-core/src/search/astar/cost.rs`, `step_cost`; the crossing
term in `crossing_rules.rs`):

    length of the step in um
    + bend weight x heading change in steps of 45 degrees
    + history weight x history of the cells the step covers
    + long-straight weight x congestion marks of the cells the step covers
    + proactive weight x blocked cells beside the step   (straight steps only)
    + price of each crossing the step makes

A straight step of one cell costs the grid pitch (2 um in the benchmark
runs), a diagonal one the pitch times the square root of two. The heuristic
is in the same unit and has the fixed weight 1.

## 2. Two ways to start a run, one set of defaults

A run is started in one of two ways:

- **The command line** (`routing_flow.py`, what every pinned result uses)
  takes its defaults from `python/photonic_router/flow_config.py` and then
  from the benchmark's own file `benchmarks/<name>.toml`.
- **The package called from Python** with `FlowOptions()` takes the same
  defaults of `flow_config.py` (a test holds the two together). It does
  not read the benchmark's file.

So the two differ only in what a benchmark's file sets; the table says
"from Python" where that is the case.

## 3. The weights

| Weight | Value in a run | Unit | Where it is set | What is known |
| --- | --- | --- | --- | --- |
| Bend weight | 12 with 45-degree turns (the default); 1 without (13 benchmark files switch them off) | um of cost per 45 degrees of turn; a 90-degree bend pays twice | floor `search.min_bend_weight` (`config.py`), the setting `search.min_bend_weight`; applied in `routing/router_setup.py` | Purpose: keeps the search from short zig-zags. The value 12: no derivation recorded (the code says so; finding `B3-01`). The value 1: none either. |
| Price of a crossing nobody planned | 200 where the router may cross (`discover`, `guided`). A physical crossing loss above 0 (`crossing_loss` of the crossing options) is taken in its place, and so is the setting named at the right; no benchmark file sets either | um of cost per crossing | `crossings/crossing_plan_record.py`, `DEFAULT_COLLISION_CROSSING_SEARCH_LOSS_UM`; the setting `crossing_plan.collision_crossing_search_loss_um` | Purpose: the search tries a route without a crossing first. The value 200: raised from 50 after a sweep on `multiportmmi_8x8` that brought the number of crossings back to what it was before the bend weight stopped depending on the crossing mode (commit `c1b8d78`, 2026-08-24); the sweep itself is not kept. |
| Price of a planned crossing (`guided`) | 0 | um of cost per crossing with a planned partner | same file, `DEFAULT_PLANNED_CROSSING_SEARCH_LOSS_UM`; the setting `crossing_plan.planned_crossing_search_loss_um` | Planned crossings are free in the search, by intent. A limit of one free crossing per pair was tried and left off (decision of 2026-09-04: it changed no route and cost search time). |
| Price of a crossing in a search guided by the probe of the negotiation | 0 | as above | kernel constant `NEGOTIATED_PROBE_GUIDANCE_LOSS` (`engine/jobs.rs`); no setting | No derivation recorded. |
| History weight | 2, and only for a net that has failed before in the batch | um of cost per history unit per covered cell | `--ripup-history-weight` (`flow_config.py`) | The mechanism is the negotiated congestion of the PathFinder family, as the reference router has it. The value 2: no derivation recorded. |
| History increment | 1 | history units a committed route adds to each of its cells (widened by the block radius) | `--ripup-history-increment` | The value 1: no derivation recorded. |
| Long-straight congestion: weight | command line: 0.05 in 15 benchmark files, 1.0 in 7 (the Benes circuits from 32x32 up), off in 13; from Python: off | um of cost per congestion mark per covered cell | the setting `router.search.long_straight_congestion_weight`, set in the benchmark file | 1.0: measured on `benes_32x32` on 2026-09-03 (stage nets no longer lay long verticals four cells beside an existing one; the note is in `benchmarks/benes_64x64.toml`). 0.05: part of the baseline of July 2026; no derivation recorded. With the tile router the fan-in and fan-out nets of dense instances are exempt (since the 128x128 run of 2026-09-17). |
| Long-straight congestion: least length | 200 | um; a straight segment at least this long is marked | kernel constant `LONG_STRAIGHT_CONGESTION_MIN_UM`; no setting | No derivation recorded. |
| Long-straight congestion: width | 5 | cells to each side of the middle half of the segment | kernel constant `LONG_STRAIGHT_CONGESTION_LATERAL_RADIUS_CELLS`; no setting | No derivation recorded; neither for "the middle half" (the fractions 0.25 and 0.75 in `engine/commit.rs`). |
| Long-straight congestion: amount | 1 | marks added per cell per segment | kernel constant `LONG_STRAIGHT_CONGESTION_AMOUNT`; no setting | No derivation recorded. |
| Proactive congestion: weight | command line: 4.0 in 13 benchmark files, off in 22; from Python: off | um of cost per blocked cell beside a straight step | `--proactive-congestion-weight` | Part of the baseline of July 2026; no derivation recorded. |
| Proactive congestion: radius | 3 in the same 13 files | cells to each side | `--proactive-congestion-radius-cells` | As above. |

## 4. Numbers that bound or order the search

They enter no cost, but every routed result depends on them too.

| Number | Value in a run | Unit | Where it is set | What is known |
| --- | --- | --- | --- | --- |
| Window scale | 0.05 (the kernel's own default, 0.35, applies only to a session started below the flow) | fraction of the distance between source and target, per axis, added as margin | `--routing-window-scale` | 0.05: measured (`docs/history/profiling.md`: a smaller largest window with the same repairs and the same route; a benchmark file notes the same result 15 to 30 % faster). 0.35: no derivation recorded. |
| Least window margin | the larger of 12 and 2 x bend radius + commit radius + 2 | cells per side | `routing/router_setup.py`; no setting | No derivation recorded, for the 12 or for the formula. |
| Window growth | 0.5; without effect, since no second window is tried | factor per further window | kernel default; no setting | The further windows were switched off on 2026-11-05: on the 27 paper cells every route came from the first window (`experiments/window-ladder/`). |
| Heuristic | with 45-degree turns the octile distance, without the Euclidean; both plus the cheapest bend where the heading does not fit | um | `--heuristic-mode`; switched in `routing/router_setup.py` | Weight fixed at 1: the setting was removed because no paper cell ran another value (`CHANGELOG.md`). Why the mode changes with 45-degree turns: not recorded. |
| Tie-breaker | with 45-degree turns the entry with the larger cost so far first, without the smaller | an order, no unit | `--heap-tie-breaker`, the setting `search.heap_tie_breaker` | No derivation recorded (the code says so; finding `B3-01`). |
| Layer size of the hybrid net order | 16; acts in the guided router only (`plan-crossings-hybrid` is its default order) | nets in one depth layer: up to this many, the nets with the most planned crossings are routed first; in a larger layer the order of declaration is kept | `HYBRID_DESC_MAX_LAYER_NETS` (`records/route_order.py`); no setting | Measured, the measurement not kept: the comment at the constant names a run of 2026-09-04 in which the order by crossings was better on every layer of up to 16 nets (Benes 8x8: 95 % fewer expansions; `mm16`, as the comment names it: 23 % fewer) and stalled on the 32-net middle stage of `benes_32x32`. So the value is a threshold between two layer sizes of the benchmark families, 16 and 32; no layer size in between was run and no circuit outside the families. [Issue 239](https://github.com/hibenj/TUMPhotonicRouter/issues/239). |

## 5. What this does not cover

The values inside a run of the tile router beyond the two rows that name
it, the electrical router, and the search engine `grid-dijkstra` were not
traced. The least window margin is given as its formula, not as a number
per benchmark.
