# 0003: Request values in place of long argument lists; the largest files

Status: **agreed by the repository owner on 2026-12-09**, with the
proposed side of each of the three choices of section 4. Written from
[issue 49](https://github.com/hibenj/TUMPhotonicRouter/issues/49); nothing
of the design is built.

## 1. Context

Rule 5.2 of `standards/CODING.md` allows a function seven arguments and no
tuple type that clippy calls complex. On 2026-12-08 a run of clippy without
the two workspace-wide allows of `Cargo.toml` finds:

- 63 functions with more than seven arguments: 39 that carry an `#[expect]`
  and 24 that only the workspace-wide allow covers;
- 12 functions with a complex tuple type, all covered only by the allow.

The comment at the two allows in `Cargo.toml` speaks of 40 functions and 9
tuple types; it is older than this count.

The 63 fall into six families. The argument names repeat inside a family,
which is what makes a request value possible:

| Family | Where | Functions | Arguments | What repeats |
| --- | --- | --- | --- | --- |
| Planning of meanders | `meander/plan.rs`, `meander/search.rs`, `router-py/src/meander_py.rs` | 15 | up to 22 | the registered geometries, their open cells and indices, the prefix sums and the grid; the rules of a meander (least straight, least segment, largest height, box depths, side, clearance) |
| Search of one net | `search/astar/simple_route.rs`, `kernel.rs`, `dense.rs`, `search/test_support.rs` | 8 | up to 10 | obstacle map, primitives, source, target, opened cells, configuration, radius and exempt cells of the dynamic expansion |
| Expansion of a search node | `search/astar/expansion.rs`, `kernel.rs`, `crossing_rules.rs`, `cost.rs`, `grid_dijkstra.rs` | 15 | up to 21 | the state, its extension, its cost and reference; the candidate move and its verdict; diagnostics and statistics |
| Correction of the ends | `engine/endpoint_correction.rs`, `router-py/src/lib.rs` | 7 | up to 11 | net, route or centerline, width, core radius, opened and exempt cells, the two port points |
| Trace lines | `search/astar/diagnostics.rs`, `engine/diagnostics.rs`, `engine/search_calls.rs` | 5 | up to 11 | the values one line prints |
| Constructors and entry points of the binding | `router-py/src/types.rs`, `lib.rs`, `static_obstacle.rs` | 6 | up to 43 | every field of a configuration, one argument each |

Seven functions stand alone (the repair of the negotiation, the commit,
the check of a crossing route, the geometry of a bend). The counts are of
2026-12-08 and include the receiver where there is one.

The largest files of the kernel are `geometry_realization.rs` (5,443
lines), `search/astar/simple_route.rs` (3,401), `engine/crossing_reservation.rs`
(3,093), `search/astar/expansion.rs` (2,723) and `meander/plan.rs` (2,571);
of the package `plm/meander_planning.py` (2,060),
`crossings/preplaced_crossing_grids.py` (1,695), `routing/route_jobs.py`
(1,649) and `records/route_types.py` (1,569).

## 2. Goals and non-goals

Goals (goal 5 of `PURPOSE.md` section 4; goals 1 to 4 must not move):

- A call of the kernel says what it asks for: a named value per concern
  in place of a list in which two neighbouring integers can be swapped
  without an error.
- The exceptions of rule 5.2 fall to zero and the lint holds the result.
- A file of the kernel holds one concern of `ARCHITECTURE.md` section 2.

Non-goals:

- No change of what a function computes. Every slice moves and groups.
- The signatures the package calls (`router-py`) change only where the
  typed boundary of issue 47 is decided; see choice 4.3.
- The planning of meanders is not grouped here if the rework of issue 40
  replaces it; see choice 4.2.
- The 13 fields of the session state of the package (`session_state_fields`)
  are a separate piece.

## 3. Design

**One request value per family, owned by the module that answers it.** A
value is a struct with named fields that borrows what it does not own. It
is built at the entry of the family and handed down by reference, so the
inner functions lose their lists without a copy of the data.

- *Search of one net*: `SearchRequest` (source, target, opened cells) and
  `SearchSpace` (obstacle map, primitives, configuration, the dynamic
  expansion's radius and exempt cells). The five helpers of
  `test_support.rs` become one that takes the two.
- *Correction of the ends*: `EndpointCorrectionRequest` (net, width, core
  radius, opened and exempt cells, the two port points); the route or the
  centerline stays an argument, since it is what differs between the four
  functions.
- *Expansion of a node*: the functions already share a context value.
  What is still passed one by one (state, extension, cost, reference;
  candidate and verdict) becomes `Current` and `Move`.
- *Trace lines*: one struct per line, formatted by a method. The call
  site builds it only when the trace is on, as today.
- *Meanders*: `MeanderRules` and `RegisteredSpace`, if choice 4.2 says so.

**The files follow the request values.** Once a family has its value, the
functions that take it are one module. `geometry_realization.rs` splits
into the centerline of a route, the correction of its ends, the polygon,
and the splice of a meander; `simple_route.rs` and `expansion.rs` split
along the families above. A split is a move of whole functions with their
tests; no line inside a function changes in the same commit.

## 4. Alternatives considered, and three choices

Decided on 2026-12-09: the proposed side of 4.2, 4.3 and 4.4.

**4.1 How the grouping is done.**

- *A request value per family (proposed).* Costs a struct and a
  construction per family; removes the exception and names the concern.
- *Split the functions until each has seven arguments.* Rejected as the
  general way: the long lists come from data that travels through, not
  from functions that do too much; a split passes the same list twice.
- *A builder per call.* Rejected: it hides a forgotten argument until the
  run, where a struct literal fails to compile.
- *Leave the lists and keep the exceptions pinned.* Possible. It costs
  nothing and holds new code to the rule; the 63 stay as they are.

**4.2 Meanders: now, or with issue 40.** The family is the largest (15
functions, up to 22 arguments). Issue 40 reworks the path-length matching
and may replace the planner. *Proposed:* leave the family for issue 40 and
group the other five now. *Alternative:* group it now, so that the rework
starts from readable code; the work is lost where the rework replaces it.

**4.3 The binding: here, or with issue 47.** The constructors of
`types.rs` take 20 and 43 arguments because Python passes every field of a
configuration. A request value there is the typed boundary. *Proposed:*
the binding keeps its exceptions until issue 47 is designed; this note
changes only `router-core`. *Alternative:* do both together; one design
note for both, and a larger change.

**4.4 The order of grouping and splitting.** *Proposed:* group a family,
then split its file. The split is then along values that exist.
*Alternative:* split first by the sections of `ARCHITECTURE.md`; quicker to
show, but the modules import each other's long lists.

## 5. Effect on the pins

No routed result may move, and none is expected to: no slice changes what
is computed. Each slice passes `scripts/check.sh --full`, which compares
the nine gate cells and the cells of the path-length matching with their
pins. The family "expansion of a node" is the inner loop of the search:
there a value passed by reference can change what the compiler inlines.
Its slices are also run on all 27 cells, and their loop times are compared
with the run before the slice; a slice that slows a cell by more than the
spread of two runs of the same commit is not merged.

`rust_exceptions` falls with every slice and is re-pinned in it.

## 6. Checks

- `clippy::too_many_arguments` and `clippy::type_complexity` at warning
  level for the workspace, without a workspace-wide allow; the measure
  `rust_exceptions` of the quality ratchet at zero for `router-core` when
  the last slice is merged.
- A new measure of the ratchet for the length of a file, pinned at the
  largest file that is left, if the owner wants the split held.
- The tests of each family run unchanged; a slice that needs a test
  changed for more than the call is too large.

## 7. Slices

1. The exceptions at the places that need them; the two workspace-wide
   allows removed (no design; a pull request of its own).
2. Correction of the ends: the request value; four functions.
3. Search of one net: the two values; `test_support.rs` to one helper.
4. Trace lines: one struct per line.
5. Expansion of a node: `Current` and `Move`; with the 27-cell run.
6. The seven single functions.
7. Split of `geometry_realization.rs`; then `simple_route.rs` and
   `expansion.rs`, one file per pull request.
8. Meanders and the binding, as choices 4.2 and 4.3 say.
