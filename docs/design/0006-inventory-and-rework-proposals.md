# 0006: An inventory of the router and the reworks it suggests

Status: **proposal of 2026-12-09; the three stages of section 5 and the
aim of stage C are the repository owner's (2026-12-09), the contents of
the stages and the order inside them are proposed.** The
repository owner asked for the goals to be set and the way to be chosen
along them (2026-12-09). This note is the list the goals are chosen from:
what each building block is for, how well it does it today, how other
routers do the same, and what a rework would aim at. Section 4 holds the first measurements, section 5 the structure the work
follows, and section 6 is open.

## 1. How it was made

Three readings on 2026-12-09, of the state of pull request 126: the Python
package, the kernel, and the published routers. They were read, not run:
no statement below is a measurement unless it says so. A statement marked
**checked** was read again at the place it names; one marked **inferred**
is a conclusion from the code that no run has confirmed; a statement about
another router is as its paper or documentation says, and the three papers
of the ELITE line could not be opened (their host did not answer), so what
is said of them comes from their abstracts.

## 2. The building blocks

### 2.1 Fine as they are

The move primitives (`primitives.rs`), the obstacle map
(`obstacle_map.rs`, with its consistency checker), the routing session and
its phases (frozen products, one test per phase), the crossing plan
(`crossing_demand.py`, `crossing_plan.py`), the photonic verification, the
static obstacle map and the loading of a benchmark. The heater-metal
router is sound in structure; its risk is that each of its four heuristics
was written for one layout ([issue 54](https://github.com/hibenj/TUMPhotonicRouter/issues/54)).

### 2.2 The search of one net

A search over (x, y, heading) with turn primitives derived from the bend
radius. This is the model of LiDAR, the published reference for photonic
detailed routing, and no other source suggests a better one for a grid.

- Without 45-degree turns the heuristic is the Euclidean distance
  (`heuristic.rs`, `docs/COST_WEIGHTS.md`; **checked**). The Manhattan
  distance is also a lower bound there and larger, so the search expands
  more states than it must (**inferred**; the gain is not measured).
- A state is closed once and not reopened. That the heuristic allows this
  was shown on three fixtures and two comparisons with the Dijkstra engine
  when this was written; a test over 3,600 random maps shows it since
  (section 4).
- A search that fails does not say why. "The window was too small", "the
  budget ran out" and "no route exists" lead to the same rip-up
  (**inferred**).
- `simple_route.rs` (2,067 lines before its tests) holds a second set of legality rules
  for the straight, L and Z routes, and its own comment says the two sets
  are not unified.
- LiDAR adds S-bend moves near the target for ports that are less than a
  bend radius off the grid line, and reports that they remove its last
  violations. Here the same case is handled after routing, by the endpoint
  correction (`verify/endpoint_correction.py`, 842 lines, and its passes in
  `routing/finalize.py`).

### 2.3 The negotiation between nets

- It is an ordered rip-up and reroute, not the negotiation of PathFinder:
  only a net that failed sees the history cost, and the history is cleared
  twice (after two rounds without progress, and on the second global
  rip-up). The result depends on the net order (**inferred**).
- The numbers of the loop have no recorded derivation: history weight 2,
  increment 1, the long-straight penalty, the proactive congestion
  (`docs/COST_WEIGHTS.md` says so; **checked**).
- A braid repair saves seven fields of the router by hand and clones the
  whole obstacle map; a field that was forgotten once showed as phantom
  crossings (the comment in `braid.rs` records it).
- `commit_history_increment` is documented as "reset to 0 when the batch
  finishes" (`engine/mod.rs`) and no code resets it (**checked**: it is
  written at the start of a batch and in tests only). A commit after the
  first batch still adds history. Whether that moves a result is not known.
  (Reset since, without a moved result: section 4.)
- LiDAR routes the nets of one device and side as a group, reserves room
  for the group's unrouted nets, and on a conflict reorders the chain of
  blocking nets. Its ablation names the reserved room as what removes the
  violations on Benes circuits.

### 2.4 Crossings in the search

About 4,300 lines without their tests (`crossing_rules.rs`,
`crossing_reservation.rs`), with 71 unit tests of their own.

- One route is searched, then judged twice more (on the grid and on the
  realized geometry). A route the judgement refuses ends the attempt; the
  search is not told what to avoid. How often that happens on the gate
  cells is not counted.
- That the three judgements apply the same rule is read from the code and
  checked by nothing (`docs/ARCHITECTURE.md`, invariant 7).
- Whether a move may cross depends on the path behind it, which the key of
  a closed state does not hold. A cheaper path with a worse history can
  therefore close a state for a path that would have stayed legal
  (**inferred**; no case is known).
- The pre-placed crossing grids have no counterpart in the literature read.
  The closest idea is to fix the order of the nets on every edge of a
  coarse grid before the detailed routing (the electrical router of the
  LiDAR group).

### 2.5 Fan-out at dense ports

`routing/route_jobs.py`, 1,626 lines.

- Three ways for one concern (`static-stubs`, `legacy-runway`, none), and
  the default is the one named legacy, while all 22 benchmark files that
  set the mode choose `static-stubs` (**checked**).
- Its two lane spacings (11 and 3 cells) have no derivation
  ([issue 116](https://github.com/hibenj/TUMPhotonicRouter/issues/116)).
- No test names the geometry of a stub; it is covered through whole
  sessions only.
- LiDAR gives a formula for the same thing (a reserved length per port
  that rises towards the middle of the side, from the port index, the grid
  size and the bend radius) and reports it as its largest single lever
  against violations.

### 2.6 Records and statistics

- Records far above the size the coding standard asks for (about 15
  fields): `RouteAttemptRecord` 81, `RouteSearchSummary` 73,
  `RouteTimingBucket` 70. Sixty counters stand in all three under the same
  name (**checked**), and the two largest functions of the package copy
  them field by field.
- A realized crossing travels as a dictionary, and its verdict is a text
  whose prefix (`legal_`, `illegal_`) is tested in six modules.
- 284 annotations of an untyped dictionary, the largest counted debt of
  the Python side; about 90 of them in the five files of the realized
  crossings.

### 2.7 Path-length matching

[Issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40).
`plm/meander_planning.py` is the largest file of the package (2,067
lines). A net carries one meander, so a split of the last pass cannot be
drawn (`docs/ARCHITECTURE.md` names it). The methods found:

| Method | Where | Fit for this router |
| --- | --- | --- |
| loops put into one chosen segment after routing | kfactory | what exists here, without a check that they fit |
| a region per net first, then meanders inside it by dynamic programming | length matching on circuit boards | the most thorough where obstacles are many |
| a search for a path of an exact length | routing of programmable meshes | native to a grid, one net at a time |
| "diffuse-based" iterative detours, with a table of patterns | ELITE and its predecessor | not read; needs the papers |

### 2.8 Smaller findings

- Public methods of the obstacle map that only tests call, or nothing
  (**checked** for three: `clear_dynamic_blocking_in_cells_for_nets`,
  `clear_dynamic_clearance_in_cells`, `clone_with_expanded_dynamic_obstacles`).
- Traces take 8 to 11 % of the lines of the search's hot path and are why
  its functions take up to 21 arguments; no test compares a run with and
  without a trace.
- The constructor of the binding's configuration takes 41 arguments, 28 of
  them diagnostics ([issue 47](https://github.com/hibenj/TUMPhotonicRouter/issues/47)).
- `gds/` is 2,100 lines of reading a foundry GDS, used by one script and
  one test: a tool that lives in the package of the run
  ([issue 41](https://github.com/hibenj/TUMPhotonicRouter/issues/41)).
- The endpoint correction lives under `verify/` and is a step of routing.

## 3. The reworks, in a proposed order

Each has a goal that can be measured. "Gate" means the routed results may
move, so the pins are compared and the owner sees a change before it is
pinned.

| # | Rework | Goal | Moves results |
| --- | --- | --- | --- |
| 1 | **Measure before rebuilding.** A test that compares the search with the Dijkstra engine on random maps; a count of routes refused after the search, per gate cell; the reason of a failed search as a value. Fix or correct `commit_history_increment`. | the inferred weaknesses of 2.2 to 2.4 become numbers; 2 and 5 to 7 are ordered by them | no (the history fix: gate) |
| 2 | **One record of search counters**, used three times; a typed realized crossing with its verdict as an enumeration. | `records/route_types.py` below 600 lines; untyped dictionaries from 284 to below 150; no prefix test left | no |
| 3 | **Fan-out with one way.** `static-stubs` as the only mode, its spacings derived from clearance, width and bend radius (LiDAR's formula as the comparison), stub geometry under unit tests. | one mode, no alias table, no unexplained spacing; `route_jobs.py` split | gate |
| 4 | **The search.** The Manhattan heuristic without 45-degree turns; simple routes judged by the kernel's own legality; S-bend moves near the target tried against the endpoint correction. | fewer expansions per routed net at equal cost; one set of legality rules | gate |
| 5 | **The negotiation.** An undo log in place of saved fields and a cloned map; one policy for the history with each number measured; groups and reserved room as LiDAR has them, tried. | no clone per repair, lower peak memory; every number of the loop has a measurement | gate |
| 6 | **Crossings in the search.** One rule, proven equal at its three places by a test; the refusals of step 1 brought to zero. | zero routes refused after the search on the 27 cells | gate |
| 7 | **Traces apart from the search.** One sink for events; the binding's configuration in the three groups of the kernel (this replaces slice 6 of design note 0004). | no function of the search above 8 arguments; a test that a trace changes no route | no |
| 8 | **Path-length matching** (issue 40), **reading circuits** (issue 41), **the interface** (issue 42). | a design note each, with its own measure | their own |

Why this order: 1 is days and decides the rest. 2 changes no result and
shrinks what every later rework touches. 3 comes before the tiles and the
crossings because the tiles are placed on the fan-out anchors. 4 to 6 are
the algorithm and are ordered by what 1 finds. The file splits of design
note 0003 follow each rework instead of going first, so that no file is
split that is then rewritten.

## 4. What the first measurements found

Row 1 of the table, measured on 2026-12-09. Three of its four parts are
done; the reason of a failed search as a value is not.

**The search is right.** A test routes 3,600 random requests with the A*
search and the Dijkstra engine (pull request 129): wherever both route,
the costs are equal, with each of the three heuristics. The doubt of 2.2
about the closed set is answered for the search without crossings.

**A search loses a route when its first path crosses itself.** The check
is made after the search, on the first path that reaches the goal, and the
search ends without a route though another path may exist. 124 of the
3,600 random requests end so; on the nine paper cells one search does.
The random requests ask for loops far more often than a circuit does.

**Few routes are refused after the search.** Counted with markers in a
kernel built for the purpose, per run: the routes a search found, and
those refused afterwards.

| Cell | Way | Routes found | Refused after the search |
| --- | --- | --- | --- |
| Benes 4x4, 8x8, ADEPT 8x8 | discover | 290 | 8 |
| the same | guided | 282 | 2 |
| the same | tiles | 428 | 0 |
| Benes 16x16, ADEPT 16x16 | discover | 590 | 11 |
| the same | guided | 576 | 1 |
| the same | tiles | 980 | 0 |
| ADEPT 32x32 | discover | 458 | 1 |
| Benes 32x32 (stopped after 270 s) | discover | 492 | 10 |

Every refusal is of one kind: the committed route fails the check of its
realized crossings and is rolled back. No commit was refused by the
obstacle map, and no route of the crossing search failed its validation
before the commit. The refused routes are under 3 % of the routes found
in every row, and none where the crossings are planned on tiles.

**The history increment was never reset** (2.3). It is now (pull request
130); no pinned result moved.

What follows for the order of section 3:

- Row 6 (crossings in the search) loses its urgency. Its goal stays right
  but is worth few routes; the test that the three judgements apply one
  rule is the part to keep, and it fits into row 4.
- Row 4 (the search) gains a part: a search that does not end at a first
  path that crosses itself.
- Rows 2 and 3 are untouched by the measurements and stay next.

## 5. Three stages

The table of section 3 put three kinds of work into one row of numbers.
The repository owner asked on 2026-12-09 for them to be parted by the size
of the change: for now the router keeps what it does, the issues are
resolved and the features built in; after that the router itself may be
put in question, "how the grid is built etc.", and that is a new version.
The split is the owner's. The contents of each stage and the order inside
it are proposed.

Where the rows of section 3 went: row 1 is done and belongs to no stage
(three parts in section 4; the fourth, the reason of a failed search as a
value, with pull request 132 after section 4 was written); rows 2 and 7 are stage A; row 3 and the three
works of row 8 are stage B; rows 4 to 6 are stage C. Where section 4
speaks of the order of the rows, this section replaces it.

### Stage A: tidy, with the behaviour unchanged

Days each. Rows 2 and 7 of section 3 (one record of counters, a typed
realized crossing, traces apart from the search), the typed boundary
([issue 47](https://github.com/hibenj/TUMPhotonicRouter/issues/47)), names
([issue 52](https://github.com/hibenj/TUMPhotonicRouter/issues/52)) and the
file splits
([issue 49](https://github.com/hibenj/TUMPhotonicRouter/issues/49)).

Not done as a block before stage B: each part is done where the next
feature lands, so nothing is tidied that the feature then rewrites.

### Stage B: features and issues, on the router as it is

Weeks each. In the proposed order:

| # | Work | Size | Why here |
| --- | --- | --- | --- |
| 1 | Fan-out with one way and derived spacings (row 3, [issue 116](https://github.com/hibenj/TUMPhotonicRouter/issues/116)) | medium | the tiles and the reading of a circuit rest on it |
| 2 | Reading circuits and a GDS ([issue 41](https://github.com/hibenj/TUMPhotonicRouter/issues/41)) | medium | every later feature is checked on more circuits than the pinned families |
| 3 | Path-length matching ([issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40)) | large | the feature named first by the owner; needs the papers and a measure (section 6) |
| 4 | A verifier that reads the written GDS ([issue 55](https://github.com/hibenj/TUMPhotonicRouter/issues/55)) | medium | beside 3: it is what makes 3's results trusted |
| 5 | Circuits outside the pinned families, run time and memory ([issue 51](https://github.com/hibenj/TUMPhotonicRouter/issues/51), [issue 50](https://github.com/hibenj/TUMPhotonicRouter/issues/50)) | medium | |
| 6 | The graphical interface ([issue 42](https://github.com/hibenj/TUMPhotonicRouter/issues/42)) | large | last: it sits on an interface that has stopped moving |
| 7 | Installable by a second person, documentation ([issue 56](https://github.com/hibenj/TUMPhotonicRouter/issues/56), [issue 57](https://github.com/hibenj/TUMPhotonicRouter/issues/57)) | medium | then the first stable release |

Two things are not held back by "the router as it is":

- An error of today's router is fixed when a circuit meets it, also where
  the fix is in the algorithm (the search that ends at a path crossing
  itself, section 4).
- A feature changes the kernel where it needs to (several meanders on one
  net, a search for a length).

### Stage C: the router in question

A new version. Rows 4 to 6 of section 3 belong here, and the heater-metal
router ([issue 54](https://github.com/hibenj/TUMPhotonicRouter/issues/54)):
the grid and its moves, the negotiation between nets, crossings as a part
of the search.

The aim is the owner's: a router clearly better than LiDAR. LiDAR is one
source among many and not the measure; section 2 leans on it more than
stage C should. Stage C starts with a survey as wide as can be had (other
open routers of photonics, of circuit boards and of chips, the papers
behind them, and ideas of this project's own or combined from several) and
a design note of its own. The measurements of section 4 are its first
inputs: the search is right and few routes are refused after it, so
stage C is not needed to repair today's router.

## 6. Open

1. Whether the order inside stage B is the one to follow.
2. What "works" means for the path-length matching: which circuits, which
   tolerance, and whether the number of bends is matched as well.
3. The papers of ELITE and its two predecessors have to be read before
   issue 40 is designed; they could not be fetched.
4. Whether the routed results of the paper stay the reference once a
   rework moves them, or the frozen state alone holds them.
