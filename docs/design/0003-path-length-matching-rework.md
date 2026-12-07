# 0003: A rework of the path-length matching

Status: **draft of a proposal** (2026-12-07). Sections 1, 2 and 4 are
written; the design, the effect on the pins and the slices (sections 3, 5
and 7) are open and are written before the first slice is cut. Nothing in
the code changes with this note.

Direction given by the repository owner on 2026-12-07, which this note
records and does not extend:

- The path-length matching gets a rework of its own. It comes after the
  general rework of the basic code
  ([open points](../reviews/2026-12-02-open-points.md)).
- The approach of ELITE (section 1.2) is integrated as far as it makes
  sense here.
- Other open code may be combined with it, and an improvement over ELITE
  that could stand as a contribution of its own is looked for.

## 1. Context

### 1.1 The matching today

`ARCHITECTURE.md` 2.13 describes the stage. In short: it runs after the
routing and before the realization. A group is every set of nets that
enters one component with two or more inputs; its target is the latest
arrival. Missing length is added as a comb of U-turns in a box beside one
straight run of an already routed net, planned by the kernel
(`crates/router-core/src/meander/`) in the free space that the routing
left.

What is short of the goals, each already a finding:

| Finding | What |
| --- | --- |
| `ARCHITECTURE.md` 2.17, known gaps | When no comb fits, the requirement ends as `no_candidate` and the run fails unless the group is declared unmatched. Nothing makes room: no neighbour is moved and no net is routed again. |
| `B6-14`, open point "Draw several meanders on one net" | One net carries one comb. A split over several runs is planned by the kernel and refused by the commit. |
| `B8-08` | The way of adding length is an enum with one variant; a second way touches four files. |
| `B5-04` | The acceptance compares booked lengths with booked lengths. The drawn polygon is measured by the logic harness and one end-to-end test only. |
| Decision 10 of the earlier decisions (pull request 36 lists them in `docs/adr/EARLIER.md`) | Matching together with planned crossings is not supported. |

### 1.2 ELITE

<https://github.com/O-EDA/ELITE>, commit `85183b6` (2026-07-10), BSD
3-Clause, Copyright (c) 2024 Xiaofei Yu. Yu, Wu, Yan, Tong, Ma: "ELITE:
Efficient Lookup Table-Assisted Routing Engine for Photonic Integrated
Circuits", ISEDA 2026. About 6,500 lines of Python and 2,600 of C++.

Its flow, from its README and a first reading of `engine/flow.py`:

1. The nets of a matching group are routed first, by A* on a Manhattan
   grid whose pitch is in the order of the bend radius (10 um in its
   cases).
2. Regions where the routes of the group run in parallel are found by a
   scan line.
3. In such a region the routes are *diffused*: neighbours are pushed apart
   and the missing length is added as detours and spirals in the room so
   made (`engine/detour_adapter.py`).
4. A lookup table, built once, holds for a displacement, a length and an
   end direction a path with few bends; pieces of a route are replaced
   from it where that lowers the largest loss (`engine/lut/`).
5. Bends are inserted until every route of the group has the same number
   of bends, and the rest length is padded by U-bends
   (`engine/bend_insertion.py`).
6. The nets outside the groups are routed afterwards around the matched
   ones, with rip-up and re-route.

Its seven cases (`cases/*/path.yml`: phased arrays, a delay line, two
bundles) end with a length difference of zero grid units; six of seven
with a bend difference of zero.

### 1.3 What differs

| | Here | ELITE |
| --- | --- | --- |
| When | after all nets are routed, in the room that is left | the matched nets first, the others around them |
| Room | taken as found | made by pushing neighbours apart |
| Group and target | derived from the circuit: arrivals through components, cascaded stages, delays shared upstream | a list of nets and one target length per case |
| What is equal | the length along the drawn curve, to 1e-6 um in the plan | the length in grid units and the number of bends |
| Geometry | bends of the routed radius at any place of the grid; crossings from a plan | Manhattan, one pitch |
| Crossings in a group | not supported (decision 10) | counted as loss; legal crossing types only |

## 2. Goals and non-goals

Goals, each under `PURPOSE.md` section 4:

- A group that cannot be matched in the room left is given room, or the
  run says why not (goal 1; today it only says so).
- The thirteen circuits of `docs/plm_baseline.json` stay matched (goal 2).
- Less inserted length and fewer bends for the same match (goal 3).
- One interface for "add this length to this net", with more than one
  implementation behind it (goal 5; `B8-08`).

Non-goals: a change to how groups and targets are derived from the
circuit; reading in other input formats; the electrical routing.

## 3. Design

Open. Candidates, none of them decided or measured:

1. **Make room (from ELITE).** When no comb fits, the routes of the region
   are pushed apart or the group is routed again with room reserved,
   instead of ending as `no_candidate`. This is also the content of
   decision 13 (route again when no meander fits), which is recorded and
   was never built.
2. **Several pieces of extra length on one net.** Needed by 1 and by the
   open point of `B6-14`.
3. **The number of bends as a second quantity (from ELITE).** Two routes
   of equal length and unequal bends differ in loss and, where the mode in
   a bend differs from the straight, in phase. Today the count is not
   compared within a group.
4. **A table of shapes (from ELITE)** in place of, or beside, the search
   over depths and insets in `crates/router-py/src/meander_py.rs`.

Where a contribution beyond ELITE could lie, to be shown by measurement
before it is claimed:

- Groups that depend on each other. ELITE matches a list of nets to one
  target. Here a delay added upstream is shared by every group behind it;
  making room for cascaded groups together is not covered by ELITE.
- Matching and planned crossings in one run (decision 10 is the gap).
- Exact length on curved geometry instead of grid units and bend counts.
- A comparison on both sets of circuits: the seven cases of ELITE read in
  here, and the thirteen circuits of this repository given to ELITE.

## 4. Alternatives considered

Other open code, from a search on 2026-12-07. The licence of each is to be
read again in its repository before any line is taken over.

| Code | What it does for matching | Licence as found | Use |
| --- | --- | --- | --- |
| kfactory, `routing/manhattan.py` and `optical.py` (gdsfactory's `route_bundle` wraps it) | nested rectangular loops in one segment of each route of a bundle, sized by the bend radius; no check against obstacles | MIT | the nesting of loops in a bundle |
| KiCadRoutingTools, `length_matching.py` | bumps on straight runs, longest first, rest carried to the next run, each bump checked for clearance, amplitude reduced until it fits | MIT | the carry-over between runs (candidate 2) |
| GridLess, `tuning.rs` | room for meanders reserved before the routing; amplitude by bisection | MIT | reserving room (candidate 1) |
| KiCad, `pns_meander_placer*` | tuned section between a prefix and a suffix, fit check, skew of pairs | GPL-3.0-or-later | ideas only; no code may be copied into this MIT repository |
| Wu et al., "Constraints-aware Adaptive Routing with Hybrid Waveguides for Photonic Integrated Circuits", ICCAD 2025 | detour units as multiples of the bend radius, inserted after a first route | no code found | ideas only |

Taking over ELITE as a whole was not considered further: its grid model
(one pitch, Manhattan) and its input (a list of nets with a target) do not
carry the circuits of this repository, whose groups come from the circuit
graph and whose routes cross by plan.

Code taken from a BSD or MIT source keeps its copyright notice; where it
goes (a file of third-party notices) is part of section 7.

## 5. Effect on the pins

Open. The thirteen rows of `docs/plm_baseline.json` hold the inserted
length and the drawn length; a rework that inserts less moves them, and
each move is re-pinned with its reason by the owner
([`CHANGES.md`](../standards/CHANGES.md)).

## 6. Checks

Open. Starting points: the statements of the stage `matched` in
`logic_checks/matching.py`; a measured, not booked, acceptance (`B5-04`)
would be the property this rework has to hold.

## 7. Slices

Open.
