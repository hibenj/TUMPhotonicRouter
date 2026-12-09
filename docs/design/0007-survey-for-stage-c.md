# 0007: A survey for stage C, the router in question

Status: **survey of 2026-12-09; no design, nothing decided.** Stage C of
[design note 0006](0006-inventory-and-rework-proposals.md), section 5, is
a new version of the router that is to be clearly better than LiDAR, and
it starts with a survey as wide as can be had. This is the first pass of
that survey. It ends in ten directions, each with the cheapest experiment
that would show whether it pays, and in a proposal for the first one.

## 1. How it was made, and how far to trust it

One reading of the web on 2026-12-09, by a search agent. Every page went
through a tool that returns an extract, not the raw text. Three levels are
kept apart below:

- **read**: the whole document was processed that way;
- **abstract**: an abstract, a search snippet or a README only;
- **background**: not opened in this pass; stated from general knowledge.

No statement of this note was checked a second time against its source,
and no number of another router was reproduced. A conclusion that is the
survey's own and not a source's is marked **inferred**. Before a design
rests on one of these statements, its source is read again.

## 2. What the published routers do

| Router | Mechanism in one line | Level | Code |
| --- | --- | --- | --- |
| LiDAR 2.0 ([arXiv 2505.17239](https://arxiv.org/abs/2505.17239)) | grid A* with headings, crossings found in the search, staggered ports, reuse of repeated modules | read | [open](https://github.com/ScopeX-ASU/LiDAR), MIT |
| LiDAR 3.0, electrical ([arXiv 2509.23764](https://arxiv.org/abs/2509.23764)) | a coarse plan keeps an order of the nets on every edge; a path that inverts an order is pruned; the detailed search follows the plan with a distance penalty | read | none found |
| PROPEL ([arXiv 2607.29543](https://arxiv.org/abs/2607.29543)) | grid search with a potential field and a growing window; routes kept and replayed after a small change of the placement; matching as a pass afterwards | read, in part | on request |
| ELITE ([repository](https://github.com/O-EDA/ELITE)) | A* for matched groups, then detour regions, a table of patterns, bends and U-bends added last | abstract (README) | open, BSD |
| Exact-length search on programmable meshes ([arXiv 2509.23463](https://arxiv.org/abs/2509.23463)) | a search for a path of exactly L segments, detours first | read | none |
| Optical networks on chip (PROTON, PLATON, PlanarONoC, ToPro, GLOW) | placement and routing together; PlanarONoC decides the embedding first and so bounds the crossings | abstract, GLOW read | none found |
| kfactory and gdsfactory routing | connectors for one bundle or one pair (Manhattan, all-angle, S-bend, Dubins), no crossings, collisions reported and not resolved | read | open, MIT |

What the survey draws from this (**inferred**): all published photonic
routers are sequential grid searches with rip-up and fixes afterwards.
None has a global stage that plans the crossings, none is free of a grid,
none optimises the loss of the worst path directly, and length matching is
always a pass after routing. The newest one, PROPEL, is reported about 2.5
times faster than LiDAR 2.0 and equal or worse in length and loss on most
shared cases. Among the sources read, no result goes beyond 32x32 ports
for a Benes network (**inferred**: section 6 lists what was not read);
this router routes 128x128.

The numbers of LiDAR 2.0 a comparison needs, as its paper gives them: a
loss of 1.5 dB/cm, 0.005 dB per 90-degree bend and 0.52 dB per crossing,
reported as the largest loss of a path; a grid of 2 um at a radius of
5 um; Benes 32x32 compact with 1,024 nets in 251 s at 36.56 dB.

## 3. Ideas from outside photonics

| Field | Idea | What it would change here | Level |
| --- | --- | --- | --- |
| Motion planning | Hybrid A*: a heuristic that is the larger of a table of turn-limited costs without obstacles and a distance that sees the obstacles; a closed-form curve tried straight to the goal | the heuristic of the search; the last move into a port | read, first pages |
| Motion planning | State lattices; MeshA* shares the collision check of moves with a common start | a larger set of moves (more headings, Euler bends with their real footprint, S-bends everywhere) at a bearable cost | background; MeshA* read |
| Motion planning | Dubins and clothoid curves | a lower bound from pin to pin; a final connector | read (gdsfactory) |
| Circuit boards | Topological ("rubber-band") routing: nets as sequences of crossed edges of a triangulation, each edge keeping the order of its nets; the geometry is made afterwards by tightening | the grid itself, for the global stage or for all of it | abstract and one project description |
| Circuit boards | Escape routing as a flow or a small exact problem | the fixed fan-out stubs | abstract |
| Circuit boards | Length matching by giving each net a region first, then meanders by dynamic programming ([arXiv 2407.19195](https://arxiv.org/abs/2407.19195)); matching as area assignment (BSG-Route) | the meander pass after routing | read; abstract |
| Programmable logic | Negotiated congestion with a weight per net from its criticality | the worst path's loss as the objective | abstract |
| Many agents | Conflict-based search; repair of a large neighbourhood with conflicts as the first cost | the ordered rip-up | read (pipe routing), abstract |

## 4. Ten directions, each with its cheapest experiment

Ranked by the survey; the ranking is **inferred**.

1. **A global stage that fixes the order of the nets on every cut and
   prices a crossing as an inversion.** For a layered network the smallest
   number of crossings between two columns is the number of inversions
   between their port orders, so a bound exists per benchmark.
   *Experiment:* the bound and an order-consistent plan for Benes 16x16
   and 32x32 and ADEPT 32x32, against today's crossing plan and LiDAR's
   published crossings on the critical path. No detailed routing needed.
2. **The loss of the worst path as the objective**, by a weight per net
   from its slack. *Experiment:* the weight in today's negotiation, on the
   cases LiDAR publishes.
3. **A detailed search guided softly by the global route, with the pair
   of heuristics of Hybrid A*.** *Experiment:* the table of turn-limited
   costs for today's moves, expansions counted on one 64x64 case.
4. **Repair of a neighbourhood in place of the ordered rip-up.**
   *Experiment:* one rip-up round replaced on the hardest compact case.
5. **Matching by construction:** matched nets get the same bends and the
   same crossings and differ in one straight that is trimmed; the area is
   reserved in the global stage. *Experiment:* one matched group, against
   ELITE's open case.
6. **Port escape as an optimisation.** *Experiment:* one dense column as
   a small exact problem, against the fixed stubs.
7. **A group of nets with one order at both ends routed as one wide
   net.** *Experiment:* the fan-in of a Clements mesh.
8. **More moves, each with its loss.** *Experiment:* 22.5-degree headings
   and S-bends on one spacious case.
9. **No grid at all:** the rubber-band representation with a tightening
   that keeps the bend radius. The highest gain and the highest risk; no
   photonic router does it. *Experiment:* the plan of 1 for an 8x8 case,
   tightened with arcs.
10. **Routes kept and replayed after a small change.** *Experiment:*
    three devices moved on a routed 32x32 case.

Combinations the survey names: 1 with 3 and 4 is a complete router of
three stages and the lowest risk; 1 with 6 and 7 is one data structure
(the order of the nets on a cut) that would replace the stubs, the
crossing plan and the tiles; 9 sits on top of 1.

## 5. What this router already has that the survey did not weigh

The survey was given a short description of this router and did not read
its code. Three things of section 4 exist here in some form, and the first
experiment has to measure against them, not against nothing:

- a crossing plan made before routing (`crossing_demand.py`,
  `crossing_plan.py`) and crossings pre-placed on tiles, which none of
  the routers read has (**inferred**, with the same limit); direction 1 is
  the question of how far these are from a bound;
- routing up to 128x128 ports;
- path-length matching in the flow.

## 6. Not read

The ELITE paper and its two predecessors (their host timed out; ELITE is
known from its README only). PlanarONoC, ToPro, PROTON, PLATON and
O-Router (known from papers that cite them). The routing documentation of
Nazca, Luceda beyond snippets, Siemens, Cadence and SiEPIC. In PROPEL, the
construction of its potential field and its ablation. From general
knowledge and not opened: any-angle search, state lattices, PathFinder,
conflict-based search, incremental search, river routing.

## 7. Proposed next

The first experiment of section 4: the bound on crossings and an
order-consistent plan for three benchmarks, against today's crossing plan.
It needs no new router, takes days, and says whether a global stage has a
gap to win. It runs beside stage B and changes no code of the router.

## 8. Open

1. Whether "clearly better than LiDAR" is measured on LiDAR's own
   benchmarks and loss model, on this router's, or on both.
2. Which of the directions the owner wants looked at first, if not the
   one of section 7.
