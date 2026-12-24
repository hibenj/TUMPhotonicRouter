# Glossary

The words the documents and the code use with one meaning. Each entry says
what the word means here and points to the place that describes it; the
description is there and is not repeated here. Section numbers are those
of [`ARCHITECTURE.md`](ARCHITECTURE.md) unless another document is named.
Where a section uses a word without saying what it means, the meaning is
taken from the code, and the entry names the record or class it is taken
from.

## The run

| Word | Meaning here | Described in |
| --- | --- | --- |
| benchmark | A circuit the router can be run on: a module under `benchmarks/` with a `build_schematic()` and a file `benchmarks/<name>.toml` with its defaults. | 2.1, 8.2 |
| schematic | The input: instances, their placements and the nets between their ports. | 1 |
| net | One connection between two ports. The router draws it as one waveguide. | 1 |
| flow | The sequence of stages from the schematic to the GDS file, `photonic_router.flow.route_circuit`. | 2 |
| stage, phase | A stage is one step of the flow. The routing session is one stage, and its nine steps are called phases. | 2, 2.4 to 2.12 |
| session | One run of the nine phases on one design. | 2.4 to 2.12 |
| kernel | The Rust part (`crates/router-core`), which the Python package calls through `photonic_router._rust`. | 1, 7 |
| configuration | One of the three ways to handle crossings that the paper compares: `discover`, `guided` and `tiles`. The older names are listed in section 6 and nowhere else. | 6 |
| `discover` | The search finds its crossings itself; no plan informs it. | 2.3, 2.7 |
| `guided` | The crossing plan of the placement guides the search: costs, the order of the nets and which searches may cross. | 2.7 |
| `tiles` | The crossings are placed as components before routing, and the router connects them without crossing. | 2.3 |
| SUMMARY line | The one line every run ends with. Its field `ok` is the verdict of the run. | 2.16 |
| verdict | Whether a run is in order (`ok=yes`), and with it the exit code. | 2.16, [decision 0006](adr/0006-the-verdict-of-a-run.md) |

## The placement and the crossings

| Word | Meaning here | Described in |
| --- | --- | --- |
| column | A maximal set of instances whose placed x-extents overlap or touch. | 2.3 |
| band | The vertical strip of free chip between two neighbouring columns. | 2.3 |
| wall | One of the two sides of a band, each formed by a column. | 2.3 |
| confined net | A net whose two ends point into the same band from its two walls. | 2.3 |
| passage | A y-interval of a column that none of its instances occupies. | 2.3 |
| portal | The join between a passage and a band beside its column. | 2.3 |
| region graph | The columns, bands, passages and portals of one placement. | 2.3 |
| crossing demand | Which nets of a placement must cross, derived from the order of their ends on the two walls of a band. | 2.3 |
| crossing plan | The crossing demand turned into an ordered list of crossing events. | 2.7 |
| crossing event | One planned or one found crossing of two named nets. | 2.7, 2.9 |
| lane | One net of a band, with its top-to-bottom position on each of the two walls. A *crossing lane* is a lane that takes part in a crossing. | 2.3; `LaneRank` in `crossings/crossing_plan.py` |
| level | One column of crossings inside a band; the crossings of a band are spread over its levels. | 2.3 |
| crossing tile | A crossing component placed before routing, under `tiles`. | 2.3 |
| X array | The structure that builds a band's crossings from 45-degree tiles, one per planned pair. | 2.3 |
| column grid | The structure that builds a band's crossings from axis-aligned tiles with pre-wired corners. | 2.3 |
| stub (of a tile) | A piece of a crossing lane between a port and a tile or between two tiles. Under `tiles` the stubs are the nets the session routes. | 2.3 |
| run-out | The straight piece a waveguide needs on both sides of a crossing. | 1 |

## The ports

| Word | Meaning here | Described in |
| --- | --- | --- |
| port access | The cells in front of a port that its own net may enter although they lie inside a clearance. | 2.6, 2.7 |
| footprint (of a port) | The cells a port keeps for its access. | 2.7 |
| fan-out | The spreading of the nets that leave one instance with many ports close together. | 2.6 |
| runway | The approach lane of a port: the cells in front of it that a route uses to leave or reach it. Dense ports get runways of staggered lengths. | 2.6, 2.7; `PortFootprints` and `DenseRunways` in `routing/products.py` |
| stub (of a fan-out) | A fixed piece of waveguide in front of a dense port. A route to that port starts at the stub's anchor. | 2.6; `FanoutStubs` in `routing/products.py` |
| endpoint correction | The step that joins a route, which ends on a cell centre, to the exact position of the port. | 2.10 |

## The search and the loop

| Word | Meaning here | Described in |
| --- | --- | --- |
| grid, cell, state | The chip is searched on a grid of cells. A state is a cell with a heading. | 2.5, 4 |
| obstacle map | What occupies each cell: components, committed routes and their clearance. | 2.4, 2.9 |
| clearance | The distance that has to stay free around a waveguide or a component. | 1, 2.4 |
| engine | An implementation of the single-net search. A* is the one in production. | 4 |
| window | The part of the grid one search is limited to, around the net's two ends. | 4 |
| budget | The number of iterations one search may spend before it gives up. | 5 |
| commit | To write a found route into the obstacle map, so that later nets see it. | 2.9 |
| negotiation loop | The rounds in which the nets are routed one after another, and failed ones lead to others being removed and routed again. An ordered rip-up and reroute: nets never share a place at a price, as they do in the negotiated congestion of PathFinder. | 5 |
| rip-up | To remove a committed route so that another net can pass; the removed net is routed again. | 5 |
| probe | The question the loop asks for a failed net: which committed nets block it. It changes nothing. | 5 |
| history, congestion | Costs a cell collects over the rounds, so that later searches avoid contested places. | 2.9, 4 |
| net order | The order in which the nets are handed to the loop. | 2.8 |
| handoff | The phase that hands the kernel the jobs as it will see them, and the static cells. | 2.8 |
| realization | The step from a route on the grid to the polygon in the layout. | 2.12 |

## Path lengths and heaters

| Word | Meaning here | Described in |
| --- | --- | --- |
| path-length matching (PLM) | Making the optical paths of a group equally long by inserting extra length. | 2.13 |
| matching group | The paths that are to be equally long. | 2.13 |
| meander | The extra length inserted into a waveguide, drawn as a comb of bends. | 2.13 |
| heater | A component with electrical terminals that are wired to pads on a metal layer. | 2.15 |

## The checks

| Word | Meaning here | Described in |
| --- | --- | --- |
| oracle | Whatever a check compares the code's result with. | 8.1 |
| pin | A number or a file that a check holds; a change that moves it has to say why. | [`../CONTRIBUTING.md`](../CONTRIBUTING.md), [`standards/CHANGES.md`](standards/CHANGES.md) |
| gate | A check that routes pinned benchmarks and compares the results with the pins. | [`../CONTRIBUTING.md`](../CONTRIBUTING.md) |
| cell (of the results) | One benchmark under one configuration, with its pinned numbers. Not a grid cell. | [`reproduction/PAPER.md`](reproduction/PAPER.md) |
| ratchet | A set of quality measures that may improve and may not get worse. | [`standards/CODING.md`](standards/CODING.md) |
| logic harness | The checks of what each stage hands to the next, `scripts/logic_check.py`. | 8.1, [`standards/LOGIC_REVIEW.md`](standards/LOGIC_REVIEW.md) |
| named fallback | A second way a stage takes when its first way fails, registered by name and counted. | 2.17 |
| slice | One change small enough to be checked and committed on its own. | [`standards/CHANGES.md`](standards/CHANGES.md) |
