# Decisions made before 2026-12-01 that the code still cites

The records of this folder start on 2026-12-01. Earlier decisions were
written into [`CHANGELOG.md`](../../CHANGELOG.md) and into comments, some
with a number, most with a date only (finding `E5-01` of the review of
2026-12-02). This file lists the ones that the package or the kernel cites
today, so that a reader finds them in one place: what was decided, as the
citing text states it, where it is cited, and whether the code does it.

It is a list, not a set of records: the context and the alternatives of
these decisions were not written down in the repository, and they are not
reconstructed here. A decision of this list that is changed gets a record
of its own, which names the line it supersedes.

Found by a search for "decision" and "owner rule" with a date or a number
in `python/` and `crates/` on 2026-12-07.

## Crossings

| When | Decision | Cited in | State |
| --- | --- | --- | --- |
| 2026-09-02 | On the main routing path, a route without a crossing event that is clean at both validation levels is an ordinary route; it is not discarded for having no crossing. | `engine/search_calls.rs` (`accept_clean_zero_event`), a test in `engine/crossing_reservation.rs` | in force |
| 2026-09-03 | An approach move whose diagonal halo touches a perpendicular partner without an intersection inside the move is rejected as contact; the move that contains the intersection records the crossing. | a test in `search/astar/crossing_rules/tests.rs` | in force |
| 2026-09-04 | There are two crossing modes, `lidar-pure` and `lidar-guided`; pre-placed crossing structures are a flag of the flow, not a mode. Exactly one of the three configurations runs at a time. | `crossings/crossing_modes.py`, `cli.py` | in force; the names are open by [record 0007](0007-main-follows-code-decisions.md) |
| 2026-09-04 | The number of discounted crossings of one planned pair is not limited by default: a limit of one changed no route on any benchmark and cost 7.5 % more search on `benes_32x32`. | `crossings/crossing_plan_record.py` | in force |
| 2026-09-08 | With the crossing plan as guidance, the nets are routed in the order `plan-crossings-hybrid` (nets rich in planned crossings first, inside small layers): better or equal on every benchmark. | `records/route_order.py` | in force |
| 2026-09-15 (a) | The crossings of a probe are found on the realized centerlines, not on the grid waypoints. | a test in `engine/crossing_reservation.rs` | in force |

## Negotiation and repair

| When | Decision | Cited in | State |
| --- | --- | --- | --- |
| 2026-09-15 | A net that has never failed gets one retry before probe and rip-up run. | no longer cited; `first_retry` is removed | superseded by [record 0027](0027-a-net-that-has-not-failed-is-searched-once.md) |
| 2026-09-24 | The final crossing repair calls the kernel's negotiated repair loop, the only batch entry point; the legacy repair loop is gone. | `routing/verify_repair.py` | in force; see also [record 0003](0003-final-crossing-repair.md) |

## Path-length matching (decisions 10 to 13, 2026-11-05)

| No. | Decision | Cited in | State |
| --- | --- | --- | --- |
| 10 | Path-length matching together with the crossing-aware search is not supported; the flow warns when both are asked for. | `CHANGELOG.md`; the warning is in `flow.py` | in force |
| 11 | A benchmark names the groups it leaves unmatched on purpose. A residual there is reported (`plm_over_tolerance`) and the run finishes; a residual in any other group fails the run. | `routing/api.py`, `flow_options.py` | in force |
| 12 | The trait `RegisteredMeanderPlanner` and its one implementation are deleted; the free functions of `meander/plan.rs` are the planner. | `CHANGELOG.md` | in force |
| 13 | A reroute as feedback when no meander candidate is found. | `CHANGELOG.md` | **withdrawn** by the owner on 2026-12-08, never built: none of the 13 pinned cells reaches the case. Whether a reroute is the answer is looked at in the rework of the path-length matching ([issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40)) |

## Electrical routing

| When | Decision | Cited in | State |
| --- | --- | --- | --- |
| 2026-10-05 | The detour of a pad wire is its centerline length minus the monotone path through its own corridor lane. | `electrical/metrics.py` | in force |

## The repository

| No. | Decision | Cited in | State |
| --- | --- | --- | --- |
| 20 (2026-11-05) | The licence is MIT. | `LICENSE`, `pyproject.toml`, `CITATION.cff` | in force |
| 21 (2026-11-05) | The agent layer (`.agent/`, `.claude/`, `AGENTS.md`) is not part of the public tree. | `.gitignore` | in force for `.agent/` and `.claude/`; narrowed on 2026-12-22 by record [0025](0025-a-tracked-map-for-agents-and-an-advisory-full-check.md): a map for agents (`CLAUDE.md`) is tracked |
| 24 (2026-11-05) | The venue of the paper is not named in file names and texts while the review is double-blind. | `CHANGELOG.md` | in force |

## Cited as a decision of the agent workflow, confirmed by the owner

`engine/crossing_reservation.rs` (a test, "coordinator decision,
2026-09-14") cites a decision of the agent workflow: after a commit, a
crossing without a registered event is a violation
(`require_registered_events`). The code does it. The owner confirmed it as
a decision on 2026-12-08: a crossing that the bookkeeping does not know
would make the reported number of crossings wrong without a word. The
comment in the kernel still names the coordinator; it is reworded with the
other comments of the kernel
([issue 52](https://github.com/hibenj/TUMPhotonicRouter/issues/52)).

## What this list does not hold

The comments of the package, the kernel, the scripts and the tests cite
plan files of the agent layer in 129 places (finding `B3-02`), most often
the restructuring plan of 2026-09-22. Those files are outside the
repository by decision 21. What of their reasoning a reader of the code
needs is not moved in by this list.
