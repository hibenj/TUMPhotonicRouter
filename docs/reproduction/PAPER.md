# Paper results: engine, provenance and reproduction

Branch `DATE2027-results` holds the engine that produced every row of ours
in the paper's results table (`EXPERIMENTS_TABLE_SOURCES.json` next to the
paper's `main.tex`, written by `scripts/results/paper_table.py`). The paper
is final; that branch exists so the numbers can be regenerated. The
sections from "The engine on this branch" on were written on it and
describe it; `main` has moved on by decisions on the code
([record 0007](../adr/0007-main-follows-code-decisions.md)) and is held to
[`../routed_results.json`](../routed_results.json).

## What the paper presented, and its terms

This document is the one place of the repository that speaks in the terms
of the paper ([design note 0002](../design/0002-names-and-pins-of-main.md)).
The code and the other documents use the names of the code; a test of the
sources (`tests/test_names_of_the_variants.py`) lists the few other files
that may hold a term of the paper, each with its reason. The sections below
this one stay as they were written, as the record of the paper's runs.

The paper compares three ways of handling the crossings of waveguides on
two families of circuits (Benes networks and ADEPT meshes), 27 cells of
ours in its results table, each with the number of crossings and the
length of the drawn waveguides.

| Term of the paper | In the code | What it is |
| --- | --- | --- |
| baseline | the discovering router, `discover` | crossings are discovered during the search; the search never receives a crossing plan |
| contribution 1 | the guided router, `guided` | a crossing plan made from the placement guides the search |
| contribution 2 | the tile router, `tiles` | crossing tiles are placed before the routing |
| LiDAR | the reference router of the comparison: Zhou, Zhu, Gu, "LiDAR: automated curvy waveguide detailed routing for large-scale photonic integrated circuits", ISPD 2025 (<https://github.com/ScopeX-ASU/LiDAR>) | the crossing modes `lidar-pure` and `lidar-guided` were named after it |

The command line takes `--configuration discover | guided | tiles` and
`--crossing-mode discover | guided`. It still accepts `baseline`,
`contribution1`, `contribution2`, `lidar-pure` and `lidar-guided` as
aliases and prints a line that names the new value.

Where the paper's numbers are reproduced: the branch `DATE2027-results`
and the tag `date2027-results` hold the engine that produced them; the
rest of this document describes that engine, the archived rows and the
commands. The numbers themselves are in
[`../paper_table_sources.json`](../paper_table_sources.json).

## The engine on this branch

- Kernel: the frozen baseline engine, commit `8ddde83` (`src/py_router.rs`
  restored to that state), plus one addition: the long-straight congestion
  penalty exemption for dense fan-out nets (commit `a181115`,
  `set_long_straight_exempt_net_ids`, `long_straight_weight_override`).
  `git diff 8ddde83 -- src/py_router.rs` shows nothing else.
- Contribution 2 configuration: `--preplaced-crossing-grids true`.
  The flow then switches the setting `search.long_straight_exempt_dense_fanout`
  on (unless `--set` switches it off), and `python/photonic_router/routing/` hands the
  nets with a static fan-out anchor on a dense multi-port instance to the
  kernel, which searches them with `long_straight_congestion_weight = 0`.
  Benes benchmarks have no dense instances, so the exemption is a no-op there.
- Not on this branch: Milestone 9 of the negotiated engine (span-scaled first
  budgets, retry budget after a rip-up, clean-probe escalation; commit
  `39ea78d`). It regresses the Benes ladder and was never part of the
  baseline / contribution 1 rows. See "Verification" for the mesh
  contribution 2 rows, which were archived with it in the kernel.
- Benchmark defaults: the flags `routing_flow.py <bench>` applies by itself (for
  the Benes and ADEPT rows `--crossings true --crossing-mode lidar-pure`, the
  static-stub fan-out access and the congestion settings) and the
  settings of the router live in `benchmarks/<name>.toml` (`[flags]`,
  `[config]`), one file per benchmark; the command line overrides them.
- Baseline (`--crossing-mode lidar-pure`) and contribution 1
  (`--crossing-mode lidar-guided`) run the kernel with no extra environment.
- Build: `.venv/bin/maturin develop --release` (`rust-toolchain.toml` pins
  the host's stable toolchain).

## Provenance of the archived rows (results/)

Every archive's `run.txt` records `commit=`. `--verbose-routes` only adds
per-route log lines; all lengths in the table are measured on the routed GDS.

| rows | benchmark files | commit | worktree | arguments |
|---|---|---|---|---|
| Benes 4x4 .. 32x32, baseline | `benes_<n>x<n>_flat` | 8ddde83 | frozen | `--crossing-mode lidar-pure` |
| Benes 4x4 .. 32x32, contribution 1 | `benes_<n>x<n>_flat` | 8ddde83 | frozen | `--crossing-mode lidar-guided` |
| Benes 4x4 .. 128x128, contribution 2 | `benes_<n>x<n>_flat` | 8ddde83 | frozen | `--preplaced-crossing-grids true --verbose-routes` |
| ADEPT 8x8, 16x16, baseline | `multiportmmi_<n>x<n>` | 96735e9 (= 8ddde83 minus a docs line) | main | `--crossing-mode lidar-pure` |
| ADEPT 32x32, 64x64, baseline | `multiportmmi_<n>x<n>` | 8ddde83 | main | `--crossing-mode lidar-pure` |
| ADEPT 8x8 .. 64x64, contribution 1 | `multiportmmi_<n>x<n>` | 8ddde83 | main | `--crossing-mode lidar-guided` |
| ADEPT 8x8 .. 32x32, contribution 2 | `multiportmmi_<n>x<n>` | a181115 (8ddde83 + Milestone 9 + exemption) | main | `--preplaced-crossing-grids true --verbose-routes` |
| ADEPT 64x64, 128x128, contribution 2 | `multiportmmi_<n>x<n>` | 7965428 (same engine as a181115) | main | `--preplaced-crossing-grids true --verbose-routes` |

The frozen worktree (`TUMPhotonicRouter-frozen`, detached at 8ddde83) carried
the `benes_<n>x<n>_flat.py` benchmark files and the switch-expanding
`benchmarks/benes.py`, byte-identical to this branch's copies.

LiDAR rows (`lidar_p300`, `lidar_p300_12h`, `lidar_p0*` archives) come from
the reference router via `scripts/results/lidar_12h*.sh` and the bridge in
`scripts/lidar_bridge/`; they are not reproduced by the script below.

### LiDAR on ADEPT 128x128 (run 2026-12-15)

The table has no LiDAR entry for ADEPT 128x128. Until 2026-12-15 that cell
had no run behind it: the input in LiDAR's format existed
(`benchmarks/multiportmmi_128x128/multiportmmi_128x128.yml` in LiDAR's
tree, from LiDAR's own generator with a die of 52000 by 25600 um), and no
script called it. `scripts/results/lidar_12h_adept128.sh` runs it twice,
one run after the other and alone on the machine, with the command, the cap
of 12 h and the threshold of the 12 h runs of September: a run is stopped
when less than 2 GB of memory are available. It reads the memory every 10 s
where `lidar_12h_adept64.sh` reads it every 60 s, stops the process group
of the run where that script stops the largest LiDAR process, and keeps a
trace per archive. The machine has 30.8 GB.

| archive under `results/multiportmmi_128x128/` | crossing price | ended | after | resident size of LiDAR at the stop | routing iterations |
| --- | --- | --- | ---: | ---: | ---: |
| `lidar_p300_12h/20261215-143515` | matched (`comp_LiDAR_x200`) | stopped by the memory rule | 125 s | 26.7 GB (1.3 GB available) | 0 |
| `lidar_p0_12h/20261215-143720` | 0 (`comp_LiDAR`) | stopped by the memory rule | 125 s | 26.9 GB (1.0 GB available) | 0 |

Both runs end before routing starts, and the crossing price makes no
difference. The last line of either log is "reading benchmark takes 7
seconds"; the line "initialize bitmap takes ..." that follows it in every
run that got further is not reached. In between LiDAR builds its map of
the die for the design-rule check (`drc/bitmap.py`, class `Bitmap`): one
Python object per grid cell. At a grid of 2 um the die of ADEPT 128x128
has 26000 x 12800 = 332.8 million cells, four times those of ADEPT 64x64
(83.2 million), where this step took 37 s in the 12 h run of 2026-09-18
and the whole run stayed within the machine's memory. The trace of either
run shows the resident size growing by about 0.2 GB per second from the
start to the stop.

What was measured and what was not: measured are the two stops, the sizes
and the last log line. That the memory goes into the map is read from
LiDAR's code and from the step the log stops in, not from a profile. How
much the map would need in all is not known, because the rule stopped the
run; by the rate of the 64x64 run about 84 % of the cells were made at the
stop, which would put the whole map at about 32 GB [estimated]. A machine
with more memory would get further, and these runs say nothing on the time
LiDAR would then need. So the statement these runs carry is "exceeds the
memory of a 30.8 GB machine before routing starts", not "times out".

LiDAR was the fork `hibenj/LiDAR` at `1eeeb11` under Python 3.12.3. The
archives hold the log, the memory trace (`watchdog.trace`), the marker
`OOM` and the one-line result `run.txt`.

### The empty cells of the baseline and of contribution 1

The table has no entry for the baseline and for contribution 1 on Benes
64x64, Benes 128x128 and ADEPT 128x128. What stands behind these cells
(Benes 64x64 noted 2026-12-15 from the work record of September 2026;
ADEPT 128x128 added 2026-12-16 from the author's account of the runs):

| benchmark | baseline | contribution 1 |
| --- | --- | --- |
| Benes 64x64 | did not converge: at a limit of 4 h the run stood at route 671 of 768 (2026-09-13); on the engine of 2026-09-15 it was stopped by hand after 2 h 40 min, in the second round of the repair | did not converge: failed in the repair after 64 min (2026-09-13); on the engine of 2026-09-15 it ran into the limit of 4 h, with the second round of the repair reached after 2 h 18 min |
| Benes 128x128 | not run: contains Benes 64x64, which did not converge, as a subproblem | not run: contains Benes 64x64, which did not converge, as a subproblem |
| ADEPT 128x128 | did not converge: after 4 h the run was still in the same repair loop (reported by the author; engine version not recorded, run not archived) | did not converge: after 4 h the run was still in the same repair loop (reported by the author; engine version not recorded, run not archived) |

These runs were not made to completion and are no measurement of a time:
on Benes 64x64 both configurations hung in the repair of the routing, the
rounds in which nets are ripped up and routed again, and were ended by the
limit or by hand. They were made on the engine as it was on those days and
on the switch-level netlist (`benes_64x64`), not on the engine `8ddde83`
and the flat netlist of the table's Benes rows, and they were not repeated
there. No archive of them lies under `results/`. The entries for ADEPT
128x128 were added on 2026-12-16 from the author's account of the runs; the
work record of September 2026 does not hold them. Benes 128x128 was left
without a run after Benes 64x64 did not converge.

## Reproduction

```
scripts/results/reproduce_paper.sh            # all rows of ours, sequential
scripts/results/reproduce_paper.sh ladder     # Benes ladder only, all three configurations
scripts/results/reproduce_paper.sh c2-mesh    # the five mesh contribution 2 rows
.venv/bin/python scripts/results/compare_results.py results_paper docs/routed_results.json
```

Archives go to `results_paper/` (`RESULTS_ROOT`), never to `results/`, so
the paper's archives stay the latest under their labels. The comparison
requires the verdict of each run (`ok=yes` in its SUMMARY line, since
2026-12-02), is exact on crossing count and GDS length and requires zero
verifier errors. An archive from before that date has no verdict and is a
mismatch unless `--archives-without-verdict` is given;
routing-loop time is printed as a ratio and not compared, since it depends
on the machine. `paper_table.py results_paper <main.tex>` would regenerate
the table from a full reproduction (the LiDAR columns then need the LiDAR
archives copied or linked into that root).

`compare_results.py ... --with-bounds` adds two columns: the
placement-derived lower bound on crossings (band inversions between the
component columns, `scripts/results/crossing_lower_bound.py`, stored in
`docs/paper_crossing_bounds.json`) and the excess of the reproduced count
over it, "realised minus unavoidable". The bound is exact for any routing
that keeps every net inside the band between its two component columns,
which all 17 paper benchmarks allow (no net joins non-adjacent columns). On
the 27 cells the excess is 0 everywhere except multiportmmi_64x64 in
lidar-pure (217 realised, 209 unavoidable, +8), which both contributions
close.

The path-length-matching flow (heater_s_mod and the twelve cascades) has
its own baseline and short gate of the same pattern, `scripts/results/
plm_baseline.sh`, `plm_table.py` and `plm_gate.sh` against
`docs/plm_baseline.json`: see `docs/reproduction/PLM.md` (phase 6 slice 0).

## Verification (2026-09-22, commits bb317c9..bcc86e8, `results_paper/`)

`reproduce_paper.sh` in the order ladder, c2-mesh, mesh-base,
benes-large (sequential, 12:52-16:59, machine otherwise idle): all 27
cells of ours reproduced, every one exact on crossing count and GDS
length (to the archived 0.001 um), zero verifier errors, routing-loop time
ratio 0.92-1.14 to the archives. `compare_paper.py` output:

| benchmark | config | crossings paper/repro | GDS length um paper/repro | errors | t_loop ratio | status |
|---|---|---|---|---|---|---|
| benes_4x4_flat | lidar-pure | 2 / 2 | 9484.511 / 9484.511 | 0 | 1.09 | ok |
| benes_4x4_flat | contribution1 | 2 / 2 | 9475.187 / 9475.187 | 0 | 1.06 | ok |
| benes_4x4_flat | contribution2 | 2 / 2 | 9475.255 / 9475.255 | 0 | 1.01 | ok |
| benes_8x8_flat | lidar-pure | 16 / 16 | 31418.224 / 31418.224 | 0 | 1.13 | ok |
| benes_8x8_flat | contribution1 | 16 / 16 | 31312.203 / 31312.203 | 0 | 1.06 | ok |
| benes_8x8_flat | contribution2 | 16 / 16 | 31348.89 / 31348.89 | 0 | 1.06 | ok |
| benes_16x16_flat | lidar-pure | 88 / 88 | 92323.991 / 92323.991 | 0 | 0.92 | ok |
| benes_16x16_flat | contribution1 | 88 / 88 | 92106.172 / 92106.172 | 0 | 1.02 | ok |
| benes_16x16_flat | contribution2 | 88 / 88 | 93654.793 / 93654.793 | 0 | 1.05 | ok |
| benes_32x32_flat | lidar-pure | 416 / 416 | 270827.61 / 270827.61 | 0 | 1.05 | ok |
| benes_32x32_flat | contribution1 | 416 / 416 | 270872.224 / 270872.224 | 0 | 1.04 | ok |
| benes_32x32_flat | contribution2 | 416 / 416 | 277886.703 / 277886.703 | 0 | 1.06 | ok |
| benes_64x64_flat | contribution2 | 1824 / 1824 | 1159313.33 / 1159313.33 | 0 | 1.04 | ok |
| benes_128x128_flat | contribution2 | 7680 / 7680 | 4938323.005 / 4938323.005 | 0 | 0.99 | ok |
| multiportmmi_8x8 | lidar-pure | 33 / 33 | 25160.335 / 25160.335 | 0 | 1.13 | ok |
| multiportmmi_8x8 | contribution1 | 33 / 33 | 25073.626 / 25073.626 | 0 | 1.07 | ok |
| multiportmmi_8x8 | contribution2 | 33 / 33 | 26319.97 / 26319.97 | 0 | 1.05 | ok |
| multiportmmi_16x16 | lidar-pure | 63 / 63 | 90200.066 / 90200.066 | 0 | 1.14 | ok |
| multiportmmi_16x16 | contribution1 | 63 / 63 | 89586.04 / 89586.04 | 0 | 1.04 | ok |
| multiportmmi_16x16 | contribution2 | 63 / 63 | 96331.277 / 96331.277 | 0 | 1.03 | ok |
| multiportmmi_32x32 | lidar-pure | 121 / 121 | 336038.575 / 336038.575 | 0 | 1.11 | ok |
| multiportmmi_32x32 | contribution1 | 121 / 121 | 334816.567 / 334816.567 | 0 | 1.01 | ok |
| multiportmmi_32x32 | contribution2 | 121 / 121 | 360764.408 / 360764.408 | 0 | 1.01 | ok |
| multiportmmi_64x64 | lidar-pure | 217 / 217 | 1305628.208 / 1305628.208 | 0 | 1.07 | ok |
| multiportmmi_64x64 | contribution1 | 209 / 209 | 1302769.96 / 1302769.96 | 0 | 1.06 | ok |
| multiportmmi_64x64 | contribution2 | 209 / 209 | 1408033.109 / 1408033.109 | 0 | 0.97 | ok |
| multiportmmi_128x128 | contribution2 | 311 / 311 | 5573562.981 / 5573562.981 | 0 | 1.08 | ok |

all reproduced cells match

Notes: the five ADEPT contribution 2 rows were archived with Milestone 9
in the kernel and reproduce exactly without it, so Milestone 9 never
influenced the paper's rows and stays absent from this branch. Benes
128x128 with contribution 2: loop 912 s (archive 925 s); the wall time was
5443 s until 2026-09-25, when the speed-up of the verifier on large layouts
took its verification from 4,265 s to 33 s (run wall 912 s), with the verification
report byte-identical. LiDAR rows are not covered.

## Insertion loss of the rows (evaluated 2026-12-16)

The paper states the highest insertion loss of any path from a circuit
input to a circuit output. This section says how those values were
computed and how to compute them again.

The engine of the tag `date2027-results` did not write what the loss
needs. Three commits on top of the tag (`ae9a0b40`, `fb5286b1`,
`30bec2bf`, the head of the branch `DATE2027-results`) add it. The first
writes, for every routed net, its length, its bend angle and its crossings
to `net_loss_terms.json` next to the verification reports; it only counts,
and no route, order or geometry changes. The other two add the scripts
`insertion_loss.py` and `insertion_loss_table.py` under `scripts/results/`
of that branch. The tag stays on the commit that produced the paper's
rows.

    net loss  = length_um * 1e-4 * A + (bend_degrees / 90) * B + crossings * C
    path loss = the net losses on the path + the device loss of every instance on it

| Parameter | Value | Source |
| --- | --- | --- |
| A, propagation | 1.5 dB/cm | LiDAR publication (arXiv 2410.01260, Table 2) and LiDAR's code |
| B, bend | 0.01 dB per 90 degrees | LiDAR's code |
| C, crossing | 0.52 dB | LiDAR publication, Table 2; LiDAR's own evaluation in its logs uses 0.5 |
| devices, ADEPT | Y-branch 0.3, MZI 1.2, MMI 0.1, heater 0.05, straight 0.03, grating coupler 2.0 dB | LiDAR's benchmark files |
| devices, Benes | 2x2 MMI 0.3, heater 0.1, grating coupler 2.0 dB | the bridge that writes the Benes benchmarks for LiDAR (`export_benes_spec.py` under `scripts/lidar_bridge/` of that branch) |

The path is taken by the rule of LiDAR's evaluation: the netlist as a
directed graph, every instance on a path counted once, the first and the
last included, and the maximum over all paths.

All 27 cells of ours were run again on the head of that branch. Every
rerun has the paper's number of crossings, a GDS length equal to the
paper's to 0.001 um, exit code 0 and no verifier error; eight cells were
run on two machines and agree. LiDAR was not run again: its six finished
rows are evaluated from the archived logs of the paper's runs, with the
same script and the same parameters. As a check, the script reproduces
the maximum insertion loss LiDAR printed for each of the six when it is
given LiDAR's own crossing loss of 0.5 dB.

Highest path loss in dB, in brackets the crossings on that path; "--"
where the paper's table has no row:

| Benchmark | LiDAR | baseline | contribution 1 | contribution 2 |
| --- | --- | --- | --- | --- |
| Benes 4x4 | 7.74 (2) | 7.65 (2) | 7.64 (2) | 7.64 (2) |
| Benes 8x8 | 12.68 (8) | 12.56 (8) | 12.49 (8) | 12.53 (8) |
| Benes 16x16 | 21.97 (22) | 21.76 (22) | 21.68 (22) | 21.83 (22) |
| Benes 32x32 | -- | 39.63 (52) | 39.61 (52) | 39.86 (52) |
| Benes 64x64 | -- | -- | -- | 76.01 (114) |
| Benes 128x128 | -- | -- | -- | 147.99 (240) |
| ADEPT 8x8 | 17.34 (16) | 18.30 (18) | 18.26 (18) | 18.30 (18) |
| ADEPT 16x16 | -- | 25.38 (30) | 25.30 (30) | 25.39 (30) |
| ADEPT 32x32 | 37.26 (50) | 37.25 (50) | 37.24 (50) | 37.39 (50) |
| ADEPT 64x64 | 59.09 (88) | 60.01 (90) | 56.93 (84) | 57.14 (84) |
| ADEPT 128x128 | -- | -- | -- | 99.10 (153) |

What the paper's sentence rests on: on the eight benchmarks that all
three configurations of ours complete, contribution 1 and contribution 2
differ from the baseline by at most 0.23 dB, except on ADEPT 64x64, where
they are lower by 3.08 dB and 2.87 dB. That difference follows from the
crossings: the baseline has 90 on its worst path, the two contributions
84. All configurations pass the same devices on a path, so the values
differ by the waveguides only, and one crossing at 0.52 dB weighs as much
as 3.5 mm of waveguide.

Two things to keep in mind when reading the table:

- The values depend on the parameters. With 0.1 dB per crossing every
  difference shrinks (ADEPT 64x64: 22.30, 21.68 and 22.14 dB for the
  three configurations of ours).
- LiDAR's row of ADEPT 8x8 has two crossings fewer on its worst path. Its
  layout of that row routes two nets beyond the output couplers, and its
  layout of ADEPT 64x64 holds one net with a design rule violation, which
  is not on its worst path.

To compute the values again, check out the branch `DATE2027-results`, run
its `scripts/results/reproduce_date2027.sh` (the archives then hold
`net_loss_terms.json`) and call `insertion_loss_table.py` as its
docstring says; it needs the benchmark files of LiDAR and the Benes
descriptions the bridge writes. One cell, the baseline on ADEPT 64x64,
takes about 55 minutes on the workstation of the paper's runs, close to
the limit of one hour that script sets for a run; on a slower machine the
limit has to be raised.

## Where the archives are

The reproduction roots are not in git. The paper's run (`results_paper/`, produced on commit 960d0ee, tag `date2027-results`) is attached to the GitHub release of that tag as `results_date2027.tar.gz` (36 MB, SHA256 in the release's `SHA256SUMS`); fetch and unpack it in the repository root with

    gh release download date2027-results -p 'results_date2027.tar.gz'
    tar xzf results_date2027.tar.gz

Every other root named below was an intermediate re-verification whose numbers are recorded here; the roots themselves were deleted on 2026-09-25.

## Re-verification on the restructuring branch

The entries below are records of their day. Up to 2026-12-07 the comparison
was `compare_paper.py` against `docs/paper_table_sources.json`, in which a
cell whose numbers had moved on purpose carried a `current` block. Since
then the numbers this branch is held to are in `docs/routed_results.json`
(the same numbers, the seven moved cells with their `since`), the script is
`compare_results.py`, and the paper's file holds the paper's numbers only.

- 2026-09-23, commit c57bf31 (Milestone 1 of the restructure of the router into readable modules, September 2026: every environment variable became a typed configuration field): all 27 cells exact on crossings and GDS length, 0 verifier errors, loop-time ratio 0.88-1.05 (`results_m1_check/`, 10:49-14:38).
- 2026-09-23, commit 235be3f (Milestone 3: one `NetSearch` interface, the kernel split into `src/search/astar/`, the loop rewritten as `kernel::run`, the Dijkstra oracle engine): all 27 cells exact, 0 verifier errors, loop-time ratio 0.90-1.05 (`results_m3_check/`, 19:04-22:56).
- 2026-09-24, commit 59cd76f (Milestone 4: the negotiated loop as 241 lines over named policies, loop-level tests): all 27 cells exact, 0 verifier errors, loop-time ratio 0.88-1.04 (`results_m4_check/`, 23:59-03:50).
- 2026-09-24, commit f8a711b (Milestone 5: the Python session as typed stages, `route_benchmark`/`route_schematic`, `python -m photonic_router route`): all 27 cells exact, 0 verifier errors, loop-time ratio 0.90-1.05 (`results_m5_check/`, 06:39-10:34).
- 2026-09-24, commit e1ea40f (Milestones 6 and 7: tests per module, fixtures, architecture and configuration documents): all 27 cells exact, 0 verifier errors, loop-time ratio 0.88-1.18 (`results_m7_check/`, 11:43-15:36).
- 2026-09-24, commit 26ce54b (Milestone 8: legacy repair engine, window/collision crossing modes and dead helpers removed): all 27 cells exact, 0 verifier errors, loop-time ratio 0.91-1.05 (`results_m8_check/`, 18:56-22:48).
- 2026-09-25, commit 7f3e4fa (verifier plan, Milestones 2 to 4: residue and pair-check bucket indexes, one realization router per pass, record regions without a scratch component): all 27 cells exact, 0 verifier errors, loop-time ratio 0.89-1.05, all 43 verification reports byte-identical to `results_m8_check/` (`scripts/results/compare_verification_reports.sh`), verifier total 5,207 s to 140 s, run 2 h 27 min instead of 3 h 51 min (`results_verifier_check/`, 02:09-04:36).
- 2026-11-05, commit 60f4957 (speed pass phase 9 closed: rounds 1 and 2 exact, window ladder default window 0 only): 24 cells exact on crossings and GDS length, three cells at their `current` block (ADEPT 32x32 contribution 1 334827.361 um, ADEPT 64x64 baseline 213 crossings / 1305375.37 um, ADEPT 64x64 contribution 1 1302768.792 um), 0 verifier errors, loop-time ratio 0.35-0.80 against the paper's archive (cda-server-4 `TUMPhotonicRouter-s4/results_default/`, 15:29-16:45).
- 2026-11-05/06, commit ce06082 (one crossing legality, phase 4 decision 1; run as the switch-on variant of 60f4957, which the switch-free head reproduces exactly on the nine gate cells): 20 cells exact, seven at their new `current` block (Benes 32x32 baseline 270835.316 um and contribution 1 270879.93 um, ADEPT 8x8 baseline 25171.624 um and contribution 1 25090.058 um, ADEPT 32x32 contribution 1 334811.783 um, ADEPT 64x64 baseline 211 crossings / 1305454.237 um, ADEPT 64x64 contribution 1 1302746.103 um), no cell gains a crossing, 0 verifier errors, loop-time ratio 0.35-0.81 (cda-server-4 `TUMPhotonicRouter-s4/results_unified_default/`, 22:53-00:10).
- 2026-11-30, commit aac3fec (rework phase 1 closed: the Python package split, silent fallbacks removed, a crossing event without a kernel verdict is an error): 20 cells exact, seven at their `current` block (the same seven as ce06082), 0 verifier errors, 27 runs with exit code 0, loop-time ratio 0.33-0.84 (cda-server-4 `TUMPhotonicRouter-p1/results_phase1_final/`, 15:30-16:07, four groups in parallel).
- 2026-12-01, commit b1b990b (rework phase 2: the 23 functions of `router-core` over 120 lines split, the A* kernel loop, the move legality and the crossing rule among them): 20 cells exact, the same seven at their `current` block, 0 verifier errors, 27 runs with exit code 0, loop-time ratio 0.33-0.84, as on aac3fec (cda-server-4 `TUMPhotonicRouter-p1/results_phase2_final2/`, 04:42-05:19).
- 2026-12-01, commit b9c2c09 with the newest packages the bounds of `pyproject.toml` allow (gdsfactory 9.51.0, kfactory 3.0.4, klayout 0.30.14, numpy 2.5.5, scipy 1.18.1, shapely 2.2.0, pydantic 2.13.5; before: 9.43.0, 2.5.3, 0.30.9, 2.3.4, 1.17.1, 2.1.2, 2.12.5): 20 cells exact, the same seven at their `current` block, 0 verifier errors, 27 runs with exit code 0, loop-time ratio 0.34-0.92 beside a full check on the same machine (cda-server-4 `TUMPhotonicRouter-deps/results_deps/`, 01:07-01:46).
- 2026-12-01, commit c3741ea (rework phase 2, the two inventory items: a crossing search always names its reservation set, a committed net has one centerline entry; with the newest packages as in the entry above): 20 cells exact, the same seven at their `current` block, 0 verifier errors, 27 runs with exit code 0, loop-time ratio 0.33-0.85 (cda-server-4 `TUMPhotonicRouter-deps/results_inventory/`, 12:20-12:57).
- 2026-12-01, commit 121ae66 (the logic cleanup: a crossing event's point is always in micrometres, the fields and statistics no code used are gone, meanders planned edge by edge keep clear of each other, thirteen Python functions split; with the newest packages as above): 20 cells exact, the same seven at their `current` block, 0 verifier errors, loop-time ratio 0.32-0.84 (cda-server-4 `TUMPhotonicRouter-deps/results_logic_cleanup/`).
- 2026-12-23, with the change of design note 0013 (a rollback takes back all a commit added; the kernel of its commit apart from the text of an error): all 27 cells route with 0 verifier errors at the pinned crossing counts, 22 at the pinned length and five shorter, which are pinned anew: `benes_16x16_flat` guided 92094.853 um, `multiportmmi_8x8` discover 25163.136 um and guided 25073.63 um, `multiportmmi_16x16` discover 90187.056 um, `multiportmmi_64x64` discover 1305442.338 um; loop-time ratio 0.39-1.06 (the owner's laptop, not kept, 13:29-16:30).
