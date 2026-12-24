# TUMPhotonicRouter

[![CI](https://github.com/hibenj/TUMPhotonicRouter/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/hibenj/TUMPhotonicRouter/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Python 3.12](https://img.shields.io/badge/python-3.12-blue.svg)
![Rust stable](https://img.shields.io/badge/rust-stable-orange.svg)

A grid-based waveguide router for photonic integrated circuits. It takes a
placed [gdsfactory](https://gdsfactory.github.io/gdsfactory/) schematic
(instances, placements, nets between ports) and writes a routed GDS in which
every net is a waveguide that keeps the bend radius and the clearance, and
every crossing of two waveguides is a crossing cell.

- **Single-net search**: A* over grid states `(x, y, heading)` with eight
  headings and a primitive set of straights, 45-degree and 90-degree bends of
  one fixed bend radius (rounded up to whole grid cells); a straight/L/Z
  shortcut is tried before the search.
- **Legal crossings**: two waveguides may cross only perpendicularly, with a
  straight margin on both sides; each realized crossing becomes a crossing
  component in the GDS.
- **Negotiated rip-up and reroute**: the nets are routed one after another;
  a failing net asks who blocks it, rips them up, and the loop iterates
  with history costs until every net routes. The order of the nets
  enters the result.
- **Pre-placed crossing grids**: the crossings a placement forces (band
  inversions between component columns) can be placed as crossing tiles
  before routing, so the rest routes crossing-free.
- **Path-length matching**: the routed lengths are analysed along the light
  path and meanders are inserted where a group of paths must arrive equal.
- **Heater electrical routing**: heater terminals, a common bus, pad
  planning and pad wires on a metal layer, with their own verification.

The search, the routing database and the meander planner are Rust
(`crates/`); gdsfactory integration, the stage sequence, verification and
every artifact are Python (`python/photonic_router/`).

## Install

Needs a stable Rust toolchain (`rust-toolchain.toml` selects `stable`;
install it with [rustup](https://rustup.rs)) and Python 3.12 (the version CI
runs). From the repository root:

```bash
python3.12 -m venv .venv
.venv/bin/pip install -e ".[dev]" pytest     # builds the Rust extension through maturin
.venv/bin/pip install -e ".[ui]"             # optional: the server of the local page (user guide, section 10)
.venv/bin/maturin develop --release          # rebuild after a change under crates/
```

The extension lands at `python/photonic_router/_rust.abi3.so`. Windows hosts
without Visual Studio: [`docs/WINDOWS_RUST_TOOLCHAIN.md`](docs/WINDOWS_RUST_TOOLCHAIN.md).

## Quick start

```bash
.venv/bin/python -m photonic_router route benes_8x8_flat --configuration discover
# the same command line through the repository-root shim:
.venv/bin/python routing_flow.py benes_8x8_flat --crossing-mode discover
```

The benchmark name is a module under `benchmarks/`; its defaults
(`benchmarks/<name>.toml`) are applied first and any flag given on the
command line overrides them. The routed layout is written to
`build/routed_<benchmark>.gds`, the verification reports to
`build/verification/`, and the run ends with one grep-able line:

```text
SUMMARY benchmark=benes_4x4_flat ok=yes nets=40 failed_attempts=2 detours=- verifier_errors=0 verifier_warnings=0 plm_groups=- plm_over_tolerance=- meander_inserted_um=- gds_length_errors=- plm_measured_spread_um=- electrical_heaters=- electrical_pads=- electrical_failed_wires=- electrical_ok=- total_s=2.1
```

`ok=yes` says that every part the run was asked for is in order (the
photonic verification, path-length matching, heater routing) and that the
written layout, read back from disk, holds the circuit (every net
connected, nets meeting only at crossings, no route on a foreign
component; the line `gds connectivity check:` of the output), and the exit
code of the run is 0 exactly then (1: the result is not in order, 2: a
wrong input, 3: a net without a route, 70: an internal defect; from
Python, `route_benchmark` raises `RunNotInOrderError` for a run that
finished and is not in order, and `run_file` returns the same answer as
a value, `RunResult.end`);
`verifier_errors=0` is the photonic part of it; `failed_attempts` counts
search attempts that failed and that the negotiation later repaired (a run
with every net routed can have some); `-` means the
stage did not run. Path-length matching and heater routing are on by default
for `heater_s_mod` (see `benchmarks/heater_s_mod.toml`):

```bash
.venv/bin/python -m photonic_router route heater_s_mod
```

Boolean flags take a value (`--path-length-matching true`). Every flag and
setting, with its default, is in [`docs/CONFIGURATION.md`](docs/CONFIGURATION.md);
`--debug-svgs all` writes obstacle and per-route SVGs under `build/`.

## Benchmarks and the paper numbers

`benchmarks/` holds Benes networks (`benes_<n>x<n>`, and the `_flat`
variants with every switch expanded into its primitives), ADEPT-style
multiport-MMI meshes (`multiportmmi_<n>x<n>` and their band slices),
path-length-matching cascades (`cascade_{8,12,16}_*`), heater benchmarks
(`heater_s_mod`, `heater_single`, `heater_lanes_*`) and a Clements mesh.

The router handles crossings in one of three ways; `--configuration` names
them, and exactly one runs at a time:

| `--configuration` | expands to | what it does |
| --- | --- | --- |
| `discover` | `--crossing-mode discover` | crossings are discovered during search |
| `guided` | `--crossing-mode guided` | the placement's crossing plan guides costs and order |
| `tiles` | `--preplaced-crossing-grids true --verbose-routes` | crossing tiles are placed before routing |

The three were compared in a paper, which calls them baseline,
contribution 1 and contribution 2; `baseline`, `contribution1`,
`contribution2`, `lidar-pure` and `lidar-guided` are still accepted as
aliases ([`docs/reproduction/PAPER.md`](docs/reproduction/PAPER.md)).

The 27 pinned cells: crossings (X) and GDS waveguide length in um (L), from
[`docs/routed_results.json`](docs/routed_results.json), the numbers `main`
is held to. A test compares this table with that file.
"Bound" is the placement-derived lower bound on crossings, the sum of band
inversions between component columns
([`docs/paper_crossing_bounds.json`](docs/paper_crossing_bounds.json)):
no routing that keeps each net inside its band can have fewer.

| cell | benchmark | bound | discover X | discover L | guided X | guided L | tiles X | tiles L |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Benes 4x4 | `benes_4x4_flat` | 2 | 2 | 9484.511 | 2 | 9475.187 | 2 | 9475.255 |
| Benes 8x8 | `benes_8x8_flat` | 16 | 16 | 31418.224 | 16 | 31312.203 | 16 | 31348.890 |
| Benes 16x16 | `benes_16x16_flat` | 88 | 88 | 92323.991 | 88 | 92094.853 | 88 | 93654.793 |
| Benes 32x32 | `benes_32x32_flat` | 416 | 416 | 270835.316 | 416 | 270879.930 | 416 | 277886.703 |
| Benes 64x64 | `benes_64x64_flat` | 1824 | - | - | - | - | 1824 | 1159313.330 |
| Benes 128x128 | `benes_128x128_flat` | 7680 | - | - | - | - | 7680 | 4938323.005 |
| ADEPT 8x8 | `multiportmmi_8x8` | 33 | 33 | 25163.136 | 33 | 25073.630 | 33 | 26319.970 |
| ADEPT 16x16 | `multiportmmi_16x16` | 63 | 63 | 90187.056 | 63 | 89586.040 | 63 | 96331.277 |
| ADEPT 32x32 | `multiportmmi_32x32` | 121 | 121 | 336038.575 | 121 | 334811.783 | 121 | 360764.408 |
| ADEPT 64x64 | `multiportmmi_64x64` | 209 | 211 | 1305442.338 | 209 | 1302746.103 | 209 | 1408033.109 |
| ADEPT 128x128 | `multiportmmi_128x128` | 311 | - | - | - | - | 311 | 5573562.981 |

Every cell routes with zero verifier errors. The realized crossing count
equals the bound everywhere except ADEPT 64x64 under `discover` (+2), which
`guided` and `tiles` close.

## Reproducing the numbers

```bash
scripts/results/gate_short.sh                    # nine smallest cells, about two minutes (up to six when too slow)
scripts/results/reproduce_paper.sh            # all 27 cells, about 2.5 h, into results_paper/
.venv/bin/python scripts/results/compare_results.py results_paper \
  docs/routed_results.json --with-bounds
scripts/results/plm_gate.sh                      # path-length matching: two cells
scripts/results/plm_baseline.sh                  # all thirteen PLM cells, into results_plm/
```

`gate_short.sh` ends with `all reproduced cells match` when every run says
`ok=yes`, crossings and GDS length are exact and the verifier reports no
error. It then holds the count of search attempts of the nine cells and,
on the machine the time was pinned on, their routing time together to
15 % above the pinned value; cells that were too slow are run again, up
to three runs. An archive written before 2026-12-02 has no verdict; comparing one
needs `compare_results.py ... --archives-without-verdict`. The comparison is
with [`docs/routed_results.json`](docs/routed_results.json), the numbers
`main` is held to; seven of its cells moved on purpose after the paper,
and each says since when. Two engine decisions of 2026-11-05 did
that: the search runs its first routing window only (the paper's window
ladder never produced a route beyond window 0 on any cell; ADEPT 64x64
`discover` improves from 217 to 213 crossings, three lengths move by at most
0.02 %; the paper's ladder is the `paper_ladder` ablation variant), and
crossing legality is one Rust predicate in the search, the commit check, the
validation and the report (the paper's three legacy checks and the Python
re-decision are deleted; seven cells move: ADEPT 64x64 `discover` 213 to 211
crossings, no cell gains a crossing, lengths move by at most 0.07 %). The
paper's engine lives on at the tag
`date2027-results`. Provenance, the engine
commits behind each row and the archived runs (attached to the
`date2027-results` release) are in
[`docs/reproduction/PAPER.md`](docs/reproduction/PAPER.md); the
path-length-matching baseline is in
[`docs/reproduction/PLM.md`](docs/reproduction/PLM.md). Ideas that were
tried against the table and not adopted, with their patches, scripts and
tables, and the records of the adopted strategy switches are in
[`experiments/`](experiments/README.md).

## How it is built

The pipeline is: schematic, unrouted layout, static obstacle map, route
jobs, crossing plan, the negotiated loop in the Rust kernel, endpoint
correction, path-length matching, realization, verification, GDS.
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) describes each stage, the data
model, the two Rust crates (`router-core`, the engine with no Python
dependency, and `router-py`, the PyO3 bindings) and the Python package, the
configuration surface, the oracles and how to add a benchmark.
[`CONTRIBUTING.md`](CONTRIBUTING.md) has the build, test and lint commands;
[`docs/DEVELOPER_GUIDE.md`](docs/DEVELOPER_GUIDE.md) walks one change from
its stage to the merged pull request.
[`docs/README.md`](docs/README.md) lists every document and the question it
answers; the rules a change has to meet are under
[`docs/standards/`](docs/standards/README.md).

## Status

Research code. It produced the results of the paper and is being
restructured (see [`CHANGELOG.md`](CHANGELOG.md)); the Python and Rust APIs
are not stable and there is no versioned release yet.

**License: MIT** ([`LICENSE`](LICENSE)). How to cite: [`CITATION.cff`](CITATION.cff).
