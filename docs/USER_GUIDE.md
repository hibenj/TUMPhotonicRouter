# User guide

For someone who wants to route a circuit with the router and read what it
says. How the router works inside is in
[`ARCHITECTURE.md`](ARCHITECTURE.md); the words used here are in
[`GLOSSARY.md`](GLOSSARY.md); every flag with its default is in
[`CONFIGURATION.md`](CONFIGURATION.md). This guide repeats none of the
three and points to them.

The router is research code. Its command line and its Python interface are
not stable and there is no versioned release yet.

## 1. Install

The steps are in the [`README`](../README.md), section "Install": a stable
Rust toolchain, Python 3.12, one virtual environment in the repository
root. All commands below are run from the repository root.

After a change under `crates/` the kernel has to be rebuilt:

```bash
.venv/bin/maturin develop --release
```

## 2. Route a first circuit

```bash
.venv/bin/python -m photonic_router route benes_4x4_flat --configuration discover
```

`benes_4x4_flat` is a benchmark: a module under `benchmarks/`. The run
takes a few seconds and leaves three things:

| What | Where |
| --- | --- |
| the routed layout | `build/routed_benes_4x4_flat.gds` |
| the verification reports | `build/verification/<benchmark>_{photonic,crossing}_verification.json`; the crossing report only for a run with crossings |
| the SUMMARY line | the last line of the output |

`--show-klayout` also opens the layout in KLayout.

The length of every net in a written layout, measured in the file:

```bash
.venv/bin/python -m photonic_router lengths cascade_8_compact build/routed_cascade_8_compact.gds
```

It prints one line per net, the length in um or the reason why the net
could not be measured, and a last line `LENGTHS ...` with the counts; the
exit code is 1 when a net was not measured. The file is read as it is:
the polygon of a net is the one that ends at its two ports. A net that
runs through a crossing component is drawn in pieces and is reported as
not measured, so the command ends with 1 on a circuit with crossings
(`benes_4x4_flat`: 4 of 40 nets). A file that cannot be read ends it
with 2.

## 3. Read the SUMMARY line

Every run ends with one line, a failed run too:

```text
SUMMARY benchmark=benes_4x4_flat ok=yes nets=40 failed_attempts=2 detours=- verifier_errors=0 ...
```

| Field | What it says |
| --- | --- |
| `ok` | The verdict of the run. `yes` when every part that was asked for is in order. The exit code is 0 exactly then. |
| `nets` | The number of nets of the circuit. |
| `failed_attempts` | Searches that failed and that the loop repaired afterwards. A run in which every net is routed can have some. |
| `verifier_errors`, `verifier_warnings` | What the photonic verification counted on the routed layout. |
| `plm_groups`, `plm_over_tolerance`, `meander_inserted_um` | Path-length matching: the groups, the groups that stay unequal, and the length inserted. |
| `electrical_heaters`, `electrical_pads`, `electrical_failed_wires`, `electrical_ok` | Heater wiring. |
| `total_s` | The run time in seconds. |

A `-` means that the stage did not run. It is never a guessed zero.

`ok=no` has one of four reasons: the run ended by an error; the photonic
verification counted an error or did not run although there are nets;
path-length matching was asked for and did not finish; heater wiring was
asked for and its own verification did not pass
(`ARCHITECTURE.md` section 2.16).

A layout that fails the photonic verification is not written, unless the setting
`write_gds_on_photonic_verification_failure` is set
(`ARCHITECTURE.md` section 2.14).

## 4. The three configurations

The router handles the crossings of waveguides in one of three ways.
`--configuration` chooses one:

| `--configuration` | What it does | Use it when |
| --- | --- | --- |
| `discover` | The search finds the crossings itself. | Any circuit. It is what a circuit outside the band model gets in any case. |
| `guided` | The crossings the placement forces are planned first, and the plan guides the search. | A circuit built in columns, such as a Benes network or an ADEPT mesh. |
| `tiles` | The planned crossings are placed as components first, and the router connects them without crossing. | The same circuits; it is the one that routes the largest ones. |

`guided` and `tiles` need a circuit whose nets each run between two
neighbouring columns of components. A circuit that does not fit is routed
as under `discover`, and the run says so in a warning. Which of the three
gives fewer crossings or less length on which circuit is in the table of
the [`README`](../README.md).

Without `--configuration` the benchmark's own file decides
(`benchmarks/<name>.toml`), and a flag on the command line wins over the
file.

## 5. Path-length matching

```bash
.venv/bin/python -m photonic_router route cascade_8_diagonal
```

`cascade_8_diagonal` switches path-length matching (and heater wiring) on
in its own file;
for another circuit the flag is `--path-length-matching true`. The router
measures the routed lengths along the light path and inserts meanders where the paths of a group have to be equally long.
`--path-length-match-outputs true` also aligns the outputs with each other.
A group counts as matched when its paths differ by at most 2 nm. The
lengths are those of the centre lines on the 1 nm grid of the written
file, and a meander is tuned on that grid in steps of 2 nm.

A group that cannot be matched makes the run `ok=no`, unless the benchmark
declares the group unmatched on purpose
(`--path-length-declared-unmatched-groups`); such a group is counted in
`plm_over_tolerance` and does not fail the run.

Path-length matching together with the crossing-aware search is not a
supported combination; the benchmarks that use it run with
`--crossings false` (`ARCHITECTURE.md` section 2.13).

## 6. Heater wiring

```bash
.venv/bin/python -m photonic_router route heater_s_mod
```

`heater_s_mod` switches path-length matching and heater wiring on in its
own file. With `--electrical-routing true` the heater terminals are wired
to pads on a metal layer: a common bus, one pad per heater and the wires
between them. The flags that start with `--electrical-` set the pad side,
the pitches and the widths (`CONFIGURATION.md`).

## 7. Route a circuit of your own

1. Write `benchmarks/<name>.py` with a function `build_schematic()` that
   returns a gdsfactory `Schematic`: the instances, where each is placed,
   and the nets between their ports. `benchmarks/heater_single.py` is a
   small example of the form.
2. If the circuit needs other flags than the defaults, write them into
   `benchmarks/<name>.toml`.
3. Run `.venv/bin/python -m photonic_router route <name>` and read the
   SUMMARY line.

The details, and the optional attributes path-length matching reads, are
in `ARCHITECTURE.md` section 8.2.

The router does not place. The positions in the schematic are taken as
they are, and a placement that leaves no room between two components
cannot be routed.

## 8. When a net does not route

The run ends with `No route found for <net>: <instance,port> ->
<instance,port>` and `ok=no`. The loop has then given up on that net after
its rounds of removing and re-routing other nets.

What can be looked at:

- `--attempt-diagnostics` writes a file per failed net,
  `build/routes/<...>_<net>_FAILED.txt`: the two ports, their grid states,
  what blocks the cells in front of them, and the last attempts.
- `--debug-svgs <selector>` draws the selected routes (`5`, `5-10`,
  `2,5-10`). `--debug-svgs all` draws every route; on a large circuit that
  is hundreds of files of several megabytes each. The files are written
  under `build/`; `--open-debug-svgs` also opens the obstacle, route and
  electrical SVGs in a browser tab each (not the routes overview).
- `--verbose-routes` prints details per net.

Most flags that switch something take a value (`--crossings false`);
`--attempt-diagnostics`, `--verbose-routes`, `--open-debug-svgs` and
`--show-klayout` take none.

What can be changed, each a flag of `CONFIGURATION.md`:

- more room around the circuit: `--chip-add-x-um`, `--chip-add-y-um`;
- the grid: `--grid-size-um`;
- the distances kept: `--waveguide-clearance-um`,
  `--obstacle-clearance-um`;
- the bend: `--bend-radius-um`, `--allow-45-degree-turns`.

A setting of the router that has no flag of its own is set by its path in
`CONFIGURATION.md`: `--set router.negotiation.budget_first=500000`. The
run prints every setting that differs from its default.

A port that is closed in by its neighbours at the given clearance stays
unroutable whatever the search does. The file of the failed net lists how
many of the cells opened in front of each port are blocked by components
and by other routes.

## 9. Reproduce the published numbers

The commands and what they compare are in the
[`README`](../README.md), section "Reproducing the numbers", and in
[`reproduction/PAPER.md`](reproduction/PAPER.md) and
[`reproduction/PLM.md`](reproduction/PLM.md).
