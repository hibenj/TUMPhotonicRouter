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

Without the checkout: `.venv/bin/maturin build --release` writes a wheel
and names its file, and `pip install` of that file into any Python
3.12 environment gives `python -m photonic_router route <file>`, where
the file is a circuit of your own (section 7): a Python file with
`build_schematic()` or a GDS with its netlist. The run writes into
`build/` of the directory it is started in. The circuits under
`benchmarks/` are not in the wheel, and the wheel fits the platform it was
built on. `scripts/check_installation.sh` does all of this in a temporary
folder and says whether it works. Wheels for Linux (x86_64), macOS
(arm64 and x86_64) and Windows (x86_64) are built by the workflow
`.github/workflows/wheels.yml`, which is started by hand or by a tag
of a version and holds each wheel to the same check where it was
built; they are artifacts of its run, and no release is published
yet (issue 221).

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
| the routed layout | `build/routed_benes_4x4_flat.gds`; whole or not there: it is written beside it under a name of its own (`unfinished_routed_benes_4x4_flat_<process>_<random>.gds`) and moved to its name at the end, so a run that is ended while it writes leaves the layout of the run before as it was |
| the verification reports | `build/verification/<benchmark>_{photonic,crossing}_verification.json`; the crossing report only for a run with crossings |
| the SUMMARY line | the last line of the output |

`--show-klayout` also opens the layout in KLayout. `--output-dir
<directory>` puts everything the run writes into that directory in place
of `build`: the layout, the folders of the reports (verification,
crossings) and the debug artefacts; the directory is made when it is
not there.

Beside the waveguides on layer 1/0 the layout holds the centre line of
every net as a path on layer 201/0: its points are whole database units,
its width is the waveguide width, its ends are flush, and its property 0
is the net's name. The length of that path is the length the run reports
for the net. A line of more than 4000 points is written as several paths
that each begin where the one before ends; property 1 is the number of
the piece, from 0. With pre-placed crossing grids a net through a grid
has two paths, named `<net>__from_grid` and `<net>__to_grid`.
`--centerline-paths false` writes the layout without
that layer; the waveguides are the same either way.

The length of every net in a written layout, measured in the file:

```bash
.venv/bin/python -m photonic_router lengths cascade_8_compact build/routed_cascade_8_compact.gds
```

It prints one line per net, the length in um or the reason why the net
could not be measured, and a last line `LENGTHS ...` with the counts. The
file is read as it is, without any record of the run.

Whether a written layout holds its circuit is checked the same way:

```bash
.venv/bin/python -m photonic_router connectivity benes_4x4_flat build/routed_benes_4x4_flat.gds
```

It prints one line `FINDING ...` for every net that is not drawn from
port to port, every two nets that meet outside a crossing, every route
that lies on a component it does not belong to and every route shape
that belongs to no net, and a last line `CONNECTIVITY ...` with the
counts. The exit code is 0 without a finding, 1 with one, and 2 when the
file or the circuit cannot be read.

Every run that writes a layout makes this check on its own file and
prints one line:

```text
gds connectivity check: passed=yes nets=40 connected=40 crossings=2 nets_through_a_crossing=4 findings=0 paths=yes gds_connectivity_check_s=0.13
```

A finding ends the run with `ok=no` and exit code 1. The message says
"the written GDS does not hold the circuit" and names the first three
findings; every finding is a warning in the output, and
`build/verification/<benchmark>_gds_verification.json` lists them all
under `connectivity`, with every net and every crossing. The layout is
written all the same. The SUMMARY line has no field for this check: read
`ok` and the line above. A run that writes no layout because it was
shown (`--show-klayout`) or because the routing ended by an error (a
net without a route, a refused result, a failed matching) prints `gds
connectivity check: not run (...)` with the reason; a run that ends
before the routing starts (a circuit that cannot be read) prints no
such line. So does a run stopped after one route for
debugging, whose layout holds only a part of the nets. `paths=no` (`--centerline-paths false`) says
that the comparison of each waveguide with its centre-line path was not
made; the rest was.

In a file with centre-line paths (`measure=path` in the last line) the
length of a net is the length of the path that has its name; the path has
to end at the net's two ports. Each line also says whether the drawing is
the path: the polygon between the two ports against the path widened to
its width, equal to under 2 nm (`drawing equal`, `drawing unequal: ...`
with the area and the place of the difference). A net that runs through a
crossing component has a whole path and a polygon cut at the crossing; it
is measured, and its drawing is `not checked` by this command
(`benes_4x4_flat`: 40 of 40 nets measured, 36 drawings checked); the line
says that the check of the circuit compares it, which every run makes
and the command `connectivity` makes on a file. A net whose path is missing, is in
pieces that do not join, or ends beside a port is not measured; the
polygon is not read instead. `shapes_of_no_net` counts what lies on the
path layer and is no path with a name.

A file without paths (`--centerline-paths false`, or a file of another
tool) is measured from the sides of its polygons, to about 5 nm + 5 ppm,
and says `measure=sides`; there the polygon of a net is the one that ends
at its two ports, no drawing is checked, and a net through a crossing
component is not measured.

With pre-placed crossing grids (`--configuration tiles`) a net through a
grid is not measured as a whole, since the file holds no line for the way
through a tile; its pieces follow on lines of their own, each measured
and checked between the two ports it joins (`grid_pieces`,
`grid_pieces_measured` in the last line).

The exit code is 1 when a net was not measured or a drawing is unequal, 0
otherwise, and 2 for a file that cannot be read.

## 3. Read the SUMMARY line

Every run ends with one line, a failed run too:

```text
SUMMARY benchmark=benes_4x4_flat ok=yes nets=40 failed_attempts=2 detours=- verifier_errors=0 ...
```

| Field | What it says |
| --- | --- |
| `ok` | The verdict of the run. `yes` when every part that was asked for is in order and the written layout holds the circuit (section 2). The exit code is 0 exactly then. |
| `nets` | The number of nets of the circuit. |
| `failed_attempts` | Searches that failed and that the loop repaired afterwards. A run in which every net is routed can have some. |
| `verifier_errors`, `verifier_warnings` | What the photonic verification counted on the routed layout. |
| `plm_groups`, `plm_over_tolerance`, `meander_inserted_um` | Path-length matching: the groups, the groups that stay unequal, and the length inserted. `plm_over_tolerance` has two readings. In a run that passes it counts, of the groups in `plm_groups`, those that stay unequal, which are then groups declared unmatched. In a run whose matching fails (section 5) it counts the groups the run failed on, the matched outputs among them, which `plm_groups` does not count: there it can be larger than `plm_groups`. |
| `gds_length_errors` | What the check of the written layout of a run with path-length matching found not to hold (section 5): a net without a length, a length that is not the booked one, a group or the outputs over the tolerance, a drawing that is not its path. `0` when the file holds. A group you declare unmatched is not counted here; `plm_over_tolerance` counts it. |
| `plm_measured_spread_um` | The largest difference between the paths of one group, or between the matched outputs, measured in the written layout, in micrometres to six decimals (0.001000 is one nanometre). Groups you declare unmatched are left out. Measured from the polygon sides (`--centerline-paths false`) it is shown and not judged. |
| `electrical_heaters`, `electrical_pads`, `electrical_failed_wires`, `electrical_ok` | Heater wiring. |
| `total_s` | The run time in seconds. |

A `-` means that the stage did not run. It is never a guessed zero.

`ok=no` has one of five reasons: the run ended by an error; the photonic
verification counted an error or did not run although there are nets;
path-length matching was asked for and did not finish; the written layout
of a run with path-length matching does not hold the matched lengths
(section 5); heater wiring was asked for and its own verification did not
pass (`ARCHITECTURE.md` section 2.16).

A layout that fails the photonic verification is not written, unless the setting
`write_gds_on_photonic_verification_failure` is set
(`ARCHITECTURE.md` section 2.14).

The verification also measures how close each route passes the waveguide
shapes of a component it does not connect to. The smallest distance of the
run, with its net and instance, is in the `metrics` of
`build/verification/<benchmark>_photonic_verification.json`
(`smallest_foreign_distance_um`). A route closer than
`--waveguide-clearance-um` prints a line `WARNING: Waveguide for <net> (<port> -> <port>)
passes instance <instance> at <distance> um, below waveguide_clearance_um=<number>.`
on standard error and counts in `verifier_warnings`; `ok` and the exit code
do not change by it. At the default of 0.0 there is no such warning.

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

The nets are routed one after another, and a net routed earlier is in
the way of every later one or is crossed by it. So the order enters the
result: which net gets the short path and where the crossings are. Each
configuration has an order of its own, and `--net-order` chooses
another. The three orders of the configurations route the nets nearest
to the inputs of the circuit first, and every order ends with the order
in which the circuit names its nets; under `discover` that order decides
everything else.
Two files that hold the same circuit with its nets in a different order
can therefore be routed differently.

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

A run with a group that cannot be matched writes no layout: a layout
without the missing meanders would read as matched. It ends with exit
code 1, and its SUMMARY line shows the groups and how many of them the
run failed on (`meander_inserted_um`, `gds_length_errors` and
`plm_measured_spread_um` are `-`: nothing was drawn and no file was
written). A routed GDS of an earlier run that lies in `build/` is not
this run's; the message names it when there is one. On standard
error the run names the group and the path that misses length, and says
what was measured of the room: for each net that could carry the length,
how much one meander adds to it at least, where the straight lies (its
two ends in um), and what holds the strip beside it (a net by its name,
a component or a kept-free area, the edge of the routing area, or the
height limit).

```text
error: Path-length matching failed: 1 edge(s) in 1 group(s) retain physical residual ...
  ...
  - group mmi_extra_0 needs 149.92 um more on HEATER_POST_1_TO_MMI_EXTRA_0_LOWER_IN; the planner tried 2 ways:
      on the net itself:
        HEATER_POST_1_TO_MMI_EXTRA_0_LOWER_IN, asked for 149.92 um: no comb was accepted beside any of its straights
          straight (1179.507, 147) to (1299.507, 147), left side: 17.527 um deep is free, the smallest comb needs 21.032 um; held by net MMI_B_0_LOWER_TO_MMI_EXTRA_0_UPPER_IN
          ...
        this way: in one comb HEATER_POST_1_TO_MMI_EXTRA_0_LOWER_IN reads less than was asked
      ...
  What can be changed: the placement of the components a named net connects, ...
```

The numbers are those of one meander beside one straight, read before the
first meander of the run was planned; they are not all a net can take.
The ways the router tried stand by how close they come, and each ends
with what its numbers come to. A way can read "every net reads at least
what was asked ... and the plan failed all the same": a meander planned
earlier in the run can hold the room that was read, or the length asked
can need a meander of another height than the strip takes. For a length
on a net the router tries distances kept free at the ends of a straight,
the largest first. Within one such distance it takes the meander with
the fewest U-turns that fits beside one of the net's straights, on
either side, at the exact height the length needs within the height
limit.
What can be changed with what the tool offers:

- the placement of the components that a named net connects, so that
  there is more distance beside the named straight;
- the order of the nets in the circuit, which decides whose meander is
  planned first and takes the room;
- a larger chip or pitch, where a component or a kept-free area holds
  the strip;
- `--path-length-declared-unmatched-groups`, where it is acceptable that
  the group stays unequal.

Before a run ends this way the router tries to make room itself. When a
net cannot take one meander on any way the router tried, the router
rips up that net, the nets that hold the room beside its
straights and the other nets that enter the same component, routes these
again together, and matches all lengths again. That is one round; a run
makes at most three (`--path-length-claim-rounds N`, with N from 0 to 3;
the default is 3, and 0 makes no round, so that the first failure ends
the run). A round must leave fewer nets without their length than the
one before; otherwise the run ends as a failed matching, and the text of the failure
has one more paragraph with the rounds: the nets that were routed again
with their lengths before and after, and why no further round was made.
What that text reports is then the matching before the round that did
not help. The log has one line per round (`Room claim round 1: ...`), and
the layout of a run that made a round carries the rounds in its meta
info (`room_claims` in `path_length_analysis`). At most twelve nets are
routed again in a round; a run that routes with crossings makes no round
and says so. On `heater_s_mod` with its nets in the order of its netlist
(`heater_s_mod_netlist_order`), which fails with
`--path-length-claim-rounds 0`, one round of three nets ends with every
group matched. On the three cases after ELITE
that end routed and not matched (`elite_opa4`, `elite_opa9`,
`elite_odl6`) the rounds change no result.

A higher height limit (`--path-length-meander-height-um`) is not among
them. Where the limit is the bound, the message says how high a meander
would be without it and how much it would add. Whether a run with the
limit set to that height matches has not been measured: a higher limit
lets the router take deeper meanders with fewer U-turns, which take
other room than the ones before. The whole report of the matching is in
`build/verification/<benchmark>_failed_matching.json`; a later run with
path-length matching removes it when it starts.

A run with path-length matching checks the layout it wrote. After the
file is written it is read back from disk, and the run says in one line
what it found:

```text
gds length check: passed=yes nets=81 measured=81 groups=26 largest_spread_um=0.000422 output_spread_um=0.000377 spreads=judged over_tolerance=0 declared_unmatched=0 largest_length_difference_um=1.13e-10 drawings_equal=81 drawings_unequal=0 drawings_not_checked=0 measure=path failures=0 gds_length_check_s=0.32
```

| Field | What it says |
| --- | --- |
| `passed` | Whether the file holds what the run booked. `no` makes the run `ok=no`. |
| `nets`, `measured` | The nets of the circuit, and how many have a length in the file. A net that is not measured fails the check. |
| `groups`, `largest_spread_um` | The matching groups, and the largest difference of the arrivals in one group, computed from the lengths of the file. |
| `output_spread_um` | The same over the outputs that are matched with each other; `-` without `--path-length-match-outputs true`. |
| `spreads` | `judged`: a spread over 2 nm fails the check. `reported_not_judged`: see below. |
| `over_tolerance`, `declared_unmatched` | Groups over 2 nm, and how many of them the benchmark declared unmatched; those do not fail. |
| `largest_length_difference_um` | The largest difference between the length of a net in the file and the length the run booked for it. More than 1e-6 um fails the check. |
| `drawings_equal`, `drawings_unequal`, `drawings_not_checked` | Whether the waveguide of a net is its centre-line path widened (section 2). An unequal one fails the check; a net through a crossing component is not checked. |
| `measure` | `path`: the lengths were read from the centre-line paths. `sides`: from the sides of the polygons. |
| `failures`, `gds_length_check_s` | How many statements do not hold, and the time of the check in seconds. |

A failed check ends the run with `ok=no` and exit code 1; the message
names the first three nets or groups with their numbers, every failure is
a warning in the output, and
`build/verification/<benchmark>_gds_verification.json` lists every net
and every group under `lengths`. The layout is written all the same.

With `--centerline-paths false` the file has no paths and the check
measures every net from the sides of its polygon (`measure=sides`). That
measure is good to about 5 nm + 5 ppm per net, which is what each net is
held to; a group cannot be held to 2 nm that way, so the spreads are
printed and not judged (`spreads=reported_not_judged`), and no drawing is
compared. Write the paths when the check of the 2 nm matters.

With `--show-klayout` no file is written and nothing is checked; the run
says `gds length check: not run (...)`. So does a run with matching that
ends by an error before the layout is written. A run without path-length
matching does not check its file; `python -m photonic_router lengths`
(section 2) measures any written layout.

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

The router does not place. The positions of the components are taken as
they are, and a placement that leaves no room between two components
cannot be routed.

### 7.1 From a GDS

For a layout written by gdsfactory: the components are placed and no
waveguide is drawn between them yet. The router needs three things, and
the file gives the first:

| What | Where it comes from |
| --- | --- |
| the components, their shapes, ports and places | the GDS |
| the nets: which port is joined to which | a SPICE netlist `<name>.cir` beside the GDS, which you write |
| what the file does not say about a component | a file `<name>.toml` beside the GDS, needed only for path-length matching and only for kinds the router does not know |

The steps below use the example in
[`examples/own_gds/`](examples/own_gds/): a small interferometer of four
grating couplers, two `mmi2x2` and a phase section that is a cell of the
user's own script. They are run in a folder of their own inside the
repository, so the commands begin with `../../`; the three files of the
circuit and the `build/` folder of the run land there:

```bash
mkdir -p build/own_gds && cd build/own_gds
```

**1. Write the GDS.** `make_chip.py` places the seven instances with
gdsfactory, gives each a name and writes `chip.gds`:

```bash
../../.venv/bin/python ../../docs/examples/own_gds/make_chip.py
```

The names of the instances are the names the netlist uses, so give each
instance a name (`add_ref(..., name="split")`). Instances that are an
array or are scaled are not read.

**2. Get a netlist to fill in.** Without a netlist the run ends with a
line that says so. `--describe-circuit true` prints one, and routes
nothing:

```bash
../../.venv/bin/python -m photonic_router route chip.gds --describe-circuit true > chip.cir
```

`chip.cir` then holds one line per instance, with a net of its own for
every port:

```
Xin_1 in_1_o1 in_1_o2 grating_coupler_elliptical_trenches
Xin_2 in_2_o1 in_2_o2 grating_coupler_elliptical_trenches
Xout_1 out_1_o1 out_1_o2 grating_coupler_elliptical_trenches
Xout_2 out_2_o1 out_2_o2 grating_coupler_elliptical_trenches
Xsplit split_o1 split_o2 split_o3 split_o4 mmi2x2
Xphase phase_o1 phase_o2 phase_section
Xjoin join_o1 join_o2 join_o3 join_o4 mmi2x2
```

A line is `X<instance> <net of each port> <cell>`; the `.subckt` line of
the cell above gives the order of its ports.
A name with a character that ends a word of a netlist stands in quotes,
and is printed so: an instance without a name at a negative place has a
minus sign in its name (step 5), and its line begins
`X'<cell>_-942000_0' ...`. Keep the quotes; a line that lacks them is
refused with the line and how to write it.

**3. Join the ports.** Two ports are joined by giving both the same net
name. Here: the two inputs to the first coupler, its upper output
through the phase section to the second coupler, its lower output
straight there, and the second coupler to the two outputs:

```
Xin_1 a in_1_o2 grating_coupler_elliptical_trenches
Xin_2 b in_2_o2 grating_coupler_elliptical_trenches
Xout_1 c out_1_o2 grating_coupler_elliptical_trenches
Xout_2 d out_2_o2 grating_coupler_elliptical_trenches
Xsplit b a upper_1 lower mmi2x2
Xphase upper_1 upper_2 phase_section
Xjoin lower upper_2 c d mmi2x2
```

The finished file is `docs/examples/own_gds/chip.cir`, which can be
copied over the one just written. The router joins
optical ports that are 0.5 um wide on layer 1/0; a port that stays open
keeps its own net (the second net of each grating coupler, at its
vertical port).
A net is two ports.

**4. Read what the router made of it.** The same switch now prints the
report of the circuit:

```bash
../../.venv/bin/python -m photonic_router route chip.gds --describe-circuit true
```

```
  instances: 7 of 3 kinds
  nets:      7

Kinds on a net (in brackets what says each value):
  grating_coupler_elliptical_trenches, 4 of 4 instances
    input ports:         none, an end of the circuit [the built-in table]
    internal delay (um): 0 [an end of the circuit]
  mmi2x2, 2 of 2 instances
    input ports:         o1, o2 [the built-in table]
    internal delay (um): 25.5 [the settings of its cell]
  phase_section, 1 of 1 instance
    input ports:         not known
    internal delay (um): not known

Ends of the circuit (components the light enters by no port):
  inputs (2): in_1, in_2 [the component at the other end of its net]
  outputs (2): out_1, out_2 [the component at the other end of its net]
```

Check the inputs and outputs: the router takes the side of a coupler
from the port its net meets, so a splitter that is used backwards as a
combiner puts its coupler on the wrong side. `node_type = "output"`
under `[instances.<name>]` in the `.toml` says it for one instance.

**5. Route.**

```bash
../../.venv/bin/python -m photonic_router route chip.gds
```

The run ends with `SUMMARY benchmark=chip ok=yes nets=7 ...`
(section 3) and writes `build/routed_chip.gds`: your file with the
waveguides added in its top cell, your cells untouched. A component the
router adds (a crossing; heater wires and pads are plain polygons) is a
new cell in the file; its instance carries a name as property 0 and the
cell its ports as meta info (`kfactory:ports:...`), as in a layout the
router writes itself, so that the check of section 2 can tell it from
your components. Your own cells and instances get neither; an instance
of yours without a name stays without one and is known to the router
and its checks as `<cell>_<x>_<y>` (the place in database units, with
`_A<angle>` when rotated and `_M` when mirrored). A waveguide your top
cell draws itself on layer 1/0 is taken as part of your circuit, not as
a route: the check of section 2 reports a route that lies on it or
touches it. The result has
one layer more than your file, 201/0, with the centre line of every net
as a path named by the net (section 2); `--centerline-paths false`
leaves it out, and a file that draws on 201/0 itself is refused with
that flag named until it is set.

A waveguide may leave a port over shapes of the component the port
belongs to, such as the metal of its heater, and over nothing else. Metal
over a component counts as that component's only when it is drawn in the
component's cell: a strip drawn in the top cell, or in another instance,
that reaches past the port ends the run with `ok=no` and a
`waveguide_obstacle_overlap` that names the instance touched (for a shape
of the top cell `shapes_of_the_top_cell`).

**6. Path-length matching.** The report of step 4 ends with what
matching would lack:

```
Missing for path-length matching: 1 entry. Add what follows to the .toml with a value for each `?`:

  [kinds.phase_section]
  input_ports = ?  # a list of the ports the light enters by, of o1, o2; [] for an end of the circuit
  internal_delay_um = ?  # the length the light travels inside one, in um
```

`phase_section` is a cell of the example's own script, so no table
holds it. Write the entry into `chip.toml` with the two values
(`docs/examples/own_gds/chip.toml`):

```toml
[kinds.phase_section]
input_ports = ["o1"]
internal_delay_um = 60.0
```

and route with matching:

```bash
../../.venv/bin/python -m photonic_router route chip.gds --path-length-matching true
```

The SUMMARY line then reads `plm_groups=2 plm_over_tolerance=0
meander_inserted_um=64.7`: the router lengthened routes by meanders
until the paths of each group are equally long (section 5). Flags you
always want
for the circuit go into a table `[flags]` of the same `chip.toml`
(`path-length-matching = true`).

A run with matching on and an entry missing ends before it routes and
prints the entries.

The nets are routed in the order they are declared in where nothing
else decides (`--net-order`, the depth of a net). For a GDS that order
is the one in which the nets first appear on the instance lines of the
netlist. A circuit that needs another order says it in the same
`chip.toml`:

```toml
[nets]
order = ["upper_1", "upper_2", "lower", "a", "b", "c", "d"]
```

`order` names every net of two ports once (an open end is not named),
in upper or lower case as a netlist does not tell them apart. A net has
its name as `order` writes it, in the reports of a run too; without
`order` the names are in capitals, as the netlist gives them. A name
that is no such net, a net left out and a name given twice are refused
with exit code 2.

What is not read: a GDS of another tool (its cells do not say which
gdsfactory function built them), a GDS that already holds routed
waveguides as nets, and a technology other than the generic PDK's
(0.5 um wide waveguides on layer 1/0); a net at a port of another width
or layer is refused.

### 7.2 From a Python module

1. Write `benchmarks/<name>.py` with a function `build_schematic()` that
   returns a gdsfactory `Schematic`: the instances, where each is placed,
   and the nets between their ports. `benchmarks/heater_single.py` is a
   small example of the form. A Python file anywhere is named by its
   path. Every instance has a placement. A placement gives `x` and `y` as numbers in micrometres, with
   `rotation` and `mirror`; `port` may name the point of the instance's
   bounding box that `x` and `y` are for (`sw`, `se`, `nw`, `ne`, `sc`,
   `nc`, `cw`, `ce`, `cc`, `center`). What a gdsfactory placement can
   say besides is not read, and a circuit that says it is refused with
   exit code 2 and a sentence that names the instance: a place relative
   to a port of another instance (`x="a,o2"`), a port of the instance
   itself as `port`, a shift (`dx`, `dy` other than 0) and an edge
   (`xmin`, `xmax`, `ymin`, `ymax`). An instance without a placement
   is refused in the same way.

   **A mirrored placement stands elsewhere than in gdsfactory.** With
   `mirror=True` the router mirrors the component left to right, at
   the vertical line `x = -left` (`left` is the left edge of the
   component's own box), then turns it about the origin by `rotation`,
   then moves it to `x`, `y`. `mmi1x2`, whose box is -10 to 15.5 um,
   placed at (0, 0) with `mirror=True` covers 4.5 to 30 um.
   `gf.read.from_yaml` reads the same placement as a mirror top to
   bottom and leaves the box at -10 to 15.5 um. A circuit written for
   gdsfactory with `mirror: true`, `rotation: r`, `x`, `y` stands at
   the same place in the router when it says `mirror=True`,
   `rotation = r + 180`, `x + 2 * left * cos(r + 180)` and
   `y + 2 * left * sin(r + 180)`. The convention is the one the Benes
   and cascade circuits of `benchmarks/` are placed with; a circuit
   given as a GDS (section 7.1) is not concerned, its places are read
   from the file.
2. If the circuit needs other flags than the defaults, write them into
   `benchmarks/<name>.toml`.
3. Run `.venv/bin/python -m photonic_router route <name>` and read the
   SUMMARY line.

The details, and the optional attributes path-length matching reads, are
in `ARCHITECTURE.md` section 8.2.

### 7.3 From Python

```python
import photonic_router

photonic_router.show_reports()  # optional: the reports and the SUMMARY line on the console
layout = photonic_router.route_file("mine.py")
```

`route_file(path, config=None, options=None)` routes the Python file or
the GDS at `path` and writes `build/routed_<name>.gds` under the current
directory, as the command line does. It returns the routed layout, a
gdsfactory `Component`; a run that returns is `ok=yes`. `config` is a
`photonic_router.RoutingConfig` and `options` a
`photonic_router.FlowOptions`, and
`FlowOptions.from_names(enable_path_length_matching=True)`
sets single options; `FlowOptions.from_names(directory=Path("runs/a"))`
is the `--output-dir` of the command line, with which two runs in one
process keep their files apart.

The run is the one of the command line for the same file
([decision 0024](adr/0024-the-call-from-python-applies-the-toml-of-a-circuit.md)):
the `[flags]` and `[config]` of a `.toml` beside the file are applied, a
`set` among the flags included, by the function the command line uses.
What you set goes over them: a field of `config` or `options` that
differs from its default is yours, every other field is the `.toml`'s
where the `.toml` sets it. Two things follow. You cannot set a field
back to its default over a `.toml` that sets it;
`route_file(path, circuit_toml=False)` leaves the `.toml` out. And a
flag of the `.toml` counts as set when the command line with it differs
from the command line without it, so one that names the command line's
own default does not: that is seen for `debug-timing` alone, which is
on on the command line and off in `FlowOptions()`. An
`electrical_config` you give is laid over the `.toml` field by field
in the same way. The command line's `--configuration` has no
counterpart here.

It raises `photonic_router.CircuitError` when the file is not there, is
not a circuit, or has a `.toml` with a flag or a setting that cannot be
taken (`help` and `describe-circuit` are such flags), and `photonic_router.RunNotInOrderError` when the run
finished and is `ok=no`; the GDS is written then, and the error carries
the layout as `routed_layout`. A circuit already read is routed by
`route_circuit(read_circuit(path), config, options)`, which names its
outputs after `options.loading.benchmark_name` and raises no
`RunNotInOrderError`.

`run_file(path, config=None, options=None)` is the same run for a caller
that wants an answer in every case and no error to catch:

```python
result = photonic_router.run_file("mine.py")
if result.ok:
    print(result.gds_file)
else:
    print(result.end, result.not_in_order, result.error)  # error.kind, .message, .traceback
```

| Field | What it holds |
| --- | --- |
| `ok` | the verdict, the `ok=` of the SUMMARY line |
| `end` | how the run ended, a `photonic_router.RunEnd`: `IN_ORDER`, `NOT_IN_ORDER` (exit code 1 of the command line), `WRONG_INPUT` (2), `NO_ROUTE` (3), `DEFECT` (70) |
| `not_in_order` | the parts of the run that are not in order, one phrase each; empty when `ok` |
| `summary`, `summary_line` | the fields of the SUMMARY line by name, each as it is printed, and the line |
| `error` | the error that ended the run, as text: `kind` (the name of its class), `message`, `traceback`; `None` when the run finished |
| `gds_file` | the GDS the run wrote, as an absolute path; `None` when none was written. The file is the layout of the run |
| `name` | the name of the circuit, as its outputs are named |

`run_file` returns in every case. A file that is not there or is not a
circuit, and a `.toml` that cannot be taken, is a result with
`WRONG_INPUT`, a circuit file that raises is one with `DEFECT` and the
traceback; no run began for any of them, and no SUMMARY line is printed.
The error is logged in one line as the command line writes it. The
result holds no object of the run (no
layout, no exception): it can be compared, hashed and pickled, and it
is what a run in another process sends back. The layout of the run is
its file: `gdsfactory.import_gds(result.gds_file)` reads it as a
component without routing again. `route_file` is the call that returns
the routed component itself.

### 7.4 The same circuit with instances at other places

A placement file is a `.toml` that names a circuit and gives some of its
instances another place. The circuit itself stays the file it is:

```toml
# benes_4x4_flat_by_hand.toml
circuit = "benes_4x4_flat"

[place.in_3]
x = -20.0
y = -60.0
```

```bash
.venv/bin/python -m photonic_router route benes_4x4_flat_by_hand.toml
```

routes `benes_4x4_flat` with `in_3` at that place and writes
`build/routed_benes_4x4_flat_by_hand.gds`: the run has the name of the
placement file, so the layout of the circuit itself is not written
over. The flags and settings are those of the circuit (the `.toml`
beside it, where it has one). `lengths`, `connectivity`,
`route_file` and the local page (section 10) take the file like any
other circuit. The page writes such a file when components are moved
there and saved.

- `circuit` is a name under `benchmarks/` or the path of a Python file.
  A path that is not absolute starts at the directory of the placement
  file. A GDS cannot be named: a circuit given as a GDS that is changed
  on the page is saved whole, as a GDS of its own (section 10).
- `x` and `y` are in micrometres and are the `x` and `y` of the
  instance's placement in the schematic, as `build_schematic()` sets
  them. Both are given. An instance the file does not name stays where
  the circuit puts it.
- A place may also turn and mirror its instance:

  ```toml
  [place.in_3]
  x = -20.0
  y = -60.0
  rotation = 90.0
  mirror = true
  ```

  `rotation` is in degrees, counter-clockwise, and `mirror` is `true`
  or `false`. Both are the entries of the same name of the placement in
  the schematic and mean what they mean there. A place that does not say one of them leaves it as
  the circuit has it. A mirror at a port or at an x, which a schematic
  can say, is not taken.
- The name of the file is letters, digits and `_`, and is neither the
  name of the circuit it names nor that of a circuit beside it (whose
  `.toml` with flags and settings it would be).
- Refused with the file and, where the file has one, the line: a file
  without `circuit`, a key that is not known, a place without `x` or
  `y`, an `x`, `y` or `rotation` that is no finite number, a `mirror`
  that is neither `true` nor `false`, an instance the circuit
  does not have, a circuit that is not found.

The router does not check that the moved instance leaves room: two
components that overlap, or a port with no room in front of it, end as
any other placement that cannot be routed (section 8).

## 8. When a net does not route

The run prints `ok=no` in its SUMMARY line and ends with one line on
standard error, without a traceback, and exit code 3:

```
error: No route found for <net>: <instance,port> -> <instance,port>. source=...
```

The loop has then given up on that net after its rounds of removing and
re-routing other nets. When the bounding boxes of the net's two instances
overlap, one more line says so (`The bounding boxes of a and b overlap by
21.000 x 2.000 um.`).

A run can also end before anything is searched, with one line that
holds one sentence per blocked port of the circuit:

```
error: No route for <net>: port <instance,port> at (x, y) um blocked by instance <name>. The piece its route starts with lies on a shape of it on layer (1, 0) by 0.125 um2. Nothing was searched.
error: No route for n1: port s1,o2 at (110, 0) um blocked by instance wall. The piece its route starts with lies on a shape of it on layer (1, 0) by 0.125 um2. No route for n2: port s2,o1 at (60, 8) um blocked by instance shapes_of_the_top_cell. Its fan-out stub lies on a shape of it on layer (1, 0) by 0.500 um2. None of 2 nets was searched.
```

The first is a circuit with one blocked port, the second one with two.
`starts with` reads `ends with` at the second port of a net. What a GDS
circuit draws in its top cell is named as the instance
`shapes_of_the_top_cell` (section 7).

A port is blocked when every route of its net would lie on a shape of a
component that is neither end of the net, right where the route begins: within one cell
of the grid from the port (2 um by default) straight ahead of it, or
along the fan-out stub of the port. The area named is what lies under
the route whichever way it turns at the port, so a waveguide across the
way of the route counts with all of it, and a shape that only touches
the side of a straight route may not block the port at all: a route can
bend away from it. An area of at most 0.01 um2 blocks no port, as the
check of the finished route lets it pass. The clearance and the obstacle
mode change nothing about it. A heater or metal shape beside a port does
not block it; only a route that would lie on it does. The stretch that
is asked about ends where a bend could already have turned the route
away: with `--bend-radius-um 2` on the grid of 2 um it is 1.5 um, and
with a bend radius of at most half the route width, or at a port that
does not face along the grid, nothing is asked. It also ends at the
other port of the net where that lies closer than one cell straight
ahead: what lies behind that port blocks nothing. The two components
of a net block none of its ports. The check of the finished route then
reports a route on a shape as an error.

For a blocked port: a route from that port would go through the shape,
so none is looked for, for any net. Move one of the two components.

A port is never blocked for a distance, and the search is not kept from
any cell for one. Where a route passes a component closer than
`--waveguide-clearance-um`, because two components stand so close that
the way into a port passes the neighbour or because the search chose
that way, the net is routed, and the check of the finished route says
so, one line per net and component:

```
WARNING: Waveguide for <net> (<instance,port> -> <instance,port>) passes instance <name> at 1.500 um, below waveguide_clearance_um=3.
```

The run still ends `ok=yes`. Where the placement forces the distance,
move one of the two components to get rid of the warning.

| Exit code | The run |
| --- | --- |
| 0 | is in order (`ok=yes`) |
| 1 | has a result that is not in order (`ok=no`): a part of the verdict failed, the path-length matching failed its acceptance, or the verifier refused the layout before the GDS was written |
| 2 | got a wrong input: a circuit that cannot be read as it was given, a circuit whose nets name an instance or a port the layout does not have or one port twice, a wrong flag, a wrong `--set` |
| 3 | found no route for a net |
| 70 | ended by an internal defect: an error of none of the kinds above |

Codes 1, 2 and 3 come with one line `error: <message>` and no traceback;
for a net that cannot be, the line names the net and the instance or port
(`error: Port 'a,o2' is an end of two nets, 'n0' and 'n1'; a port takes
one waveguide`). A defect keeps its traceback, followed by one line
`internal error: <Type>: <message>`
([decision 0022](adr/0022-the-exit-codes-of-a-run.md)).

The chip is the box of the components with no margin, and no route
leaves it. A port that looks at a chip edge needs room in front of it to
turn away: the bend radius and two cells of the grid, 10 um with the
defaults. When a port of the failed net has less, the message names it
as the cause:

```
Port up,o2 faces the top chip edge with 0 um of room in front of it; a route
needs 10 um there to turn away (the bend radius and 2 cells of the grid).
`--chip-add-y-um` adds room: 10 um more is enough for this port.
```

`--chip-add-y-um` moves the top and the bottom edge, `--chip-add-x-um` the
left and the right one.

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

Two ports of one component that are closer than a grid cell (the two
inputs of `mmi2x2` are 1.25 um apart, the grid is 2 um) each get a lane
of their own, wherever the component sits on the grid. Of three or more
ports within one cell the one between the others may be left without a
way in.

A port that is closed in by its neighbours at the given clearance stays
unroutable whatever the search does. The file of the failed net lists how
many of the cells opened in front of each port are blocked by components
and by other routes.

## 9. Reproduce the published numbers

The commands and what they compare are in the
[`README`](../README.md), section "Reproducing the numbers", and in
[`reproduction/PAPER.md`](reproduction/PAPER.md) and
[`reproduction/PLM.md`](reproduction/PLM.md).

## 10. See and route a circuit on a local page

```bash
.venv/bin/pip install -e ".[ui]"                        # once: the server of the page
.venv/bin/python -m photonic_router ui benes_4x4_flat   # or without a circuit
```

The command starts a small server on 127.0.0.1 and prints one address:

```
photonic router page: http://127.0.0.1:<port>/?token=<token>
```

Open that address in a browser on the same machine; the command opens
none. The page shows the circuit as it is placed, before any routing:
the components as their outline with their ports, and each net as a
straight line from port to port. Drag to move, turn the wheel to zoom,
"Show all" to see the whole circuit again; the arrow keys and `+` and
`-` do the same from the keyboard. A click on a component or on a net
picks it: it is drawn in the accent colour and marked in the lists on
the right, which name the instances and the nets; a click on an entry
there picks it and shows it, and Escape picks nothing. Close up, a
component shows its name and the names of its ports. Another circuit is loaded from the field at the top: a
benchmark name, a Python file, a GDS or a placement file (section 7.4), as for `route`; a circuit
that cannot be read is said on the page with the text of its error.
What the reader warns of is shown under the name of the circuit.

**Route.** The button "Route" routes the loaded circuit. The run is the
one `route` would do for the same circuit (section 2): the `.toml` beside
the circuit applies, and under "Settings" every field you fill is the
flag of the command line of that name, in two groups: what the technology
asks for (bend radius, 45 degree turns, grid, the two clearances, heaters
as obstacles) and what this circuit asks for (the configuration,
crossings, room around the components, path-length matching, electrical
routing, the output directory). A field left empty takes what is shown
in it: what the `.toml` beside the circuit sets (such a field is marked
`.toml`), else the default. When that `.toml` cannot be taken, the form
says so with the error, and shows the defaults. Every other
setting goes into the text field below them, one `path=value` per line,
as `--set` takes it (section 8).

While the run goes on the page names the stages that began and the
time it took so far; where the router is within a stage is not said.
"Stop" ends the run, which has no result then. A layout in the output
directory is whole in every case: the one of an earlier run, or the one
of this run if it was stopped after it wrote (section 2). At
the end the page says how the run ended: in order; not in order, with
what is not; or ended by an error, with its class, its message and the
traceback to unfold. "What the run reports" unfolds the fields of the
SUMMARY line. The routes of the written layout are drawn over the
circuit, each as its centre line with the width of the waveguide; a
click on a route picks its net. A net that has no route in the layout
stays its line from port to port, dashed, and the page says how many
there are; a run with `--centerline-paths false` writes no centre lines,
which the page says as well. The components the run placed itself,
the crossings above all, are drawn as boxes in the colour of the routes. "GDS in KLayout" opens the written file
in KLayout, which is where the exact shapes are.

**What the run found out.** After a run that wrote a layout the list of
nets says of each net its length and its crossings, and the page says
how many nets were measured and their sum. The length is the one the
command `lengths` measures in the written file (section 2), and the sum
is the sum that command prints. A net that runs through a pre-placed
crossing grid (the configuration `tiles`) has no length: it is drawn in
pieces, and the tiles between them are not measured. Its line says so
and names the sum of its pieces as that, a part and no length; no piece
is in the sum of the lengths. Hold the pointer over the line of a net
without a length to read why it has none. The crossings of a net are the
components the run added that it shares with another net.

What the check of the written file found is said under the verdict, in
its two parts. What does not hold of the circuit is listed with its text
and marked red in the drawing: a ring at the place of a finding that has
one, the whole net for one that is not connected; a click on a finding
shows its place or picks its net. When path-length matching ran, what
does not hold of the lengths is listed, and "Matched groups" names the
count of the run (the `plm_groups` of the SUMMARY line), how many are
over the tolerance and the tolerance; unfolded it has every group with
its spread to the digits the run prints, and the pointer over a group
names the two nets the spread is between. "The check of the written file
has no finding" is said only when the check was made and neither part
has anything.

**Place by hand.** With "Move components" ticked, a drag that begins on
a component moves it, in steps of 1 um, and its nets follow; a drag that
begins elsewhere still moves the view. The arrow keys move the picked
component by 1 um, with Shift by 10 um. "Turn" (the key R) turns the
picked component a quarter turn counter-clockwise, Shift+R clockwise,
and "Mirror" (the key M) mirrors it left to right; the middle of its
box stays where it is. "Undo" (Ctrl+Z on the drawing) takes back
the last move, turn or mirror, and again the one before.
"Save as" writes the placement as a placement file (section 7.4) and
loads it: the circuit on the page is then that file, and "Route" routes
it.

- The circuit that was loaded is never written. The file holds its name
  and the places of the moved instances. Saved from a placement file,
  the new file names the circuit that one names and holds the places of
  both.
- A name of letters, digits and `_` is saved as `<name>.toml` in the
  directory the server was started in; the page proposes
  `<circuit>_by_hand`. A path ending in `.toml` is saved there. Nothing
  is written beside the circuit unless you name that place, so a
  circuit in a directory you cannot write, an installed one for
  example, is placed like any other.
- The page offers the placement files of that directory with the
  circuits: every `.toml` there that says `circuit` and is not the file
  beside a circuit of its name. One with a mistake is offered too, and
  loading it says the mistake.
- A name or a path is written wherever you, the user of the page, may
  write; the page asks the server, which acts for you as the command
  line does.
- A file that is there is not written over at once: the page says that
  it is there, and a second press of "Save as" under the same name
  writes over it. Only a placement file is ever written over; any other
  file under that name is refused.
- While a component stands elsewhere than the loaded circuit has it,
  "Route" is off: a run routes the loaded circuit as it was saved. The
  routes and the result of the last run are of that placement and are
  no longer shown; they are shown again when every component is back
  where it was, by "Undo" or by moving it there.
- Loading a circuit while moves are not saved says so first; loading
  again drops them. When the page itself is loaded again, closed or
  left for another address while something is not saved, the browser
  asks first, in its own words; with nothing to save it does not ask.
  A browser that is killed or crashes asks nothing, and what was not
  saved is lost: the moves are held by the page alone (issue 42).
- While a placement is being saved or a circuit loaded, nothing can be
  moved, and a drag that was under way is taken back: the answer is the
  circuit as it was sent.
- A file that is being written lies beside its place under a name that
  begins with a point and ends in `.unfinished`
  (`.<name>.toml.<random>.unfinished`) until it is whole. One that a
  killed server left is no placement file, is offered nowhere, and can
  be removed.
- The places of a circuit given as a GDS are no placement file
  (section 7.4): they are saved with the whole circuit ("Draw and
  remove nets" below). A circuit a run refuses for what a placement says (section 7.2)
  is not loaded by the page either: the page says the sentence and
  keeps the circuit it shows.
- A turned or mirrored component is saved with `rotation` and `mirror`
  (section 7.4), as the schematic needs them to draw it where the page
  had it; they are not the angle the page shows, because a schematic
  mirrors at the other axis. The page turns by quarter turns only. A
  component whose placement in the schematic is given for a point of
  its bounding box (`port`, section 7.2) can be moved but not
  turned or mirrored: when it is picked, "Turn" and "Mirror" are off
  and say why when the pointer rests on them, and the keys R and M say
  it under the buttons.
- The note under the buttons says what is not saved: instances
  "moved", "turned" (turned or mirrored, wherever they stand now) or
  "moved or turned".
- The page does not check that a moved component leaves room, or that
  two do not overlap; a run of the saved file says what cannot be
  routed (section 8).

**Draw and remove nets.** With "Draw nets" ticked, a press on a port
and a press on a second port join the two by a net; the ports are then
drawn from a smaller size of the component on, and the pointer over a
port names it. The port a net begins at, pressed again, or Escape lets
the net go. "Remove net" (the key Delete) removes the picked net.
"Undo" takes back a net drawn or removed like a move, in the one order
in which things were done. "Move components" and "Draw nets" are two
uses of a press: ticking one unticks the other.

- A circuit with a net drawn or removed is another circuit, and it is
  saved whole: "Save circuit as" writes `<name>.gds`, `<name>.cir` and
  `<name>.toml` (section 7.1) into the directory the server was started
  in and loads the GDS. The moves, turns and mirrors made on the page
  go into it. The note under the buttons and the button itself say
  which of the two a save writes before it is pressed: "Save placement
  as" while only places were changed, "Save circuit as" from the first
  net or component that is added or removed.
- The name is of letters, digits and `_`. A path, and a name under
  which one of `<name>.gds`, `<name>.cir`, `<name>.toml` or
  `<name>.py` is there, is refused: a whole circuit is written over no
  file.
- A drawn net is named `net_<n>` with the first number no net of the
  circuit has, and comes last in the order of the nets. You are not
  asked for its direction: it points along the light by what the
  circuit says of its two components (an input, an output, the input
  side of a component), and where nothing says it, from the port
  pressed first to the one pressed second. The list of the nets shows
  a drawn net as "`<port>` and `<port>` (drawn)" until it is saved.
- Refused at once, before anything is saved: a port that is an end of
  a net already, and a port the router does not join: one that is not
  optical, and an optical one that is not of the router's width or not
  on its layer (the wide end of a taper). The page says which of these
  the port is, in the words of the reader of a GDS; the save refuses
  the same, should a net reach it another way.
- The circuit is written, read back and compared before its files get
  their names (section 7.1); one that does not come back as it was
  drawn is not written, and the page says what differs.
- One thing a saved circuit does not keep and the comparison does not
  look at: the ports a Python schematic names for the circuit as a
  whole (the `ports` of its netlist). The three files have no place for
  them. The router reads no such port, so the saved circuit routes as
  the loaded one; the page names them under "Saved as" when a save
  leaves them out.
- A circuit given as a GDS, one the page saved whole among them, is
  changed like any other: its components are moved, turned and
  mirrored, its nets drawn and removed. No placement file names a GDS,
  so every save of it, also one of places alone, writes the whole
  circuit under a name of its own; the page proposes the next number
  (`chip_2` for `chip`, `chip_3` for `chip_2`). The file it was read
  from is not written. The names of its components carry keys that
  change with every save; the names of its instances and nets stay.
- What the top cell of a GDS draws itself (a frame, a strip of
  waveguide) is shown as one more instance, `shapes_of_the_top_cell`.
  It is no component: it is moved and removed like an instance, it is
  not in the list beside "Add", and a save writes its shapes back into
  the top cell where it stands. The router keeps clear of what it
  draws on the waveguide layer, in the saved circuit as in the file
  that was given. Texts of the top cell (a label) are not read, so a
  saved circuit has none; the page says how many the file held.

**Add and remove components.** The list beside "Add" holds the kinds of
component the loaded circuit has and, once the list is used, the kinds
of the PDK. "Add" puts one more of the chosen kind at the middle of the
view, picks it and ticks "Move components":
move, turn and mirror it like any other, and draw its nets with "Draw
nets". "Remove component" (the key Delete) removes the picked component
with the nets that end at it. "Undo" takes back each of these like a
move.

- An added component is a copy of one the circuit has: the same
  component with the same settings, and what the circuit says of that
  one for the path-length analysis (an input or an output, its
  internal delay). Two kinds of one name, a component with two sets of
  settings, are told apart in the list by the instance that is copied
  ("`straight` (as `a`)").
- A component of a kind of the PDK has the settings the PDK gives that
  kind; they cannot be changed on the page yet (issue 42). The circuit
  says nothing of it for the path-length analysis: a run with matching
  names what it lacks, as for any circuit given as a GDS (section 7.1).
  The first use of the list asks the server for these kinds, which
  builds each of them once and takes some seconds; the page says that
  it waits.
- Of the PDK the page offers the kinds that are built without a
  setting of yours and have at least one port the router joins: an
  optical port of the router's width on its layer. Pads, marks, frames
  and waveguides of another width are left out, and the line under the
  list says how many and why. A component that has electrical ports
  beside its optical ones (a heater) is offered; a net is drawn at its
  optical ports only.
- One kind of the PDK is in the list and cannot be added,
  "ring_single_pn": a circuit with one does not come back from its
  files as it was drawn. The page says so when "Add" is pressed; the
  server tries a write of the one kind that is added, and not of every
  kind when the list is made. A kind whose cell does not name the
  function that built it ("die_frame_phix") could not be saved either
  and is not in the list.
- Its name is proposed (`<kind>_<n>` with the first number no instance
  has) and can be typed over. It is of letters, digits and `_`, and no
  instance of the circuit has it, whatever its capitals: a netlist does
  not tell capitals apart. A name that does not fit is refused at
  once.
- How many nets go with a component is said before it is removed: the
  button reads "Remove with 2 nets". The nets go with it in one step,
  and one "Undo" brings the component and its nets back, each net at
  its place in the order. The nets that stay keep their order.
- A circuit with a component added or removed is another circuit and is
  saved whole, like one with a net drawn or removed.

- The page draws the circuit itself: the server sends it once as data
  (the kinds of component with outline and ports, where each instance
  is put, the nets), and moving, zooming and picking need no request.
  It is a drawing of its own, not the layout: a component is its
  outline over all layers. The exact view of a layout is KLayout's, on
  the written GDS (`--show-klayout`). A component that is a few pixels
  small is drawn as a box.
- A run happens in a process of its own, so the page answers while it
  goes on. One page has one run at a time, and its circuit stays loaded
  until the run has ended or was stopped. A run ends with its server,
  however the server ends: Ctrl+C, a closed terminal, `kill`, and on
  Linux a server that was killed outright (`kill -9`): the system ends
  the run in the same moment. On another system a run whose server was
  killed outright looks for its server once a second, but only while it
  is not routing: routing is one long step that lets nothing else of
  the run happen, so such a run can go on to the end of its routing.
- A run writes where `route` writes: `build/` below the directory the
  server was started in, or the output directory of the form.
- The routes drawn are the centre lines the run writes into its GDS
  (`--centerline-paths`, on by default), smoothed to 0.02 um. A
  component the run added is a box, without its shape and its ports;
  KLayout shows them.
- The process of the run measures the lengths and reads the report of
  the check of the written file
  (`verification/<name>_gds_verification.json` beside the layout) when
  its run has ended, so a run takes that much longer (7 s for the 2,176
  nets of `benes_64x64_flat`) and the page has it at once. The name of
  the report is the same for every run of a circuit. It is shown only
  when it is not older than the layout, and each of its two parts only
  when it names this layout; the part about the circuit also has to
  count the nets the circuit has. What is not shown is said on the page
  with the reason, and crossings and connection are then not said per
  net: unknown is not 0. The lengths are measured in the layout itself
  and do not need the report. The members of a matched group and its
  target are not shown, and neither are the findings of the geometry
  check, which as a rule end a run before it writes a layout; the page
  names the error of such a run.
- A run that is ended while it writes its layout ("Stop", or a process
  that was killed) leaves the file it wrote into beside the layout
  (`unfinished_routed_<name>_<process>_<random>.gds`). The page removes
  that file of a run it started once the process has ended. It removes
  no such file of another run: one left by a run of the command line, or
  by a page whose server was killed with its run, stays until it is
  removed by hand.
- "GDS in KLayout" needs the program `klayout` on the PATH of the
  server; without it, or when KLayout ends as soon as it began, the
  page names the file. While the KLayout it started for a file runs, a
  further press starts no second one.
- `--port N` fixes the port. For a run on another machine, forward the
  port (`ssh -L <port>:127.0.0.1:<port> <machine>`) and open the same
  address locally.
- The address holds a token: a request without it is refused, and so is
  a request under another host name than 127.0.0.1 or localhost. The
  page takes the token out of the address bar once it is loaded and
  keeps it for its tab, so loading the page again works in that tab;
  in another tab or browser, open the address the server printed. The
  address with the token can stay in the history of the browser; it
  opens nothing once the server has ended, since every server makes a
  token of its own. The page as such is served to anyone on this
  machine and holds nothing: no token, no circuit. The
  server reads the circuit file a request names, and a Python circuit is
  Python that runs; the token keeps that to you.
- Ctrl+C in the terminal ends the server.
