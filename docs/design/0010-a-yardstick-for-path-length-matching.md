# 0010: A yardstick for path-length matching

Status: **proposal of 2026-12-14.** Four of its questions were decided
by the owner on that day (records
[0015](../adr/0015-the-written-gds-is-checked-in-every-matching-run.md),
[0016](../adr/0016-the-elite-cases-are-vendored-as-they-are.md),
[0017](../adr/0017-the-yardstick-cases-have-a-table-of-their-own.md),
[0018](../adr/0018-the-booked-length-is-the-length-of-the-written-centre-line.md)).
Built: slice 1 (pull request 162), the measure from polygon sides, and
slice 1a: the booked length is the grid length and the groups close on
the grid, the path layer (pull request 189), and the reading side (the
length of a net from its path, the polygon against its path, in the view
of slice 1 and in the command `lengths`; what it measures on routed
files is in section 8), and slice 2, the check in the run (2026-12-15;
what it does where this note left a choice, and what it measures on the
thirteen matching circuits, is in sections 3.4 and 8), slice 3, the
measured spread in the gate, and slices 4 and 5, the nine cases with
their pinned states and the yardstick table (2026-12-15; what was built
where this note left a choice, and the state of each case, is in section
8). Slices 1 to 5 are built; what is left is under "Later" in section 8.
Written from
[issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40) (the
rework of the matching, which is not part of this note) and
[issue 55](https://github.com/hibenj/TUMPhotonicRouter/issues/55) (a
verifier that reads the written GDS; this note takes its length part).

An unmarked statement was read in the code or a file, or measured for
this note on 2026-12-14 (read-only probes; the scripts are not in the
repository, and each slice turns the ones it rests on into tests).
*(inventory)* is taken from the inventories of the same day without
reading it again; *(not verified)* is from memory or from a web search
whose papers were not read.

## 1. Context

- The acceptance of a matched group compares lengths booked per route
  with booked lengths; the drawn polygon is measured by the logic harness
  and one end-to-end test, not by a normal run (`PURPOSE.md` section 2,
  finding `B5-04`).
- Every measure of a drawn length today is polygon area by route width:
  `tests/e2e/test_path_length_realized_gds.py` (1 um, two circuits),
  `logic_checks/realized.py` (0.5 %, in memory), `summarize_run.py`
  (the total only). Decision 0013 records that this measure was off by
  up to 1.07 um; the harness has compared on the router's centre lines
  since, which is the router's own data.
- The thirteen pinned matching circuits are one family (`heater_s_mod`
  and twelve cascades). The owner, on how to know that matching works:
  "nach public Problemen in Papern suchen und Benchmarks erstellen"
  (search published problems and make benchmarks), starting with the
  seven cases of ELITE (commit `85183b6`, BSD-3).
- The owner, on a length that looked 1 um off: "die inserted meanders
  werden ja von uns selbst in geometrie umgesetzt. das heißt wir müssen
  eigentlich ja genau wissen wie lang sie sind" (this code draws the
  meanders, so their length is known exactly). And, 2026-12-14: routed
  results may move "wenn unsere verifikation gut ist" (when the
  verification is good).

## 2. Goals and non-goals

- The verdict on matching rests on lengths measured in the written file,
  by code that takes nothing from the router's records (goal 1 of
  `PURPOSE.md` section 4).
- Seven circuits after ELITE's cases are benchmarks with a table of their
  own, the yardstick the rework of issue 40 is measured against (goal 3).
- No pinned number of the 27 paper cells and the 13 matching circuits
  moves (goal 2), but for slice 1a (record 0018): it moves booked
  lengths by nanometres and re-pins what follows from them (section 6).
- The user writes nothing new: the check needs the circuit and the file
  (the owner's "möglichst nutzerfreundliche Eingabe" of 2026-12-10,
  which note 0009 ties to goal 5).

Not part of this note: the rework of the matching; how groups and targets
are derived (non-goal of issue 40); the other clauses of issue 55
(clearance, crossings, connectivity); running ELITE, or giving this
repository's circuits to it; a new input format; `gds_length_um` of the
two gates, which stays area by width (it is pinned to 0.01 um on 40
cells and is compared with itself only).

## 3. Design, part 1: lengths measured in the written GDS

### 3.1 The measure

Per net, the length of the centre line of its waveguide, from the file
alone:

1. Read the file with KLayout; merge the shapes of the top cell on the
   route layer (1, 0). The merge undoes the split at 4000 vertices:
   `cascade_16_folded` holds 380 shapes there and 177 polygons after the
   merge, for 177 nets.
2. The position of a port is the instance's transformation applied to
   the port in the cell's `kfactory:ports:N` meta information; the name
   of an instance is its property 0.
3. The polygon of a net is the merged polygon that has an end edge (a
   "cap": as long as the port is wide to 2 nm, its mid-point within 1 nm
   of the port) at each of the net's two ports. On twelve routed cascade
   files (1,548 nets) this rule found every net, and each polygon once.
4. The length is the mean of the two side lengths:
   `(perimeter - cap_1 - cap_2) / 2`.

Step 4 is an identity for what the realization draws
(`generate_waveguide_polygon`: mitred joins, square ends): at a vertex
that turns by an angle t the outer side gains `w tan(t/2)` and the inner
side loses the same, so the two sides sum to twice the centre line.
Area by width is an identity too. Both hold for the sampled polyline,
which is what the router books (`sampled_quarter_arc_length_um`; it is
0.51 nm shorter per quarter arc of 10 um than the ideal arc). They
differ in what the rounding of the vertices to the 1 nm grid does:

| error term | area / width | mean side length |
|---|---|---|
| unrounded strip (synthetic, 12.3 mm) | 1e-9 um | 3e-9 um |
| rounding, per vertex, first order | displacement x edge / w: 0.57 of the displacement on a 10 um arc | displacement x turn / 2: 0.014 of it |
| the same, added up over a serpentine of equal arcs (synthetic, 12 offsets) | rms 0.26 um, worst 0.55 um | rms 0.0095 um, worst 0.018 um |
| a 45 degree straight of 1 mm (half width 0.1768 um is drawn as 0.177) | up to +1.26 um | 0.0000 um |
| twelve routed cascade files, per net against the booked length | up to 0.93 um (56 ppm) | up to 0.043 um (3.0 ppm) |
| the same, as spread of a group | up to 1.07 um (the number of decision 0013) | up to 0.026 um; outputs 0.027 um |

A centre line rebuilt from paired side vertices is no better (rms
0.0087 um on the synthetic case) and needs a pairing that KLayout's
removal of collinear points and the split break. A `PATH` written on a
documentation layer is no better either (rms 0.011 um): its points are
on the same grid. The grid of the file is the floor, about 3 ppm of a
meander; no measure of the geometry gets under it.

### 3.1a Where the 0.03 um comes from, and how it goes away

The owner, 2026-12-14, on the tolerance: "die toleranz sollte eignetlich
extrem niedrig sein. wie gesagt wir berechnen doch unsere eigene
geometrie die wir einsetzen" (it should be extremely low; this code
computes the geometry it puts in). So the tolerance of the matching is
not raised. Two things have to be kept apart: the tolerance of the
matching, and the uncertainty of a measure taken in the file.

Measured on 2026-12-14 (`rounding_probe.py`, one routing run each,
stopped at stage `realized`; A is the centre line the polygon is drawn
from, as floats, which is what is booked; B the same points rounded to
the 1 nm grid; C the mean side length of the drawn polygon):

| | `cascade_8_compact` (81 nets, longest 6.2 mm, 2,269 points) | `cascade_16_folded` (177 nets, longest 18.6 mm, 36,619 points) |
|---|---|---|
| B - A per net, largest / rms | 1.03 / 0.15 nm | 7.98 / 1.27 nm |
| C - A per net | 2.89 / 0.65 nm | 42.85 / 5.08 nm |
| C - B per net | 1.87 / 0.53 nm | 37.58 / 4.95 nm |
| largest group spread on A | 0.000 nm (26 groups) | 0.000 nm (58 groups) |
| largest group spread on B | 0.793 nm | 11.724 nm |
| largest group spread on C | 2.045 nm | 25.691 nm |
| drawn polygons XOR the points of B widened as a GDS path of 0.5 um | 13,257 slivers, 3.68 um2; none left after shrinking by 1 nm | 146,006 slivers, 41.69 um2; none left after shrinking by 1 nm |
| length of that path from its integer points, against B | equal to 1e-6 pm | equal to 4e-6 pm |

What this says:

- The matching is exact on what it books (spread 0.000 nm on A). The
  booked line has points that are not on the grid of the file.
- The file cannot hold that line. Rounding the centre line alone costs up
  to 8 nm per net and 12 nm in a group; the two sides of the polygon,
  each vertex rounded on its own, cost up to 43 nm and 26 nm. The
  0.03 um is the second number: an uncertainty of reading a centre line
  back from rounded sides, growing with the number of arc points, and no
  error of the matching.
- The drawn polygon is the grid centre line widened, everywhere to less
  than 2 nm. So the grid centre line is a true description of what is
  drawn, and its length is a sum over integers that every reader
  computes alike.

The cause is removed in two steps, instead of a tolerance of 0.1 um:

1. **Book what is written.** The centre line is rounded to the grid of
   the file before its length is booked and before the meander is
   tuned, so that the matching closes on B and not on A. The spread of
   a group on the grid line then is what the tuning of a meander can
   reach in steps of the grid: the tip of a U-turn moved by 1 nm changes
   the length by 2 nm. A probe without a change of the kernel
   (`grid_close_probe.py`, 2026-12-14) rounds every centre line of a
   routed run to the grid and closes the groups again by moving the tip
   of one U-turn per meander by whole nanometres:
   `cascade_16_folded`, 58 groups, 57 meanders: 11.724 nm before,
   0.978 nm after, three sweeps, the largest move 6 nm;
   `cascade_8_compact`: 0.793 nm, no move needed. So under 1 nm is
   reachable on the grid line. The probe does not check the clearance
   of the moved tip (6 nm against a clearance of 3 um) and leaves out
   the outputs group; where the step is built, in the kernel's tuning or
   as a closing pass on the planned centre line before it is drawn, is
   for the slice to settle, and the probe is the second way. This moves
   routed lengths by nanometres: at most 8 nm per net from the rounding
   and 12 nm from the closing here, against the 0.01 um to which
   `plm_baseline.json` compares; whether a pinned number moves is
   measured in the slice.
2. **Write that line into the file** as a `PATH` per net on a layer of
   its own, and check two things in the file: the group spread on the
   lengths of the paths, to the tolerance of the matching itself (the
   measure has no uncertainty, the points are integers); and that the
   polygon of each net is its path widened to the route width, to 2 nm
   (the XOR above). The second check is what makes the path more than
   the router's word: a path that does not describe the polygon fails.

With both steps the tolerance on the file is the tolerance of the
matching, a few nanometres at most and set by the grid, with no
allowance for the measure. Without the layer (step 1 only) the polygon
sides stay the only reading of the file, and their uncertainty (38 nm
against the grid line on the longest net here) stays; the mean side
length of 3.1 then remains the measure, for a file that has no paths
(one not written by this router, or the reference of 4.3).

Reported as "not measured" instead of a number: a polygon without
exactly two caps, and a join cut by the mitre limit (a turn above 151
degrees at one vertex; a sampled arc turns 1.6). A net cut at crossing
components is the sum over its pieces plus the port-to-port length of
each crossing; not tried, since matching with crossings is not a
supported combination (`ARCHITECTURE.md` 2.13).

Run time of the probe (read, merge, assign, measure, recompute the
arrivals; Python with KLayout): 0.11 s for `cascade_8_compact`, 1.0 s
for `cascade_16_folded` (5.7 MB, 623,000 polygon points), of which 0.45 s
is read and merge. The runs took 5 and 14 s in the capture of
`reproduction/PLM.md`. Not measured: `heater_s_mod` (the file at hand
was written without matching) and the paper cells.

### 3.2 What is shared with the router, and what is not

Shared, because it states the task and not the result: KLayout as
reader; the circuit as it was read (instances, ports, nets, node types,
input ports, internal delays); the graph of the circuit along the light
(`plm/path_length_graph.py`: its nodes and edges, not its arrivals).

Not shared: the records, their centre lines and lengths, the meander
plans and reports, the realization, the kernel, the top cell's
`kfactory:info`. The checker recomputes the arrivals itself (latest
incoming arrival plus internal delay, in topological order). Today's
end-to-end test finds a net's polygon by the record's centre line;
rule 3 replaces that with the ports of the file.

### 3.3 What is checked

1. **Every net is measured**: one polygon with two caps, or pieces and
   crossings. Otherwise an error that names the net.
2. **The group property**: the arrivals over the nets into a node with
   two or more inputs, and at the outputs when they are matched,
   recomputed from the measured lengths and the internal delays, have a
   spread within a tolerance. A group the circuit declares unmatched is
   counted and shown and does not fail (decision 0006).
3. **The drawing is the booking**: where records exist (in the flow), a
   net's measured length equals its recorded length plus the meander
   drawn on it. On the paths of the file (3.1a) the two are equal: the
   same integers, compared to 1e-6 um. On polygon sides, for a file
   without paths, to 5 nm + 5 ppm (the largest seen is 3.0 ppm). This is
   the statement that tells a wrong drawing from a wrong booking when 2
   fails.

The tolerance of statement 2 follows 3.1a (record 0018): on
the paths of the file it is the tolerance of the matching; on polygon
sides alone it cannot be under the uncertainty measured there. For
scale, with an effective index of 2.4 and a
group index of 4.2 *(not verified; usual values for a 500 x 220 nm
silicon strip at 1550 nm)*: 1 nm is 0.56 degrees of phase, the floor of
0.027 um is 15 degrees, 0.1 um is 56 degrees or 1.4 fs. That is why the
uncertainty of the polygon sides is not taken as the tolerance.

The internal delays are the declared ones (decision 0012). The file
gives a second reading: the distance between the input and the output
port of the cell is 25.5 um for `mmi2x2` and 320 um for the heater, the
declared values. A delay that differs from this distance is a note, not
an error (a spiral differs by design).

### 3.4 Where it runs and how it enters the verdict

Decided (record 0015): in every run that has matching on and writes a
GDS, after the file is written. The file is read back, the report goes
to `build/verification/<benchmark>_gds_verification.json` under a key
`lengths`, and the SUMMARY line gets `gds_length_errors` (statements 1
and 3) and `plm_measured_spread_um` (the largest spread of statement 2);
both print `-` when no file was written (`--show-klayout`, a failed
photonic verification). Decision 0006 stays as it is: a run has one
verdict, the field `ok`, good only when the photonic verification, the
crossing report, the path-length matching and the electrical routing are
in order. No fifth part is added. What changes is what "the matching is
in order" rests on: the booked acceptance passed, as today, and the
measured one did. A group declared unmatched is counted and shown in the
measured check too and does not make the run bad (second paragraph of
0006). `PURPOSE.md` section 2 lists "what that verdict rests on, and
what it does not"; its sentence that the lengths of a matched group are
booked and not measured in a normal run (`B5-04`) is replaced in slice 2
by what is measured, in which file, to which tolerance.

`realized.length_not_the_record` of the logic harness (polygon area by
width against the record, 0.5 %, in memory) stays. At 0.5 % it never was
a length check that could see a matching error (0.5 % of a 10 mm net is
50 um); what it catches is a wrong width or a missing or doubled piece
(`tests/logic/test_realized_checks.py`: a doubled width gives 48
findings), on every benchmark, also those without matching and without
a written file. Its docstring and `ARCHITECTURE.md` line 1072 say after
slice 2 that the length to the nanometre scale is held by the check of
this note. A run that fails here ends as every `ok=no` run does, after the
SUMMARY line and with the GDS written.

A subcommand checks a written file against a circuit without routing,
for the reference of section 4.3 and for a file routed earlier.

**As built in slice 2** (2026-12-15; `verify/gds_length_check.py`,
`flow_gds_check.py`, `ARCHITECTURE.md` 2.14 and 2.16), where it differs
from the paragraphs above or settles what they leave open:

- The SUMMARY line gets **no** field. The result is one line of the log
  before it (`gds length check: passed=... nets=... measured=...
  groups=... largest_spread_um=... output_spread_um=... measure=...
  failures=... gds_length_check_s=...`), the report file named above, and the phrase
  of the verdict, which names the first three failures with their
  numbers. `gds_length_errors` and `plm_measured_spread_um` are not
  printed; a run that writes no file says `gds length check: not run
  (...)` instead of two `-`. Reason: the line is held as text by tests,
  three documents and the scripts of another strand, and the two numbers
  enter the tables with slice 3. Slice 3 adds the two fields (below).
- The tolerance of a group is 2 nm (decision 0019), by the predicate of
  the acceptance, not the 1 nm this note names in places.
- On polygon sides (a file without paths) statement 3 is held to 5 nm +
  5 ppm as 3.3 says, and statement 2 is **reported and not judged**: 3.3
  says only that its tolerance "cannot be under the uncertainty measured
  there" and names no number, and none is invented. Such a run takes the
  fallback `verify.lengths_from_polygon_sides`. *(To be confirmed: a
  number for this case, or that the case stays unjudged.)*
- The spreads are walked with the function of the acceptance
  (`realized_arrivals` and the new `arrivals_with_net_lengths` are one
  walk), on the graph of the run's analysis; of the analysis no routed
  length is read.
- The second reading of an internal delay (the distance between two
  ports of a cell) is not built.

**As built in slice 3** (2026-12-15; `flow_stats.py`,
`scripts/results/plm_table.py`, `ARCHITECTURE.md` 2.16 and 8.1):

- The SUMMARY line has the two fields, directly after
  `meander_inserted_um`: `gds_length_errors`, the number of failures of
  the check (every statement of 3.3, not only 1 and 3 as the second
  paragraph of this section says: a group over the tolerance is a
  failure too, and the verdict reads the same list), and
  `plm_measured_spread_um`, the largest spread measured in the file over
  the groups and the outputs that are held to the tolerance, to six
  decimals of a micrometre. Both print `-` when the check did not run.
- A group declared unmatched enters neither field: it is no failure, and
  its spread is left out of the largest one, which a declared group
  would otherwise set unseen. It stays in `plm_over_tolerance` and in
  `over_tolerance=`, `declared_unmatched=` and `largest_spread_um=` of
  the line of the check. When every group and the outputs are declared,
  the spread prints `-` beside `gds_length_errors=0`. No public circuit
  declares a group; the case is held by a test on a made-up file
  (`tests/test_gds_length_check.py`).
- For a file measured from the sides the field shows the measured
  number, which is reported and not judged there.
- `docs/plm_baseline.json` gains four compared quantities, not one:
  `gds_length_errors` and `measure` (exact), `measured_group_spread_um`
  and `measured_output_spread_um` (to 1e-6 um, a tolerance of their own;
  the 0.01 um of the lengths sees nothing at 2 nm). A compared quantity
  an entry of the baseline does not hold is a mismatch.
- Where a float enters the measured number: the points of a path are
  whole database units, the length of a segment is `math.hypot` of two
  integers (irrational for every chord of a bend), the segments are
  summed in the order of the file (`sum`, compensated since Python
  3.12), the sum is multiplied by the database unit, and the walk adds
  the declared delays. A spread is therefore no whole number of
  nanometres (0.422 nm on `cascade_8_compact`) and is equal between
  machines to the noise of these steps, not bit for bit by
  construction. Seen: three runs of `cascade_8_compact` in three
  processes give every net length and every spread bit-equal
  (difference 0.0); the same lengths summed another way, by the records
  of the router, are at most 3e-9 um away (slice 2, below). The
  comparison at 1e-6 um is 300 times that. Not measured: another
  machine, another Python.

### 3.5 Room for the rest

- The file with the routes added (`circuits/gds_result.py::_add` on
  `origin/feat/gds-result-is-the-file-with-routes`) copies shapes and
  added instances and not the top cell's meta information. The checker
  reads none of it, so it works on that file; `plm_table.py`, which
  reads the spreads from `kfactory:info`, can take them from the report.
- A polygon of the top cell on the route layer that is no net's (a
  user's own shape) is counted and listed; the connectivity check
  judges it later.
- Steps 1 to 3 of 3.1 are a view of the file in a module of its own
  under `verify/`, which clearance, crossings and connectivity can read
  too. Whether those use KLayout's own checks (open in issue 55) is not
  decided here.

## 4. Design, part 2: seven circuits after ELITE's cases

### 4.1 How a case becomes a circuit

Vendored verbatim under `benchmarks/data/elite/`: the seven `path.yml`
and the seven `final_paths.txt` (21 kB together), ELITE's `LICENSE`
(BSD-3, "Copyright (c) 2024, Xiaofei Yu") and a line naming the commit.
One builder `benchmarks/elite.py` reads a `path.yml` when the module is
imported, as `multiportmmi_yaml.py` reads `benchmarks/data/*.yml`; seven
modules `elite_opa4.py` ... `elite_bba14.py` call it, each with a
`.toml`. Nothing generated is checked in (record 0016).

This departs from note 0008, section 3 and slice 5, which name a
converter `scripts/convert_elite_case.py` that writes a module once per
case. What stays of 0008 and of decision 0009: a case is a Python module
with `build_schematic()` that the one reader reads; `path.yml` does not
become an input format of the router, and no flag takes it. What
differs is where the pins are written down: in the vendored YAML, read
by the builder, instead of in seven generated modules. Reasons: 0008's
own goal 5 asks for "no generated source code"; a generated module is a
second copy of the pins that nothing compares with ELITE's file; the
committed `final_paths.txt` are vendored in either case, for the
reference line and as test input; `multiportmmi_yaml.py` already reads
`benchmarks/data/*.yml` this way. For the converter speaks: the modules
are readable without the YAML, the import parses nothing, and
`benchmarks/data/` gets no BSD-3 file besides the licence note in each
module. The owner chose the vendored files (record 0016).

| ELITE | here |
|---|---|
| pin: a grid point, 10 um pitch | an instance of one cell `elite_pin`: a stub 0.5 um wide with one optical port on its face, at the point times 10 um |
| `source_direction`, `target_direction` 0..3 | the port's orientation 90, 0, 270, 180 degrees: the way the wire leaves the pin, at both ends (holds for all 65 committed paths) |
| `source`, `target` | node types `input`, `output` |
| `bbox` | the routable box: the bbox times 10 um, grown by half a pitch, because the committed paths run on the bbox lines in six cases. Today the box is that of the components plus `--chip-add-*`; the builder places two corner markers (`die_bbox` exists in the config and has no flag) |
| obstacle: an inclusive set of grid points | an instance of a rectangle on an obstacle layer, the points grown by `pitch/2 - clearance - w/2`, so that a centre line is refused exactly within half a pitch of a blocked point; in OPA9, where the obstacle holds a pin, it begins at the pin's face and is a shape of that pin's instance, not an instance of its own: the pin sits on the edge of the blocked body, and the router keeps its clearance to the shapes of foreign instances also at a port, so a foreign rectangle at the face of a port would block the port (issue 187). An obstacle with two pins, or a pin in two obstacles, is refused: no vendored case has one |
| radius 10 um, width 0.5 um, no diagonals in the matched stage | `bend-radius-um = 10`, the fixed width, `allow-45-degree-turns = false`, `crossings = false` |
| one wire per grid point | the clearance of the run (section 9) |
| one group, all nets | `path-length-matching` and `path-length-match-outputs`: the outputs are one group, no combiner component is needed |
| `target_length`, absolute, in sharp-corner grid units | not carried: the target is the latest arrival, as for every circuit here |
| ODL6 `external_length_grid` | internal delays of the source pins: 100, 80, 80, 40, 40, 0 um for the sources at y = 0, 20, ..., 100 um (the order of `metrics.csv`, not of the YAML) |
| OPA4 `exclude_terminal_access_grid`; `loss`, `lut`, `astar`, `detour`, `general`, `final` | not read |

### 4.2 What the cases may be called

"After ELITE", not "the ELITE cases". Taken over: pins, directions, box,
obstacles, radius, width, the one group, the delays of ODL6. Not taken
over: the absolute target, the grid, the sharp-corner length. ELITE's
notes say pins were adjusted by hand (OPA4, BBA8A) and ends swapped
(BBA8B); the YAML is taken as it is.

### 4.3 What is compared, and what "works" means

A case works when its run ends `ok=yes` with section 3 in it: every net
routed, no verifier error, the measured spread of the outputs within the
tolerance. The table adds, per case, as numbers and not as a verdict:
the common arrival and the longest net before matching, the meander
length, the total length measured in the file, the bends per net
(absolute turning of a side of the polygon by 90 degrees), the times.

ELITE's committed numbers beside them, and what each is worth:

| quantity | comparable? |
|---|---|
| matched or not | yes: both say spread zero, each in its own measure |
| ELITE's lengths and targets in um | no: corners are counted sharp, and the committed paths have 4 to 88 stretches of one grid between two bends per case *(inventory)*, which a radius of 10 um cannot draw |
| total length | against a reference line: the committed paths drawn with arcs of 5 um, the largest radius every path admits (below). It favours ELITE by the smaller radius |
| bends per net | yes. ELITE equalises them because its length ignores arcs and its loss model prices a bend like 200 um of waveguide. Here length includes the arcs; what stays is the loss and the phase of a bend against a straight of its length *(size not verified)*, so the bend spread is shown and not gated |
| loss | only as ELITE's formula applied to both geometries |
| run time | no: ELITE reports none *(inventory)* and is not run |

The reference line, computed from `final_paths.txt` (each 90 degree
corner shortens a path by `(2 - pi/2) R`):

| case | nets | target, sharp um | longest pin distance, um | bends per net | sum sharp, um | sum with 5 um arcs, um | spread with arcs, um |
|---|---|---|---|---|---|---|---|
| OPA4 | 4 | 360 | 360 | 4 | 1440 | 1405.7 | 0 |
| OPA9 | 9 | 680 | 620 | 8 | 6120 | 5965.5 | 0 |
| OPA16 | 16 | 1520 | 1320 | 10 | 24320 | 23976.6 | 0 |
| ODL6 | 6 | 260 with delays | 100 | 8 to 10 | 1220 | 1095.5 | 4.29 |
| BBA8A | 8 | 950 | 950 | 5 | 7600 | 7514.2 | 0 |
| BBA8B | 8 | 2860 | 2840 | 9 | 22880 | 22725.5 | 0 |
| BBA14 | 14 | 1430 | 1430 | 11 | 20020 | 19689.5 | 0 |

ODL6 is the one case whose match does not survive real arcs: its nets
differ by two bends. Drawn as strips, these 65 paths are also test
input for section 3 that the router did not make, with lengths known in
closed form.

Not measured: whether today's matcher routes and matches any of the
seven. ODL6 asks for 20 um more on a net, under the smallest meander of
24.83 um (`minimum_insertable_extra_length_um` of the cascades), in a
box of 100 x 150 um.

### 4.4 Gates and pins

- A table of their own (`scripts/results/plm_yardstick.sh`,
  `docs/plm_yardstick.json`, made with `plm_table.py`) with a column for
  the state of a case: matched, routed and not matched, not routed. The
  state is pinned as it is: a case that does not work is an open target
  of issue 40 and no failing gate, and a change of state is a re-pin
  with its reason, in either direction.
- The seven do not enter `REQUIRED_CELLS` or `plm_baseline.sh`, which
  mean "has to route" (record 0017).
- As public modules they need entries in
  `tests/baselines/logic_findings.json` (three configurations each); a
  case that does not route is named in `KNOWN_ERRORS` with issue 40.

### 4.4a An eighth case: the compact fold at 700 um

`cascade_16_folded_compact` at a column pitch of 700 um is a case of the
yardstick beside the seven. Decision 0013 records it: with the physical
MMI length the matching finds no meander for two nets that need
9649.92 um each (`no_candidate`); the circuit fails from 700 to 750 um
and routes clean from 760 um, and the pinned circuit moved to 800 um.
The owner's first answer there was to keep 700 um "held as a circuit
that does not route at present"; the yardstick table is the place for
exactly that. It is a module `cascade_16_folded_compact_700.py` that
calls the cascade builder with `column_pitch_um=700` and the `.toml` of
the pinned circuit; its pinned state today is "routed and not matched"
*(the state is taken from decision 0013 and issue 40, not run again for
this note)*. Unlike the seven it is this repository's own circuit with
components and internal delays, and it is the one case known to fail
for the reason issue 40 names: no room is made for a meander.

*Since 2026-12-15 its pinned state is "matched".* Slice R2 of design
note 0011 chooses the comb from the room (fewest U-turns whose exact
height fits), and with it the two nets get their 9649.92 um: 58 groups,
149763.036 um of meander on 57 nets. The failure was the fixed list of
comb heights the planner tried, not missing room. The case stays in the
yardstick under its name, now as one that has to stay matched or be
re-pinned with a reason.

### 4.5 Other published sources, for later

| source | what it would give | state |
|---|---|---|
| Wu et al., PIC routing with delay matching, DATE 2025 (the group of ELITE) | the earlier flow: length matching, then bend matching | *(not verified: search result, paper not read)* |
| a constraint-aware router with hybrid waveguides, ICCAD 2025 (same group) | length matching among nets, fewest bends | *(not verified)* |
| Wang and Stroobandt, arXiv 2509.23463 | exact-length two-pin paths on a programmable mesh; another problem class | *(not verified)* |
| Yan and Wong, "BSG-Route", ICCAD 2008, TCAD 2009 | length matching on boards; ELITE's BBA8B note names a "BSG channel" | *(not verified)*; public test data not known |
| gdsfactory `route_bundle(path_length_matching_config=...)` | the matching a gdsfactory user has today, as a baseline on the same pins | the argument exists in the installed 9.51.0; not tried |
| arrayed waveguide gratings (Smit and van Dam, 1996) | N arms with a constant length step: designed delays, like ODL6 | *(not verified, from memory)* |

## 5. Alternatives considered

- **Area by width, with a tighter tolerance.** Its error is 56 ppm on
  the routed files and 0.13 % on a diagonal; a tolerance under 1 um
  would fail correct layouts.
- **Polygon sides only, with a tolerance of 0.1 um.** The first form of
  this note. Not proposed any more: it makes the uncertainty of a
  measure the tolerance of the matching (3.1a).
- **The waveguide itself written as a `PATH` element** in place of the
  polygon. The file would hold the centre line and the width exactly.
  Not proposed: the output contract says a polygon per net, and how a
  path with 36,000 points and its joins is turned into a mask differs
  between tools.
- **Lengths and groups read from `kfactory:info`.** Not independent,
  and absent from the file with the routes added.
- **Nets found by KLayout's netlist extraction.** Needs every cell
  recognised as a device; the caps at the ports suffice for a length.
- **A combiner component at the targets**, so that the group is "a node
  with two inputs". A component spanning pins about 1 mm apart is an
  obstacle no case has; the outputs group says the same.
- **A declared group or an absolute target as new input; the router
  reading `path.yml`.** The first changes how groups and targets are
  derived (a non-goal of issue 40), and ELITE's target is no physical
  length; the second is a third input format (decision 0009).
- **The seven into the thirteen at once.** Would say they have to route
  before anyone has seen that they do.

## 6. Effect on the pins

- Slices 1, 2 and 3 change no stage of the routing, so no routed
  number moves by them. Slice 1a does. Measured 2026-12-14 on the
  thirteen matching circuits and the public cells that route in under
  two minutes, the tree before against the tree after:
  - The booked length of a net is its length on the 1 nm grid. Before
    the closing the extra length of a net with a meander is up to 8.8 nm
    from its request (`cascade_16_folded`); the closing brings every
    group and the outputs of every circuit within 2 nm on the grid
    lengths (largest: 0.994 nm in a group, 1.919 nm over the outputs of
    `cascade_16_compact`), in one or two walks, with tip moves of at
    most 6 nm on at most 19 nets, none refused, in at most 0.65 s.
  - `docs/plm_baseline.json`: `gds_length_um` moves on all thirteen, by
    -0.203 to +0.237 um (the requests are computed from grid lengths,
    so the combs differ by nanometres, and the area of a polygon by its
    width follows a comb to less than that; -0.014 um on
    `heater_s_mod`, -0.010 um on `cascade_8_compact`);
    `meander_inserted_um` by +0.002 to +0.012 um; `group_spread_um` and
    `output_spread_um` from 0.0 to at most 0.000994 and 0.001919. Over
    the 0.01 um of the comparison: `gds_length_um` on twelve or thirteen
    (`cascade_8_compact` is on the limit), `meander_inserted_um` on the
    three largest. The verdicts, counts of nets, groups and groups over
    tolerance are unchanged.
  - `docs/routed_results.json`: no number moves. The stored points of a
    record are not rounded (below), so the polygons of an unmatched
    circuit are the same; routing, crossings and verification are
    identical on all 27 cells, routed again on commit 3f110bd.
  - Storing the grid points in the records (the second reading of
    decision 0018) was measured and is put off (record
    [0020](../adr/0020-the-grid-length-is-booked-now-and-the-polygons-follow-later.md)).
    The kernel refuses
    to draw a net that leaves a port straight into an arc once its
    points are rounded (`multiportmmi_8x8` guided: 20 of 111 nets;
    `clements_8x8`: 2 of 79; every `multiportmmi` cell and
    `clements_8x8` turn to `ok=no`), because its tangent check at a port
    allows 1e-6 and the rounding turns a first chord by about 1e-3 rad.
    Where it routes, `gds_length_um` of every Benes cell moves (from
    -1.1 um on `benes_4x4_flat` guided to +602 um on `benes_64x64_flat`
    with tiles): a strip at 45 degrees whose centre line lies on the
    grid has every vertex rounded outward and is about 1.3 nm wider.
- The verdict of a pinned run can turn to `no` only if the new check
  fails. With the paths in the file its tolerance is that of the
  matching; all thirteen circuits are measured in slice 1a and 2 before
  anything is merged.
- Added, with no existing number moved: four compared quantities in
  `docs/plm_baseline.json` (slice 3; every quantity compared before is
  equal to the last digit in the file written again, 3.4 and section
  8), two fields in the SUMMARY line (slice 3; the tests and documents
  that hold its text follow), 24 entries in
  `tests/baselines/logic_findings.json` (slice 4; 27 as built, with the
  ninth case), and `docs/plm_yardstick.json`, which is new. The pinned
  test count: section 8.

## 7. Checks

- Unit tests of the measure on strips of known length: straight,
  diagonal, arcs, a serpentine of 10 mm, split at 4000 vertices, cut at
  a crossing, and the 65 ELITE paths. The side measure is within
  5 nm + 5 ppm of the known length; the path measure, on the same
  strips written with their paths, is equal to it to 1e-6 um, and the
  polygon-against-path check passes at 2 nm and fails for a path moved
  by 5 nm.
- A test that forces the failure: a file with one net shortened by 1 um
  is refused, and the report names the group.
- `test_path_length_realized_gds.py` keeps its two cases and calls the
  new check; its 1 um and its unused `GATE_TOLERANCE_UM` go.
- The matching gate compares the measured spread of its two circuits.

### 4.4b A ninth case: `heater_s_mod` in the order of its netlist

Added on 2026-12-14 (record 0017). `heater_s_mod` is pinned and matches
when its nets are declared in the order of its Python module. With the
same 81 nets and the same tables in the order of the netlist, which is
the order the GDS reader gives, the matching fails: "1 edge(s) in 1
group(s) retain physical residual", at most 149.92 um; the Python
module with only its nets reordered fails alike *(found by the session
that built the GDS reader, comment of 2026-12-14 in issue 40; not run
again for this note)*. Whether a circuit can be matched depends on the
order its nets are declared in. The case is a module that builds
`heater_s_mod` and reorders its nets; its pinned state today is "routed
and not matched". The twin is built in
`tests/test_circuit_from_gds.py::test_a_circuit_routes_to_the_same_waveguides_from_its_gds_as_from_python`.

## 8. Slices

Slices 1, 2 and 4 add tests; pull request 158 makes the pinned pass
count a lower bound, after which an added test moves no pin.

| # | slice | checked by | adds tests | pinned number |
|---|---|---|---|---|
| 1 | The view of a written file and the length of a net from its polygon sides, as a library and a subcommand; nothing in the flow calls it. Built in pull request 162, without the path measure, which waited for record 0018 | unit tests of section 7; the probe numbers of 3.1 as tests | yes, 23 | none |
| 1a | The centre line rounded to the grid before it is booked and tuned (kernel and realization); the grid line written as a `PATH` per net on a layer that can be switched off; the length of a net from its path and the polygon-against-path check in the view of slice 1 | the 13 matching circuits and the 27 cells, before and after; the spread on the grid line measured | yes, few | lengths move by nanometres; any pinned number that moves is shown with its `Pin:` paragraph |
| 2 | The check in the run: report, one line of the log (no SUMMARY field, 3.4), the verdict; the end-to-end test moved; `PURPOSE.md` section 2 and `ARCHITECTURE.md` 2.14, 2.16, 2.17. Built 2026-12-15 | the 13 measured first and after (below); the two gates | yes: 26 fast and 4 end-to-end (the forced failure among them); 2 changed (`test_path_length_realized_gds.py`) | none moves |
| 3 | The two fields of the SUMMARY line; the measured spreads, the failures of the check and its measure in `plm_table.py` and in the gate. Built 2026-12-15 | `plm_baseline.sh`, all 13 (below); the two gates | yes, fast ones, and the end-to-end tests of slice 2 read the two fields | `plm_baseline.json` gains four compared quantities; none that was compared moves |
| 4 | The vendored files, `benchmarks/elite.py`, seven modules and `.toml`; `cascade_16_folded_compact_700` (4.4a); `heater_s_mod` in netlist order (4.4b). Built 2026-12-15, with the pin of the states (below) | each routed once; the state of each written into the module | 36 by parametrisation (9 `.toml`, 27 harness runs) | `logic_findings.json` gains 27 entries |
| 5 | The yardstick table, its script and `docs/reproduction/PLM_YARDSTICK.md` with the first capture and the reference line. Built 2026-12-15 | the capture | no, or 1 | `plm_yardstick.json` is new |

**Slice 1a, the reading side, as built** (2026-12-15;
`verify/gds_lengths.py`, measured on files routed for it, one run each):

| file | nets | measured by path | largest path length minus record, um | drawings equal / unequal / not checked |
|---|---|---|---|---|
| `heater_s_mod` | 81 | 81 | 7e-11 | 81 / 0 / 0 |
| `cascade_8_compact` | 81 | 81 | 1e-10 | 81 / 0 / 0 |
| `cascade_16_folded` | 177 | 177 | 3e-9 | 177 / 0 / 0 |
| `benes_4x4_flat` | 40 | 40 | 3e-13 | 36 / 0 / 4 |
| `benes_4x4_flat`, `--configuration tiles` | 40 | 36, and 8 of 8 pieces | 2e-13 | 44 / 0 / 0 (nets and pieces) |
| `benes_8x8_flat` | 128 | 128 | 7e-13 | 108 / 0 / 20 |
| `clements_8x8` | 79 | 79 | 2e-12 | 79 / 0 / 0 |

Every "not checked" is a net through a crossing component (a whole path,
a polygon cut at the component). With `--configuration tiles` the four
nets through a tile are not measured as a whole: the file holds two
paths per net, port to tile and tile to port, and no line for the way
through the tile; the eight pieces are measured and checked between the
ports they join. The tolerance of the drawing is fixed at "nothing left
after a shrink by one database unit"; no routed net needed more. A file
without paths is measured from the sides as in slice 1 and says so; the
name of that fallback in `records/fallbacks.py` comes with slice 2, when
a run takes it.

**Slice 2, the check in the run, as built** (2026-12-15; one run per
circuit with the check on, in one process each; "as pinned" compares
`ok`, `verifier_errors`, `plm_groups`, `plm_over_tolerance` and
`meander_inserted_um` of the SUMMARY line with `docs/plm_baseline.json`,
and the two spreads read from the file with its `group_spread_um` and
`output_spread_um`, to 1e-6 um):

| circuit | as pinned | nets measured by path / not | largest path length minus record, um | largest group spread, nm | output spread, nm | drawings equal / unequal / not checked | check, s | of the run |
|---|---|---|---|---|---|---|---|---|
| `heater_s_mod` | yes | 81 / 0 | 7e-11 | 0.967 | 1.776 | 81 / 0 / 0 | 0.84 | 15 % |
| `cascade_8_compact` | yes | 81 / 0 | 1e-10 | 0.422 | 0.377 | 81 / 0 / 0 | 0.34 | 7 % |
| `cascade_8_diagonal` | yes | 81 / 0 | 2e-10 | 0.888 | 1.185 | 81 / 0 / 0 | 0.33 | 7 % |
| `cascade_8_folded` | yes | 81 / 0 | 7e-11 | 0.994 | 1.749 | 81 / 0 / 0 | 0.86 | 15 % |
| `cascade_8_folded_compact` | yes | 81 / 0 | 2e-10 | 0.994 | 1.749 | 81 / 0 / 0 | 0.73 | 13 % |
| `cascade_12_compact` | yes | 129 / 0 | 8e-11 | 0.981 | 1.018 | 129 / 0 / 0 | 0.64 | 6 % |
| `cascade_12_diagonal` | yes | 129 / 0 | 9e-11 | 0.986 | 1.154 | 129 / 0 / 0 | 0.80 | 6 % |
| `cascade_12_folded` | yes | 129 / 0 | 1e-9 | 0.994 | 1.731 | 129 / 0 / 0 | 2.02 | 15 % |
| `cascade_12_folded_compact` | yes | 129 / 0 | 1e-9 | 0.994 | 1.731 | 129 / 0 / 0 | 2.03 | 16 % |
| `cascade_16_compact` | yes | 177 / 0 | 2e-10 | 0.912 | 1.919 | 177 / 0 / 0 | 1.07 | 6 % |
| `cascade_16_diagonal` | yes | 177 / 0 | 6e-10 | 0.986 | 1.231 | 177 / 0 / 0 | 1.23 | 5 % |
| `cascade_16_folded` | yes | 177 / 0 | 3e-9 | 0.994 | 1.320 | 177 / 0 / 0 | 3.62 | 14 % |
| `cascade_16_folded_compact` | yes | 177 / 0 | 3e-9 | 0.994 | 1.320 | 177 / 0 / 0 | 3.55 | 15 % |

Every check passes. Of the time, on `cascade_16_folded` (three runs, 3.6
to 3.7 s): reading and merging the file 1.5 s, the drawings 2.0 s, the
lengths by path 0.06 s, the spreads under 0.001 s. The 1.0 s of 3.1 was
a probe without paths and without the drawings.

Written with `--centerline-paths false` and measured from the sides
(the fallback `verify.lengths_from_polygon_sides`; each net within 5 nm +
5 ppm of its record, the spreads reported and not judged):
`cascade_8_compact` largest length difference 2.9 nm, group spread
2.0 nm, outputs 2.5 nm; `heater_s_mod` 12.8 nm, 5.5 nm, 6.0 nm;
`cascade_12_diagonal` 3.3 nm, 6.5 nm, 5.0 nm; `cascade_16_compact`
6.9 nm, 6.0 nm, 4.5 nm; `cascade_16_folded` 41.8 nm, 22.5 nm, 26.5 nm
(its longest net allows 98 nm). The other eight were not run this way.

**Slice 3, the measured spread in the gate, as built** (2026-12-15;
`plm_baseline.sh all`, one run per circuit, compared with the file as
it was before it was written again: the only differences are the four
quantities it did not hold):

| circuit | `gds_length_errors` | `measure` | `measured_group_spread_um` | `measured_output_spread_um` | `plm_measured_spread_um` of the SUMMARY line |
|---|---|---|---|---|---|
| `heater_s_mod` | 0 | path | 0.000967 | 0.001776 | 0.001776 |
| `cascade_8_compact` | 0 | path | 0.000422 | 0.000377 | 0.000422 |
| `cascade_8_diagonal` | 0 | path | 0.000888 | 0.001185 | 0.001185 |
| `cascade_8_folded` | 0 | path | 0.000994 | 0.001749 | 0.001749 |
| `cascade_8_folded_compact` | 0 | path | 0.000994 | 0.001749 | 0.001749 |
| `cascade_12_compact` | 0 | path | 0.000981 | 0.001018 | 0.001018 |
| `cascade_12_diagonal` | 0 | path | 0.000986 | 0.001154 | 0.001154 |
| `cascade_12_folded` | 0 | path | 0.000994 | 0.001731 | 0.001731 |
| `cascade_12_folded_compact` | 0 | path | 0.000994 | 0.001731 | 0.001731 |
| `cascade_16_compact` | 0 | path | 0.000912 | 0.001919 | 0.001919 |
| `cascade_16_diagonal` | 0 | path | 0.000986 | 0.001231 | 0.001231 |
| `cascade_16_folded` | 0 | path | 0.000994 | 0.001320 | 0.001320 |
| `cascade_16_folded_compact` | 0 | path | 0.000994 | 0.001320 | 0.001320 |

The measured spreads are the booked ones of the same file
(`group_spread_um`, `output_spread_um`) to the six decimals.

**Slices 4 and 5, the cases and their table, as built** (2026-12-15;
`benchmarks/elite.py`, `scripts/results/plm_yardstick.sh`,
`plm_yardstick_table.py`, `plm_yardstick_report.py`,
`docs/reproduction/PLM_YARDSTICK.md`). The states, one run per case and
the comparison run twice more:

| case | state | what the run gives |
|---|---|---|
| `elite_opa4` | routed and not matched | one of three requirements unmet: 160 um needed, one comb adds at least 142.8 um under the height limit |
| `elite_opa9` | routed and not matched | four of eight unmet (169 to 320 um); three of eight since slice R2 of note 0011 (`net_6`, 280 um, is planned) |
| `elite_opa16` | not routed | the routing ends by an error (with matching off as well, while the second run existed) |
| `elite_odl6` | routed and not matched | two of five unmet (60 um each), two of 20 um under the smallest comb; 15 um free beside every straight |
| `elite_bba8a` | matched | 1840.0 um of meander on six nets, outputs within 0.233 nm in the file |
| `elite_bba8b` | not routed | as `elite_opa16` |
| `elite_bba14` | matched | 6720.0 um on twelve nets, outputs within 0.466 nm |
| `cascade_16_folded_compact_700` | routed and not matched; matched since slice R2 of note 0011 (re-pinned 2026-12-15) | as decision 0013: two nets, 9649.92 um each; since R2 every requirement is planned |
| `heater_s_mod_netlist_order` | routed and not matched | as 4.4b: one net, 149.92 um |

Where the build differs from sections 4 and 8, or settles what they
leave open:

- **The files.** `benchmarks/data/elite/<CASE>/path.yml` and
  `final_paths.txt` (the two names are the same in every case of ELITE,
  hence a directory per case), `LICENSE`, and the line naming the commit
  in a file `SOURCE`. The seven `final_paths.txt` are those of
  `outputs/<case>/` of ELITE's repository. The 15 files are byte
  for byte those of commit `85183b6cd63c143cd472d7677a5b074938cfab43`
  (compared with a clone on 2026-12-15); `SHA256SUMS` beside them lists
  their SHA-256, and a test holds the files to it.
- **The pin of a pin stub and of the corners.** 4.1 gives a pin as "a
  stub 0.5 um wide" and names no length: it is 5 um, half a pitch, so
  that the stub of a pin on a line of the box ends on the routable box.
  The two corner markers are squares of 0.5 um on the waveguide layer
  (1, 0), an obstacle layer: the router takes its box from the shapes on
  the obstacle layers and the ports
  (`static_obstacle_builder.resolve_routable_bbox`), so a marker on a
  layer that is no obstacle does not count for the box. That answers
  the first half of the second-to-last point of section 10. The
  obstacles are rectangles of the PDK on (1, 0) as well. The two cases
  that are not routed stay so without the obstacles and with a stub of
  1 um (one run each).
- **The delays of ODL6.** `metric.external_length_grid` is given to the
  sources in the order of their place, lowest first, which is the order
  of ELITE's `metrics.csv`; that file is not vendored. With them every
  committed path arrives at ELITE's 260 um (a test holds it).
- **The state is read from one run**, the case as it is: exit code 0
  and `ok=yes` is matched; `ok=no` with `plm_groups` and
  `plm_over_tolerance` filled is routed and not matched; `ok=no` with
  both `-` is not routed. 4.4 names three states and not how they are
  told apart. As first built (the morning of 2026-12-15) the state was
  read from two runs, the second with `--path-length-matching false`,
  because a run whose matching failed and a run whose routing failed
  printed the same SUMMARY line; since a failed matching ends as an
  `ok=no` run with its two counts (note 0011, slice R1b) the one run
  says it, and the second run was removed the same day, after fresh runs
  of the nine gave the same nine states both ways.
- **The state is not written into the module** (the table above, column
  "checked by" of slice 4). A module points to `docs/plm_yardstick.json`,
  which holds it once.
- **The pin came with slice 4**, not with slice 5, so that the cases were
  never in the tree without their states; slice 5 is the report of the
  columns that are shown.
- **What a pin of a case holds.** For every case the state, what it is
  read from (`rc`, `ok`, `plm_groups`, `plm_over_tolerance`; `null`
  where the run printed `-`) and `nets`; for a matched case also every
  quantity `plm_table.py` compares, by its comparison. A case that is
  not matched holds no other number.
- **`tests/baselines/logic_findings.json` gains 27 entries** (section 6
  says 24: it was written before the ninth case), and 21 known errors
  are named, seven cases in three configurations.
- **The table of 4.3** is `plm_yardstick_report.py`. "Bends per net" is
  read from the centre-line path of a net in the file, not from a side
  of its polygon; the two turn alike. The U-turns and the box area of
  the combs (note 0011, section 1.4) are read in the run, from the plan
  on the record of each net, by `scripts/results/run_counting_combs.py`:
  the meander report in the file cannot be counted. The loss by ELITE's
  formula is not a column. A third table says why a case is not
  matched, for whichever case is in that state: per net over the
  tolerance its need, what one comb adds at least and who holds the
  room, read from the report of the failed matching in the archive of
  the run; `PLM_YARDSTICK.md` has it as printed.
- **The check of section 7 on the 65 committed paths** is
  `tests/test_gds_lengths.py::test_the_paths_elite_committed_are_measured_to_their_known_length`.

Later, each its own work: the pieces at crossings; the other sources of
4.5; the remaining clauses of issue 55 on the view of slice 1.

## 9. Decided, taken as a default, and open

Decided by the owner on 2026-12-14, each from alternatives put as a
decision:

- **Where the check runs** (record 0015): in every run with matching
  that writes a GDS, and its result counts for `ok`. Not chosen: the
  gates and the harness only; behind a flag that is off by default.
- **How the cases come in** (record 0016): ELITE's YAML files vendored
  as they are, with the licence text; one Python builder reads them, one
  small module per case. Not chosen: converted once into generated
  modules; pins retyped by hand.
- **Standing of the cases** (record 0017): a yardstick table of their
  own with a pinned state per case and no failing gate, for the seven
  cases and for `cascade_16_folded_compact` at 700 um. Not chosen: into
  the required cells at once; routed on request with nothing pinned.
  Added on the same day: `heater_s_mod` in netlist order as a ninth
  case (4.4b).
- **How the file is made to show the match** (record 0018, question 1;
  3.1a): the centre line is rounded before it is booked and tuned, and
  written as a `PATH` per net on a layer of its own that can be
  switched off. Not chosen: the rounding before booking only, no layer,
  the file read from the polygon sides (38 nm on the longest net
  measured stay in the tolerance); nothing changed in the router and a
  tolerance of 0.1 um. The owner's sentences are in the record. Which
  layer, the name of the switch and where the group is closed on the
  grid are design of slice 1a.

Taken as a default of this note, not put to the owner: the clearance in
the cases is 3.0 um, as on every matching circuit here, so that the
seven measure the router the thirteen are routed with (ELITE's pitch of
10 um is its grid and not a rule it states; its `spacing_um` is 0.5).

## 10. Open, not measured

- What step 1 of 3.1a moves in the pinned lengths, and whether the
  closing on the grid is built in the kernel's tuning or as a pass on
  the planned centre line.

- Whether each of the seven routes and matches today, and how long a
  run takes that does not: measured in slice 4 (section 8); a run that
  does not match takes 3 to 4 s, one that does not route 7 to 13 s.
- The check on a net with crossing components; its run time on the
  paper cells. With slice 1, by hand: `heater_s_mod` (a file written
  without matching) has all 81 nets measured; a net through crossing
  components is reported as not measured (`benes_4x4_flat` 4 of 40,
  `benes_8x8_flat` 20 of 128).
- Whether a marker on a layer that is no obstacle counts for the
  routable box; how the outputs group is declared unmatched.
- The twelve probe files come from a branch commit (`eff1087`), routed
  with `--configuration tiles`, which falls back to the standard router
  on a cascade; the meander total of `cascade_8_compact` in its file
  equals the pin (7834.830 um).
- 3.1a and its two probes ran on two cascades. Not measured:
  `heater_s_mod`, the other eleven matching circuits, a net with
  crossing components, the outputs group in the closing probe.
