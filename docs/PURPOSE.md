# Purpose

Status: **adopted by the repository owner on 2026-12-01.** Sections 1 to 3
restate what the repository already says and name the place; sections 4 to
6 rest on the decision records of [`adr/`](adr/README.md). Where this file
and the other documents are silent, the question goes to the owner and the
answer becomes a record; nobody, a contributor or an agent, decides it
alone.

This file says what the router is for and how to judge whether a piece of
code makes sense in it. How the code is built is
[`ARCHITECTURE.md`](ARCHITECTURE.md), how it is written is
[`standards/CODING.md`](standards/CODING.md), and neither is repeated here.

## 1. What the project is for

A grid-based waveguide router for photonic integrated circuits. It takes a
placed gdsfactory schematic (instances, placements, nets between ports) and
writes a routed GDS (`README.md`). It is research code: it produced the
results of a paper, and those results must stay reproducible from this
repository (`README.md`, "Reproducing the numbers";
[`reproduction/PAPER.md`](reproduction/PAPER.md)).

The router handles the crossings of waveguides in one of three ways, and
exactly one runs at a time: `discover` (crossings are discovered during the
search), `guided` (a crossing plan derived from the placement guides the
search) and `tiles` (crossing tiles are placed before routing). The
discovering router never receives a crossing plan (`standards/CODING.md`
rule 3.7). The three were compared in a paper;
[`reproduction/PAPER.md`](reproduction/PAPER.md) sets its terms beside
these names.

## 2. What a correct result is

The output contract is `ARCHITECTURE.md` section 1:

- every net is one waveguide polygon on the routing layer, built from
  straights and circular bends of one bend radius;
- two waveguides overlap only at a crossing, which is a placed crossing
  component, perpendicular, with straight run-outs on both sides;
- nothing overlaps a component or another waveguide's clearance;
- where asked for, groups of paths have equal optical length, and heater
  terminals are wired to pads on a metal layer.

The verdict on a run is `ok=yes` in its SUMMARY line, and an exit code of
0: the photonic verification counted no error, and path-length matching
and heater wiring, where asked for, are in order
(decision [0006](adr/0006-the-verdict-of-a-run.md), `ARCHITECTURE.md`
section 2.16), and the GDS the run wrote holds the circuit (decision
[0023](adr/0023-the-circuit-is-checked-in-every-written-gds.md)). `verifier_errors=0` is the photonic part of it
(`ARCHITECTURE.md` section 2.14). The path-length matching is in order
when its acceptance on the booked lengths passed and the written GDS
holds it (decision
[0015](adr/0015-the-written-gds-is-checked-in-every-matching-run.md)).

What that verdict rests on, and what it does not:

- The verifier draws the polygon of each net again from the router's record
  of that net, with the code that draws the layout, and measures on these
  polygons: overlaps between nets, with components and with crossing
  components, routes outside the chip, self-intersections. It measures
  geometry and not the router's grid bookkeeping; it does not read the
  shapes of the written GDS file.
- That a route meets its two ports is checked against the port centres in
  the router's record of the net, not against the ports of the layout. The
  missing, extra and duplicate routes are found by comparing the records
  with the netlist. The check of the written file (below) reads the
  contact from the file: a route polygon has to end at the port as the
  file has it.
- The crossing report judges the crossings the kernel recorded, with the
  kernel's data on each; it does not find crossings in the geometry. The
  check of the written file does: two nets may meet only in an instance
  the circuit does not name, each on a way of its own through it.
- Every run that writes a GDS reads that file back from disk and checks
  the circuit in it (`verify/gds_connectivity.py`, `ARCHITECTURE.md`
  section 2.14), from the circuit as the run was given it and without a
  record of the routing: every net is drawn from its one port to its
  other, through crossing components and tiles straight across; two nets
  meet only there; no route lies on a component it does not belong to;
  no route shape belongs to no net; and, in a file with centre-line
  paths, the polygons of every net are its paths widened, to under 2 nm,
  the nets through crossings included. A finding turns the verdict to
  `ok=no` with the first three named. Not covered: the distance between
  shapes that do not touch (clearance); that a crossing is perpendicular
  with straight run-outs; which two ports of a crossing component its
  shapes join inside; the heater wiring; a run that writes no GDS, which
  says so.
- The acceptance of a matched group compares lengths booked per route, before
  the layout is drawn. A run with matching that writes a GDS then reads
  that file back from disk (`verify/gds_length_check.py`, `ARCHITECTURE.md`
  section 2.14): every net is measured by its path on the centre-line
  layer (201, 0); the length of the path is the length its record books,
  to 1e-6 um; the spread of every matching group and of the matched
  outputs, walked again with the lengths of the file, is within the
  tolerance of the matching (2 nm, decision
  [0019](adr/0019-a-group-is-closed-on-the-grid-by-moving-tips-and-the-tolerance-is-2-nm.md));
  and the polygon of every net is its path widened to its width, to under
  2 nm. What does not hold turns the verdict to `ok=no` with the net or
  the group and the numbers. Not covered: a net through a crossing
  component is measured and its polygon is not compared with its path
  (counted as "not checked"); the lengths inside the components are the
  declared ones (decision
  [0012](adr/0012-the-internal-delay-is-the-physical-length.md)), not
  measured; a run that writes no GDS (`--show-klayout`, a run that ended
  by an error) is not checked and says so; a run without matching is not
  checked.
- A file written without the paths (`--centerline-paths false`) is
  measured from the sides of its polygons, the named second way
  `verify.lengths_from_polygon_sides`. The sides give a length to tens of
  nanometres: each net is held to 5 nm + 5 ppm of its booked length, and
  the spreads of the groups are reported and not judged. For such a run
  the verdict on the 2 nm of a group rests on the booked lengths alone.
- Of the numbers the gates compare, the GDS length is measured on the
  written file; the crossing count and the error counts are read from the
  router's reports.

Of the written GDS a run reads back the circuit (that every net is
connected, crossings, overlaps) and, in a matched run, the lengths, as
above. Clearance is not read from the file
([issue 55](https://github.com/hibenj/TUMPhotonicRouter/issues/55)).

## 3. What the router has to route

- The 27 cells of `docs/routed_results.json` (Benes networks and ADEPT
  meshes, each with the variants it is routed with), each with the crossing
  count and the GDS length of that file and zero verifier errors (`scripts/results/gate_short.sh` for nine of them,
  `reproduce_paper.sh` for all).
- The 13 path-length-matching benchmarks with the standard router
  (`scripts/logic_check.py --plm`). With the paper cells they are
  `REQUIRED_CELLS` in `scripts/logic_check.py`.
- The four heater benchmarks of the electrical suite, each within its
  guardrails and with metrics equal to
  `tests/baselines/electrical_suite_metrics.json`
  (`scripts/benchmark_electrical.py --suite --check --compare-baseline`).
- The circuits `benchmarks/generated.py` makes from the seeds pinned in
  `tests/baselines/generated_circuits.json`: placements and nets outside
  the families above. The router does not route all of them yet: each
  ends as pinned, in order or as a known failure with its issue
  (`scripts/generated_circuits_check.py`).
- The circuits of `benchmarks/private/`, which the repository does not hold
  (`scripts/private_circuits_check.py`). Whether a path of the code is
  needed is judged on these too, not on the paper cells alone
  (`standards/CODING.md` rule 3.8).

A pinned number moves only on purpose: the commit that moves it re-pins it
and gives the reason.

## 4. Goals, in the order they win a conflict

1. **A result is correct or the run says it is not.** Zero verifier errors,
   or a reported failure. A result that looks routed and is wrong is the
   worst outcome.
2. **The required cells keep their pinned numbers.**
3. **Quality of the routing**: fewer crossings, then shorter waveguides.
4. **Run time.** The scenario (owner, 2026-12-08): on the workstation, in
   every full check, the routing time of the nine cells of the paper gate
   together is at most 15 % above its pinned value; on the server, for a
   change of the kernel, the 27 cells are at most 10 % slower and the
   memory of the largest cell does not rise. The first half is built: the
   paper gate holds it (`scripts/results/run_time.py`), runs the cells
   again when the sum is above the limit and takes the smallest, because
   the spread from run to run, about 2 % on a quiet machine, was 16.5 %
   with a full check beside the runs. The second half is not built.
   `tests/baselines/photonic_perf_baseline.json` is read by
   `scripts/benchmark_photonic.py` only, which no check runs.
5. **Code a second person can read and change**: the coding standards.
   The scenario (owner, 2026-12-08), not yet built: a second strategy for
   the planning of the meanders is added by writing one new file and
   registering it in one place, without a change to the existing code of
   the stage, and a test does exactly that with a stand-in strategy. The
   same then holds for the order of the nets and for the crossing
   structures.

The order is decision [0001](adr/0001-order-of-goals.md). A change that
improves the router may move a pinned number of the routed results when
the verification shows that the result still works (decision
[0014](adr/0014-a-pinned-result-may-move-when-the-verification-holds.md),
which replaces the stop of decision 0001); it re-pins the number with
the reason and shows the numbers before and after. A change after which
a required cell is worse or fails is still put to the owner; that is
the reading of the record's author, marked as such there.

## 5. Non-goals

Decision [0002](adr/0002-non-goals.md):

- **Placement.** The schematic arrives placed; the router does not move an
  instance.
- **A stable API or a versioned release** (`README.md`, "Status").
- **Routing off the grid**: eight headings, one bend radius, rounded up to
  whole cells.
- **Optical routing on more than one layer.**
- **A general design-rule check** beyond the router's own verifier.
- **A layout framework other than gdsfactory.**

## 6. How to judge whether code makes sense

These are the questions to ask of a rework or of new code. Rules 1 and 2
are decision [0005](adr/0005-unused-paths-and-dead-code.md); rule 3 is
`standards/CODING.md` rule 3.8; rule 4 is rule 3.3; rule 5 follows the
Rust API guidelines (C-NEWTYPE).

1. **A path that no benchmark takes is not dead for that reason.** It stays
   when it has a role in the pipeline of `ARCHITECTURE.md` section 2, and it
   gets a test that forces it.
2. **Code that is kept is used as it is meant.** A field has a writer and a
   reader; a counter is incremented where its rule rejects; an error variant
   is constructed where its case occurs. One without is removed, or the
   missing half is the defect.
3. **A second way has a name and is counted.** A branch that silently
   returns a different quantity than the first way (other units, a coarser
   geometry) is a defect: it becomes a named fallback or an error.
4. **One implementation per concern, one representation per fact.** A
   second copy of a fact that has to be kept in step by hand is a finding.
5. **A value carries one unit.** Micrometres and grid cells do
   not share a field.

Where each kind of statement is checked:

| Statement | Checked by |
| --- | --- |
| the output contract (section 2) | the photonic verifier on the realized polygons |
| what a stage hands to the next | the logic harness (`scripts/logic_check.py`, pin `tests/baselines/logic_findings.json`) |
| what a stage does when it cannot do its work | `ARCHITECTURE.md` section 2.17: the named fallbacks and what ends the run |
| the numbers of the required cells | the paper gate and the PLM gate (`ARCHITECTURE.md` section 8.1) |
| invariants of the code | `ARCHITECTURE.md` section 10, each with its check |
| how the code is written | `scripts/check.sh`: lint and the quality ratchet |

Rule 2 is checked for the public fields of the kernel, by name
(`rust_fields_without_use` of the quality ratchet,
`standards/CODING.md` rule 5.6). Not checked by anything yet: rule 5
(units). A branch no run reaches is seen only by the count of named
fallbacks.

## 7. Decisions

A decision of the owner, which is a choice between alternatives that were
put to them (record [0011](adr/0011-a-decision-is-an-explicit-choice.md)),
is one file under [`adr/`](adr/README.md): context, decision, consequences. An accepted record is not rewritten; a later record
supersedes it. The records are listed in [`adr/README.md`](adr/README.md).
