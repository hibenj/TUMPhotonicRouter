# Purpose

Status: **draft of 2026-12-01, not yet adopted by the repository owner.**
Sections 1 to 3 restate what the repository already says and name the
place; section 4 is a proposal; every statement marked **Open** is
undecided. Nobody, a contributor or an agent, acts on an open statement as
if it were decided: the question goes to the owner, and the answer becomes a
decision record (section 7).

This file says what the router is for and how to judge whether a piece of
code makes sense in it. How the code is built is
[`ARCHITECTURE.md`](ARCHITECTURE.md), how it is written is
[`CODING_STANDARDS.md`](CODING_STANDARDS.md), and neither is repeated here.

## 1. What the project is for

A grid-based waveguide router for photonic integrated circuits. It takes a
placed gdsfactory schematic (instances, placements, nets between ports) and
writes a routed GDS (`README.md`). It is research code: it produced the
results of a paper, and those results must stay reproducible from this
repository (`README.md`, "Reproducing the numbers";
[`PAPER_REPRODUCTION.md`](PAPER_REPRODUCTION.md)).

The paper compares three configurations, and exactly one runs at a time:
`baseline` (crossings are discovered during the search), `contribution1`
(a crossing plan derived from the placement guides the search) and
`contribution2` (crossing tiles are placed before routing). The baseline
never receives a crossing plan (`CODING_STANDARDS.md` rule 3.7).

## 2. What a correct result is

The output contract is `ARCHITECTURE.md` section 1:

- every net is one waveguide polygon on the routing layer, built from
  straights and circular bends of one bend radius;
- two waveguides overlap only at a crossing, which is a placed crossing
  component, perpendicular, with straight run-outs on both sides;
- nothing overlaps a component or another waveguide's clearance;
- where asked for, groups of paths have equal optical length, and heater
  terminals are wired to pads on a metal layer.

The verdict on a run is `verifier_errors=0` in its SUMMARY line: the
verifier checks the realized polygons, not the router's own bookkeeping
(`ARCHITECTURE.md` section 2.14).

## 3. What the router has to route

- The 27 cells of the paper's results table, each with crossing count and
  GDS length equal to `docs/paper_table_sources.json` and zero verifier
  errors (`scripts/results/gate_short.sh` for nine of them,
  `reproduce_paper.sh` for all).
- The 13 path-length-matching benchmarks with the standard router
  (`scripts/logic_check.py --plm`). With the paper cells they are
  `REQUIRED_CELLS` in `scripts/logic_check.py`.
- The circuits of `benchmarks/private/`, which the repository does not hold
  (`scripts/private_circuits_check.py`). Whether a path of the code is
  needed is judged on these too, not on the paper cells alone
  (`CODING_STANDARDS.md` rule 3.8).

A pinned number moves only on purpose: the commit that moves it re-pins it
and gives the reason.

## 4. Goals, in the order they win a conflict (proposal)

1. **A result is correct or the run says it is not.** Zero verifier errors,
   or a reported failure. A result that looks routed and is wrong is the
   worst outcome.
2. **The required cells keep their pinned numbers.**
3. **Quality of the routing**: fewer crossings, then shorter waveguides.
4. **Run time.**
5. **Code a second person can read and change**: the coding standards.

**Open (O1):** is this the order? In particular, may a change that improves
3 or 4 move a pinned number of 2 (as the two engine decisions of 2026-11-05
did), and who decides each time?

## 5. Non-goals

Stated by the repository:

- **Placement.** The schematic arrives placed; the router does not move an
  instance.
- **A stable API or a versioned release** (`README.md`, "Status").
- **Routing off the grid**: eight headings, one bend radius, rounded up to
  whole cells.

**Open (O2):** which of these are non-goals too? Routing optical nets on
more than one layer; a general design-rule check beyond the router's own
verifier; support for a layout framework other than gdsfactory.

## 6. How to judge whether code makes sense

These are the questions to ask of a rework or of new code. Rules 1 and 2
are the owner's statement of 2026-12-01; rule 3 is
`CODING_STANDARDS.md` rule 3.8; rule 4 is rule 3.3.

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
5. **Proposed: a value carries one unit.** Micrometres and grid cells do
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

Not checked by anything yet: rule 2 (a field without writer or reader) and
rule 5 (units). A branch no run reaches is seen only by the count of named
fallbacks.

## 7. Decisions

A decision of the owner is recorded as one file under `docs/adr/` (proposed;
the directory does not exist yet): context, decision, consequences. An
accepted record is not rewritten; a later record supersedes it.

Open questions that need a record:

- **O1**, **O2**: above.
- **O3: is the final crossing repair a step or a mask?** After routing,
  `routing/verify_repair.py` rips up and reroutes nets whose realized
  crossings are illegal (`ARCHITECTURE.md` section 2.11); no paper cell
  reaches it. Either it is a wanted repair step and gets a test, or the
  kernel is meant to guarantee legal crossings (`ARCHITECTURE.md` invariant
  10.7) and an illegal one after routing is a kernel bug the run reports.
- **O4: are the statistics a run reports an interface?** Keys of the
  search statistics and of the batch timings that no code ever writes are
  always 0. Removing them changes what a run prints and what scripts outside
  the repository may read.
