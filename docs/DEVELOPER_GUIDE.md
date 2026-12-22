# Developer guide

For someone who wants to change the router. It walks the path of one
change from the idea to the merged pull request and says which document
holds each rule on the way; it holds no rule of its own. The commands are
in [`../CONTRIBUTING.md`](../CONTRIBUTING.md), the rules under
[`standards/`](standards/README.md), the words in
[`GLOSSARY.md`](GLOSSARY.md).

## 1. The path of a change

### 1.1 Find the stage

Every piece of the router belongs to a stage.
[`ARCHITECTURE.md`](ARCHITECTURE.md) section 2 lists the stages in the
order they run and names the module of each. Before changing a stage, read
three places:

| Question | Where |
| --- | --- |
| What does the stage do? | its subsection of section 2 |
| What does it promise the next stage? | section 8.1, the statements of the logic harness for that stage |
| What does it do when it cannot do its work? | section 2.17 |

### 1.2 Ask whether the change makes sense

[`PURPOSE.md`](PURPOSE.md) section 4 gives the goals in the order in which
they win a conflict, and section 6 gives the questions a piece of code is
judged by. A statement marked **Open** there is not decided; it is asked,
not assumed.

### 1.3 Decide whether a design note comes first

A note is written before a change that adds a stage, adds a way through a
stage, changes an interface between stages, is expected to move a pinned
number of the routed results, or spans more than one pull request
([`standards/DESIGN_NOTES.md`](standards/DESIGN_NOTES.md) section 1). A
change that splits, renames, removes or documents needs none.

An idea whose code changes are not known yet is an issue with the label
`idea`, not a pull request.

### 1.4 Cut it into slices

One slice per commit: a change that can be reverted on its own. One
self-contained change per pull request; a refactoring and a change of
behaviour are separate pull requests
([`standards/CHANGES.md`](standards/CHANGES.md)).

### 1.5 Write it

[`standards/CODING.md`](standards/CODING.md) holds the rules. The ones a
first change meets most often:

- A second way has a name: a branch that does something else when the
  first try fails is registered in `records/fallbacks.py` and counted
  where it is taken, or it is an error (2.4 below).
- A field has a writer and a reader. Code that is kept is used.
- A value carries one unit, micrometres or grid cells.
- No algorithm reads the environment and no stage reads the command line
  (`ARCHITECTURE.md` section 10).
- After a change under `crates/` the kernel is rebuilt
  (`.venv/bin/maturin develop --release`), and after a change of a
  binding the stub file is generated again (`CONTRIBUTING.md`, "Generated
  files").

### 1.6 Check it

```bash
scripts/check.sh          # form: format, lint, types, the quality ratchet; no test of the router
scripts/check.sh --full   # once per pull request: also the kernel build, the tests and the gates
```

The full check runs once per pull request, on its last state
(`standards/CHANGES.md`, "Ready"); the header of `scripts/check.sh` lists
its stages in order. It ends with `check: all stages passed (full).` What
its parts compare:

| Part | Compares | With |
| --- | --- | --- |
| test baseline | the number of passed tests of both suites (a lower bound), the list of failed ones, the time of the fast suite | `tests/baselines/test_baseline.txt` |
| paper gate | verdict, crossings, GDS length and verifier errors of the nine smallest paper cells | `docs/routed_results.json` |
| PLM gate | the path-length quantities of two benchmarks | `docs/plm_baseline.json` |
| electrical suite | the guardrails and the metrics of four heater benchmarks | `tests/baselines/electrical_suite_metrics.json` |
| generated circuits | how the run of each circuit made from a pinned seed ends: in order, or the exit code and the message of a known failure | `tests/baselines/generated_circuits.json` |
| quality ratchet | the counts of what does not meet the coding rules yet | `tests/baselines/quality_ratchet.json` |
| logic harness | the findings per benchmark and configuration | `tests/baselines/logic_findings.json` |
| private circuits | the end of the run of each circuit of `benchmarks/private/`, where the checkout has them | exit code 0 and `ok=yes`; nothing is pinned |

### 1.7 When a pinned number moves

A change that moves a pinned number re-pins it in the same commit and says
why in the message (`CONTRIBUTING.md`, "The two gates"). `python_passed`
and `rust_passed` are lower bounds: a change that adds tests leaves them
alone, a change that removes tests lowers them and is such a change.
The message of such a commit has a paragraph that starts with
`Pin:`, and a job of the CI looks for it (`scripts/pin_reasons.py`). A
commit that changes a reproduced crossing count or length also runs the
full reproduction of the 27 cells.

When a generated circuit ends in another way than pinned
(`scripts/generated_circuits_check.py`, `ARCHITECTURE.md` section 8.1):
`--case <kind>-<seed> --keep DIR` keeps its circuit file and output. A
pinned failure that routes now is removed with `--update`. A new failure
is a finding first: it is fixed, or it gets an issue and `--update` pins
it, with the number of the issue written into the entry by hand.

The run time of the nine cells of the paper gate and their count of search
attempts are pinned in the block `run_time` of `docs/routed_results.json`.
After a change that moves them on purpose, or on a new workstation:
`GATE_KEEP=1 scripts/results/gate_short.sh` a few times on a quiet
machine, then `.venv/bin/python scripts/results/run_time.py <kept root>
docs/routed_results.json --pin "<the reason>"` with the root of the
fastest run.

### 1.8 Hand it in

The commit message names the checks that ran and their result. The pull
request is filled from the template and keeps its sections
(`standards/CHANGES.md`). A change that a user or a developer notices gets
an entry under [`../changelog.d/`](../changelog.d/README.md).

## 2. Recipes

### 2.1 Add a benchmark

`ARCHITECTURE.md` section 8.2 has the steps. A public benchmark also needs
its entry in the pin of the logic harness
(`.venv/bin/python scripts/logic_check.py --all --update --jobs 6`;
`CONTRIBUTING.md`, "Check").

### 2.2 Add a setting

A configuration field exists on both sides: `crates/router-core/src/config.rs`
and `python/photonic_router/config.py`, with its smallest value in `MINIMUM`
(`python/photonic_router/setting_values.py`) when it has one. Then
`docs/CONFIGURATION.md` is generated again
(`.venv/bin/python scripts/generate_config_reference.py`). A flow-level
choice is a field of one group of `FlowOptions`
(`python/photonic_router/flow_options.py`) and a flag in
`python/photonic_router/run_arguments.py`. `ARCHITECTURE.md` section 6 describes
the objects and which wins over which.

A setting that nothing can set, or that no code reads, is not kept.

### 2.3 Add a statement of the logic harness

A statement says what a stage's product has to fulfil for the next stage
to mean anything. One module per stage under
`python/photonic_router/logic_checks/`.

1. Choose the module of the stage and write the statement into the list of
   its module docstring, under the name `<stage>.<name>`, as an error (the
   product contradicts itself) or a note (legal, but a later stage has to
   handle it).
2. Make the finding where the product is read:
   `Finding("<stage>.<name>", ERROR, subject, detail)`.
3. Add a test under `tests/logic/` that builds a wrong product and expects
   the statement. `tests/logic/test_every_statement_has_a_test.py` fails
   for a statement that no test names.
4. Add the statement to the list of its stage in `ARCHITECTURE.md`
   section 8.1.
5. Run `scripts/logic_check.py --all`. A statement that finds something on
   a pinned benchmark changes `tests/baselines/logic_findings.json`; an
   error found there is a defect of the router or of the statement and is
   resolved before the pin moves.

### 2.4 Add a named fallback

1. Give it a name and one sentence in `FALLBACKS`
   (`python/photonic_router/records/fallbacks.py`).
2. Call `fallbacks.take("<name>")` at the place that takes the second way.
3. Add it to the row of its stage in `ARCHITECTURE.md` section 2.17.
4. Add a test that takes it (`tests/test_fallbacks_taken.py`). A fallback
   that no benchmark and no test takes is counted by the quality ratchet.

A new way through a stage needs a design note first (1.3).

### 2.5 Add a search engine or a policy of the negotiation loop

These are the two places where an implementation sits behind an interface
today. The steps are in `ARCHITECTURE.md` section 4 ("To add an engine")
and section 5.

### 2.6 What cannot be exchanged yet

The crossing structures, the order of the nets and the planning of the
meanders are not behind an interface. The open points of the review of
2026-12-02 list a design note for it
([`reviews/2026-12-02-open-points.md`](reviews/2026-12-02-open-points.md)).
Until then a new strategy for one of them is a change of the stage itself
and starts with a design note.

## 3. What is confidential

`benchmarks/private/` and the files it is extracted from never enter the
repository. A confidential circuit is described in an issue and never
attached (`CONTRIBUTING.md`).
