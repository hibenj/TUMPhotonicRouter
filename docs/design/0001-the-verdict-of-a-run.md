# 0001: The verdict of a run

Status: **implemented** (2026-12-02; agreed with the merge of the note on
the same day). The decision that there is one verdict is
[record 0006](../adr/0006-the-verdict-of-a-run.md); `ARCHITECTURE.md` 2.16
describes the result. This note is the record of why and is not kept in
step with later changes.

## 1. Context

A run reports how it went in the SUMMARY line (`flow_stats.py`), printed
in every case, and by its exit code, which is 0 unless an exception leaves
`route_benchmark` (`flow.py`). Four parts decide whether the result is in
order, and today they report in four ways:

| Part | In order when | When it is not, today |
| --- | --- | --- |
| photonic verification | no error | the run raises; `verifier_errors` holds the count (`flow_verification.py`) |
| crossing report | no error | the run raises before `verifier_errors` is set, which then prints `-` |
| path-length matching | no group over tolerance, other than the declared ones | an undeclared group raises (`routing/api.py`); a declared one is counted in `plm_over_tolerance` |
| electrical routing | every heater is wired and its own verification passes | a failed bus raises; a failed pad wire or a failed verification gives `electrical_ok=no` and the run ends with 0 (`flow_electrical.py`) |

Two more cases end with 0 and say nothing: the verification is skipped
when a run has no routed records or no realization grid (`verifier_errors`
prints `-`), and a stage that was not asked for prints `-` as well, so "not
asked for" and "did not happen" look the same.

Readers of the line: `scripts/private_circuits_check.py` (`verifier_errors`
and the exit code), `scripts/results/plm_table.py` (six fields and the exit
code), four tests. The reports under `build/verification/` are read by
`scripts/results/summarize_run.py`.

## 2. Goals and non-goals

Goals (goal 1 of `PURPOSE.md` section 4):

- One field of the SUMMARY line says whether the result is in order.
- The exit code says the same.
- A reader can still see which part failed.

Non-goals:

- What each part checks does not change here. The clauses of the output
  contract without a check (`B1-01`) and the independence of the verifier
  (`B1-02`) are their own points.
- The fields that exist keep their names and meanings.

## 3. Design

**The field.** `ok` is the second field of the line, after `benchmark`:
`yes`, `no`, never `-`. It is computed in one function from the statistics
of the run, at the place where the line is printed:

- `no` when the run ended with an exception;
- `no` when the photonic verification counted an error, or did not run
  although the run has nets;
- `no` when path-length matching was asked for and did not finish;
- `no` when electrical routing was asked for and `electrical_ok` is not
  `yes`;
- `yes` otherwise.

A declared unmatched group does not enter: such a run passed the
acceptance, and `plm_over_tolerance` shows the count (record 0006). The
crossing report and the undeclared groups need no rule of their own: they
end the run with an exception.

For this the statistics have to know what was asked for. Two fields are
added to the run's statistics, set when the options are read: path-length
matching asked for, electrical routing asked for.

**The exit code.** A run whose `ok` is `no` ends with a code other than 0.
A run that ends by an exception does so already. For the other cases
`route_benchmark` raises one new error after the SUMMARY line is printed
and after the GDS is written: the layout of a run with an unwired heater
is still worth looking at.

**Which part failed** is read from the fields that exist; none is removed.

## 4. Alternatives considered

- **`ok` with a reason** (`ok=no:electrical`). Not taken: the parts have
  their fields, and a second place for the same fact has to be kept in
  step (`PURPOSE.md` 6, rule 4).
- **Change the meaning of `verifier_errors`** to count all four. Not
  taken: the name says what it counts, the reports use the same count,
  and the pinned logs of the paper runs hold the field.
- **No exception for the exit code**, a return value instead. Not taken:
  `cli.main` returns the layout, and the callers that matter
  (`routing_flow.py`, the scripts) see the exit code of the process.

## 5. Effect on the pins

No number of a routed result moves: nothing that routes is touched.

What can move: a pinned benchmark or a private circuit whose `ok` would be
`no` today ends with another exit code after slice 3, and the gates count
a run by its exit code. Which runs these are is not known and is measured
first (slice 1). A run that turns out to be `no` is not re-pinned as
"expected to fail" without a decision.

**Measured with slice 1** (2026-12-02; 29 public benchmarks and the five
private circuits, each in its default configuration; the nine largest
benchmarks were not run, they ask for neither matching nor electrical
routing):

| `ok` | runs | exit code today |
| --- | --- | --- |
| `yes` | 30, the five private circuits among them (two with four declared unmatched groups each) | 0 |
| `no` | `heater_single` (the pinned known error) and `permutation_synthetic` in its default configuration | 1 already |
| `no` | `heater_lanes_20`, `heater_lanes_ripup` | 0 |

The last two are test cases of the electrical suite without an optical
net. Through the optical flow they do nothing: no net, no verification.
Decided by the owner on 2026-12-02: a run without a net, in which nothing
was asked for, is `yes`; the verification has to have run only when there
were nets. With that both are `yes`, and no run that ends with 0 today
changes.

The tests that hold the text of the line get the new field
(`tests/test_flow_summary_line.py`, `tests/test_private_circuits_check.py`,
two end-to-end tests), and `README.md` shows a line.

## 6. Checks

- A test per rule of section 3: a run that is made to break in that part
  has `ok=no`, and the same run unbroken has `ok=yes`.
- A test that the exit code is not 0 exactly when `ok` is `no`.
- `scripts/private_circuits_check.py` and the two gates decide by `ok`.

## 7. Slices

1. Compute `ok` and print it; the exit code stays. Run the 41 pinned
   benchmarks and the five private circuits and list every run whose `ok`
   is `no`. This list goes to the owner before anything else.
2. The readers decide by `ok`: the check of the private circuits, the two
   gates, the tests. Done 2026-12-02: the check of the private circuits
   passes a run by `ok=yes`; `summarize_run.py` puts the field into the
   metrics of an archive and `compare_paper.py` counts another value as a
   mismatch (an archive from before the field is a mismatch too, unless
   `--archives-without-verdict` is given); `plm_table.py` compares the field exactly, and
   `docs/plm_baseline.json` holds it for the 13 cells.
3. The exit code follows `ok`. Done 2026-12-02: `route_benchmark` ends
   with `RunNotInOrderError` when a run finishes without an error and is
   `ok=no`; `flow_stats.parts_not_in_order` names the parts, and
   `run_is_ok` is its negation. Five tests whose fake routing leaves out
   the verification name that part and leave it out of their verdict
   (`tests.fixtures.flows.leave_out_of_the_verdict`).
4. `PURPOSE.md` section 2, `README.md` and `ARCHITECTURE.md` 2.16 say what
   the verdict is. Done 2026-12-02.
