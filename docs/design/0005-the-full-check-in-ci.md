# 0005: The full check as a job of every pull request

Status: **agreed by the repository owner on 2026-12-09**, with the
decisions written in section 4. Written from
[issue 53](https://github.com/hibenj/TUMPhotonicRouter/issues/53) and
finding `D3-01` of the review of 2026-12-02. The measurement of section 1
was made; nothing of the design is built.

## 1. Context

A pull request runs the linters, the types, the quality ratchet, the Rust
tests and the Python tests that are not end-to-end. `scripts/check.sh
--full` holds more: the end-to-end tests with the logic pin, the pinned
test counts, the nine paper cells, the two path-length cells, the
electrical suite and the private circuits. It runs on the author's machine
only; the nine paper cells also run nightly, after the merge.

On 2026-12-08 the stages of the full check were run as a job of a pull
request on a hosted runner of GitHub (`ubuntu-latest`), twice
([pull request 96](https://github.com/hibenj/TUMPhotonicRouter/pull/96)):

| Stage | Time on the hosted runner | Result |
| --- | --- | --- |
| install the package and the tools | 1 min | |
| fast stage (linters, ratchet, clippy, harness tests) | 2 min | passes |
| build of the kernel (cached) | seconds | passes |
| test baseline (Rust tests, all Python tests, the tests that are not end-to-end once more) | 16 min and 23 min in the two runs | **fails by one test** |
| the nine paper cells | 1 min | all cells match their pins |
| the two path-length cells | 9 s | both match |
| electrical suite | 4 s | passes |
| private circuits | none | the stage says "none in this checkout" and passes |

The run with every stage took 27 minutes (the first run stopped at the
failing stage after 19). The repository is public, so the minutes of a
hosted runner cost nothing.

The one failure: `tests/test_clements_benchmark_alignment.py` compares a
layout with a file of the reference router, which is looked for in a
checkout beside this repository and is not part of it. Where the file is
absent the test skips, so 1111 tests pass and the pin
(`tests/baselines/test_baseline.txt`) says 1112.

## 2. Goals and non-goals

Goals (goals 1 and 2 of `PURPOSE.md` section 4, and `D3-01`):

- The pinned numbers and the end-to-end tests are held before a merge by
  a machine that is not the author's.
- A contributor without the private circuits and without the reference
  router gets a verdict on a pull request that means the same as the
  author's full check, except for what needs those files.

Non-goals:

- The private circuits do not leave the owner's machines.
- No bound on run time in this job: a shared runner is too noisy
  (the loop times of the nine cells were 0.87 to 1.39 of the pin in one
  run).
- The 27 paper cells stay a run on the owner's server.

## 3. Design

**One more job in `.github/workflows/ci.yml`, `full-check`, for every pull
request:** install, `maturin develop --release`, `scripts/check.sh --full`.
The stage of the private circuits already passes where there are none.

**The test that needs the outside file gets a marker, and the pin counts
without it.** `tests/test_clements_benchmark_alignment.py` is marked
`needs_reference_router`; `scripts/test_baseline.sh` deselects the marker
for the pinned count, on every machine, and then runs the marked tests on
their own where the file exists. The pin is then the same number on the
author's machine and on the runner, and the one test is still run where it
can be.

**The nightly run of the nine paper cells goes**, since every pull request
runs them. A weekly run against the newest packages is a wish of the list
of open points and not part of this note.

## 4. Alternatives considered, and three choices

Decided on 2026-12-09: the outside file is copied into the repository,
with the reference router named and linked where the file lies (4.1); the
job runs on every push of a pull request (4.2); it is advisory and not
required for a merge (4.3). Section 3 is read with 4.1: the marker is not
needed, and the pinned count stays one number.

**4.1 The outside file.**

- *A marker and a pin without the marked test (proposed).*
- *A second pinned number for a checkout without the file.* Rejected: two
  numbers to move with every new test.
- *Copy the file into the repository.* Not decided here: it belongs to
  the reference router and its licence decides. If it may be copied, this
  is the simplest way and the marker is not needed. *Decided: copied, with the source named and
  linked.*

**4.2 When the job runs.**

- *On every push of a pull request (proposed).* About 20 to 27 minutes
  until the verdict, by the two test times measured; nothing to remember.
- *Only on a label, or only before the merge (a merge queue).* Fewer
  runs. Rejected for now: the minutes cost nothing, and a check that has
  to be asked for is forgotten.
- *Split the tests over two runners.* Halves the wait. Possible later; it
  needs the pinned count to be summed over the parts. *Decided: 27
  minutes is acceptable.*

**4.3 Whether the job is required for a merge.** Today nothing is
required: `main` has no protection rule. *Decided: advisory.* The choice was:
keep it advisory, or make the job a required check of `main`.

## 5. Effect on the pins

None. With the file in the repository the test runs everywhere and the
pinned count stays as it is.

## 6. Checks

- The job itself.
- `scripts/test_baseline.sh` fails when a marked test fails where the
  file exists, as today.

## 7. Slices

1. The file of the reference router in the repository, with its source
   and licence beside it; the test reads it there.
2. The job; the nightly run removed.
3. `docs/DEVELOPER_GUIDE.md`, `CONTRIBUTING.md` and section 4 of
   `docs/reviews/2026-12-02-open-points.md`: what the job holds and what
   only the author's full check holds (the private circuits).
