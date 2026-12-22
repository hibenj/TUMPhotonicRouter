# Commits and pull requests

How a change is cut, described and handed in. The sections were moved here
unchanged from `CONTRIBUTING.md`; that file keeps the commands to build,
test and check. The other standards are listed in [`README.md`](README.md).

## Commits

One slice per commit: a change that can be reverted on its own. The message:

- an imperative subject naming the slice, e.g. `Phase 8 slice C: benchmark
  defaults as benchmarks/<name>.toml`;
- a body that says what changed and why, in prose, with the files or
  modules it touches;
- the checks it ran and their result: the gate lines (`all reproduced cells
  match`, `all PLM cells match`), the test counts, and for a behaviour change
  the numbers that moved and the re-pin;
- when the commit changes a pin file, a paragraph that starts with `Pin:`
  and gives the old value, the new value and the reason
  (`scripts/pin_reasons.py` looks for it);
- any attribution trailers last.

Keep `benchmarks/private/` and any foundry GDS out of the repository; the
extraction scripts work on files read in place. Results roots
(`results*/`) are not versioned.

## Pull requests

**Size.** A pull request is one self-contained change that addresses one
thing; a refactoring and a change of behaviour are separate pull requests.
A large one is split, or its description says why it is not (the commits
of a phase that were checked together).

**Title.** A short summary of what the change does, written as an order
("Remove the statistics the kernel never writes"), at most 72 characters,
no full stop, no emoji.

**Description.** It is a public record: it says what changes and why, and
holds enough context to be read without the links in it. It is filled from
[`.github/pull_request_template.md`](../../.github/pull_request_template.md) and
keeps its sections in this order; a section that does not apply says
`None.`:

1. **What and why**: the problem, and the approach taken.
2. **Changes**: grouped by area (documents, kernel, Python, harnesses).
3. **Change of behaviour**: what a run does differently; where a circuit
   can end differently, what `main` does with it today (the paragraph
   on such changes below).
4. **Pinned numbers**: every pin that moved, old and new value, and the
   reason.
5. **Tests**: each check, the commit it ran on and its result; then what
   the checks did not exercise.
6. **Known shortcomings**: what the change leaves undone or undecided,
   each with its place in the code or the documents.
7. **Notes for the review**: where a reader should look first.

**Wording.** Facts about the code and the checks, in full sentences. A
claim names its evidence: the check, the count, the file. Two rules of this
repository on top of the sources below: no person or role is addressed or
named ("I", "we", "the owner"), and a number says what an adjective would
("25 to 3", not "much simpler").

**A change of what a run does with a circuit.** A change that refuses
circuits it routed before, turns a warning into an error or closes cells
the search could use starts with what `main` does today, before its rule
is fixed: the benchmarks it touches and, where the checkout has them, the
circuits of `benchmarks/private/` (`scripts/private_circuits_check.py`)
are routed on `main`, and their logs are read with the verifier's
warnings, not only for `ok=yes`. The description names that baseline and
what the change is held to: which circuits `main` routes without a
warning and have to end as before, and which warnings of `main` the
change turns into something else. A case that only a private circuit
shows gets a public stand-in with the same geometry as a test, with what
`main` does as its expectation. Issue 187 is the reason: four rounds
refused a port by its distance to a neighbour before one run on `main`
showed a circuit whose placement forces that distance, routed with twelve
warnings. The template asks for the baseline, and question 3 of the
review reports a description without it as a finding.

**The changelog.** A change that alters behaviour, a pin, a check or a
rule adds its entry as a file under `changelog.d/`
([`changelog.d/README.md`](../../changelog.d/README.md)), not as lines of
`CHANGELOG.md`: two open pull requests then do not conflict.

**The review by Claude.** Every pull request from a branch of the
repository is reviewed by `.github/workflows/claude-review.yml`: nine
questions, answered in one comment whose first line is the count of open
findings. A *finding* is something the change itself causes; a *note* is
anything else and needs no answer. The author answers the findings in one
comment headed `## Author's reply to the reviews`, a table with one line
per finding: **fixed** with the commit, **deferred** with the place it is
tracked, or **declined** with the reason. The next push starts the next
round, which reads the earlier reviews and the reply, closes what is
fixed, deferred or declined, and reports only what is open or new. The
review is at its end when a round says "Nothing open."; that is one part
of "Ready" below. The review comments; it does not approve, and it is not
one of the checks.

A pull request that changes `.github/workflows/claude-review.yml` is not
reviewed: the action ends with "Action skipped due to workflow validation
error" and the job `review` is green all the same (run 51160148693 on pull
request 258: 7 seconds, no comment). A green job without a comment headed
"Review by Claude" therefore means that the review did not run. A change
to the review workflow goes into a pull request of its own, which is read
by a person or by a reviewer that does not depend on that workflow.

**Ready.** A pull request is ready when all of this holds for its last
commit:

1. `origin/main` is merged in.
2. The fast suite passes (`.venv/bin/python -m pytest -q -m "not e2e"
   tests`), and so do the end-to-end tests. When the change touches a
   flow, a writer of a file or a harness, that is the whole of
   `tests/e2e/`, not a selection of it.
3. `scripts/check.sh --full` has passed once on that state; its header
   lists the stages, the whole Python suite among them. A change of text
   only (documents, comments) does not need it: the fast stage and the
   fast suite are its checks. A checkout without `benchmarks/private/` has
   not run the last stage, and the description says so under "Tests".
4. `scripts/pin_reasons.py --base origin/main` names no commit.
5. When the change alters what the wheel ships (the package's files,
   `pyproject.toml`, the build of the kernel): `scripts/check_installation.sh`
   passes. The job of the full check on GitHub runs it for every pull
   request; the local full check runs it only as
   `scripts/check.sh --full --installation`.
6. The checks on GitHub are green (`gh pr checks <number>`). They are
   advisory, no check is required for a merge (record
   [0025](../adr/0025-a-tracked-map-for-agents-and-an-advisory-full-check.md)),
   and they are part of ready all the same.
7. The review by Claude is at "Nothing open.", or the pull request is one
   it does not review (above) and was read otherwise.
8. The description is filled from the template, and the change has its
   entry under `changelog.d/` where the paragraph above asks for one.

A condition is met by the code, not by the check: no check, pin or test
is changed so that a run passes, and no commit skips the commit hook
(`git commit --no-verify`). A pin moves with its `Pin:` paragraph
("Commits" above); a test changes when what it states is wrong, and the
message says so.

Why it is written down: on 2026-12-22 a selection of the end-to-end tests
was run for a pull request and four failing tests were not in it, and the
full check of pull request 256 on GitHub was red for 100 minutes before it
was read (run 51138374932: `scripts/check_installation.sh` failed after
`scripts/check.sh --full` had passed).

Where the rules come from: Google's engineering practices ("Writing good CL
descriptions", "Small CLs"), GitHub's "Helping others review your changes",
the pull request template of Kubernetes (the sections, `NONE` for a section
that does not apply, notes for the reviewer), the contributing guides of
Chromium (the `Test:` line, 72 columns) and of GitLab (what and why instead
of how, no emoji in a subject).
