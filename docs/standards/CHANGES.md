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
3. **Change of behaviour**: what a run does differently.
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

Where the rules come from: Google's engineering practices ("Writing good CL
descriptions", "Small CLs"), GitHub's "Helping others review your changes",
the pull request template of Kubernetes (the sections, `NONE` for a section
that does not apply, notes for the reviewer), the contributing guides of
Chromium (the `Test:` line, 72 columns) and of GitLab (what and why instead
of how, no emoji in a subject).
