# 0025: A map for agents is tracked; GitHub's full check stays advisory and "ready" is defined in text

Date: 2026-12-22. Status: accepted. It narrows decision 21 of 2026-11-05
([`EARLIER.md`](EARLIER.md), "The repository").

## Context

Decision 21 keeps the agent layer out of the public tree: `.agent/`,
`.claude/` and `AGENTS.md` are lines of `.gitignore`. The instruction file
for an agent was therefore an untracked `AGENTS.md` of 2026-12-02 (46
lines, a map to the documents) in one checkout. A second worktree and a
fresh clone did not have it. The review of 2026-12-02 asked which parts of
the agent layer are process and which are documentation (finding `E1-01`)
and noted that what the repository does not hold does not exist for the
next contributor (`docs/standards/LOGIC_REVIEW.md`, question E2).

Three things happened on 2026-12-22:

- A second session, working in a worktree without the file, ran a
  selection of the end-to-end tests for a pull request and missed four
  failing ones.
- GitHub's full check of pull request 256 (run 51138374932) failed at
  `scripts/check_installation.sh` after `scripts/check.sh --full` had
  passed, and stayed red for 100 minutes before it was seen. The local
  full check does not run that step.
- Of the six runs of the checks on pull requests that had completed last,
  three had failed (51138374932, 51136197333, 51134478846). `main` has no
  branch protection and no ruleset, so none of them stood against a merge.

No document said when a pull request is ready, and the instruction that
would have said it was in no worktree.

## Alternatives

For the instruction file:

- **A tracked `CLAUDE.md` at the root that is a map.** Every worktree and
  every clone has it. It narrows decision 21.
- **Keep the file outside the tree** and copy it into each worktree. Not
  chosen: the copy is a step that was forgotten on the day it was needed.
- **No instruction file; `docs/README.md` is the map.** Not chosen: that
  map answers questions about the documents; the commands and the rules a
  session must not break are spread over five documents, and an agent
  reads the instruction file first.

For GitHub's full check:

- **Advisory, and "ready" defined in text** with green checks as one of
  its parts.
- **A required status check on `main`.** Not chosen: the local full check
  with the circuits of `benchmarks/private/` is the stricter one and no
  runner has those circuits; a required check would add 34 to 45 minutes
  (the four runs of the job on 2026-12-22) before every merge, also of a
  change of text, and would still not be the check that decides.

## Decision

The repository owner chose on 2026-12-22, asked "Soll ich die `CLAUDE.md`
einchecken und den „Full check“ beratend lassen, wie empfohlen?" (shall
the `CLAUDE.md` be checked in and the "Full check" stay advisory, as
recommended?): "ja passt, mach so wie empfohlen" (yes, do it as
recommended).

1. `CLAUDE.md` at the root is tracked. It is a map: it points to the
   document that holds a rule and states none of its own. The split
   between what is tracked and what is not: a map and facts about the
   repository are documentation and are tracked; plans, logs, the
   coordination between sessions and anything that belongs to one machine
   or one person stay outside. `.agent/` and `.claude/` stay lines of
   `.gitignore`; in that part decision 21 holds as it was.
2. GitHub's "Full check" is not a required status check on `main`. When a
   pull request is ready is defined in `docs/standards/CHANGES.md`
   ("Ready"), and green checks on GitHub are one part of it.

## Consequences

- The untracked `AGENTS.md` is retired and its line leaves `.gitignore`;
  what it held is in `CLAUDE.md` and `docs/README.md`.
- `tests/test_coding_standards.py` holds `CLAUDE.md` to 40 lines and to
  paths that exist. Nothing holds it to being a map; that is a question of
  the review (`docs/standards/LOGIC_REVIEW.md`, question E1).
- A red check on GitHub does not stop a merge. What stands against merging
  over one is the text of "Ready" and the reader of the pull request.
- `scripts/check.sh --full --installation` runs the installation check
  after the full stages, so that the local full check can cover what
  GitHub's does; it is off by default because it needs the network.
- The private circuits stay a local stage. A pull request from a checkout
  without them has not run the strictest check, and its description says
  so under "Tests".
