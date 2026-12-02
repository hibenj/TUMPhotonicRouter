# 0007: The main branch follows code decisions, the paper state is frozen beside it

Date: 2026-12-02. Status: accepted.

## Context

The router produced the results of a paper (DATE 2027), and the main
branch still carries the paper's shape. A run is chosen as `baseline`,
`contribution1` or `contribution2` (`--configuration`); `docs/PURPOSE.md`
section 1 describes the project by these three; the second goal of
decision 0001 holds the numbers of the paper's table; the gate of every
change compares with `docs/paper_table_sources.json`. On 2026-12-02 the
words "contribution 1" and "contribution 2" occurred in about 65 places of
the package, 17 of the kernel and about 120 of the documents, and the
crossing modes are named after the reference router (`lidar-pure`,
`lidar-guided`).

The state that produced the paper exists apart from main: the branch
`DATE2027-results` and the tag `date2027-results`.

## Alternatives

- **Main stays the paper's artefact.** Every change is held to the
  paper's table, and the code keeps the paper's names. Not chosen: the
  paper is one use of the router; a reader of the code meets a
  comparison of three variants where the code has ways of handling
  crossings, and the router cannot change a result without touching what
  reads as the paper's numbers.
- **A separate repository for the paper.** Not chosen: the frozen branch
  and tag hold the same, with the history.

## Decision

The main branch is built on decisions about the code, not on the
division of the paper.

- What the paper presented is cited in one clear place of the
  documentation: the paper, what each of its terms is in the code, and
  where its results are reproduced.
- The state of the paper is frozen on a branch; its numbers are
  reproduced there.
- Apart from that, the names, the structure and the checks of main
  follow what the code does.

## Consequences

The following are not decided by this record and are open
(`docs/reviews/2026-12-02-open-points.md`); a change to them needs a
design note first, because it touches the command line, the benchmark
files, the scripts, the tests and the pins:

- the names that replace `baseline`, `contribution1`, `contribution2` and
  the two crossing modes, and whether the old ones stay as aliases;
- what the main branch pins once the paper's table is not its measure:
  the second goal of decision 0001 and the paper gate;
- the wording of `docs/PURPOSE.md` sections 1, 3 and 4, which describe
  the project by the paper.

Until these are decided nothing is renamed: the paper's terms on main are
consistent today, and a partial rename would not be.
