# Open points after the review of 2026-12-02

Status: **a proposal for the order of the work.** The repository owner
decides the order and which points are done; a decision on a finding
becomes a record under [`../adr/`](../adr/README.md). The findings are in
[`2026-12-02.md`](2026-12-02.md); an id like `B4-08` points there.

A point is ticked when the pull request that settles it is merged.

## 1. The code, in this order

Each line is one pull request or a short series
([`../standards/CHANGES.md`](../standards/CHANGES.md)); a change to how a
stage works gets a design note first
([`../standards/DESIGN_NOTES.md`](../standards/DESIGN_NOTES.md)).

**What the verdict of a run covers** (summary point 1)

- [x] The verification sees the meanders (`B4-08`).
- [x] A split of the final meander pass: the chunks did overwrite each
      other (a test shows it); such an edge is now refused (`B6-14`).
- [ ] Draw several meanders on one net, so that a split of the final pass
      can be used; needs a design note (`B6-14`, `B8-08`).
      Overtaken 2026-12-15 in its reason: the final pass and its split
      are removed (design note
      [`0011`](../design/0011-the-rework-of-the-path-length-matching.md),
      slice R3). Several meanders on one net stay open as slice R4 of
      that note.
- [x] Decide what the verdict of a run is: one field
      ([record 0006](../adr/0006-the-verdict-of-a-run.md)).
- [x] Build it, in the four slices of the design note
      [`0001`](../design/0001-the-verdict-of-a-run.md) (`B1-03`, `A1-01`,
      `B6-16`).
- [ ] The clauses of the output contract without a check: a check each, or
      the clause marked as held by construction (`B1-01`).
- [x] Say in `PURPOSE.md` what the verifier measures and what it takes
      from the router (`B1-02`, `B5-04`, `D2-01`): section 2. The check
      that reads the written GDS is issue 55.

**Checks that can pass when they should not** (summary point 2)

- [x] The gates name their cells and stop when the runner fails (`D1-01`).
      Pull request 22.
- [x] The twelve invariants as tests; the environment variable of the
      search moves into the configuration (`C2-01`, `B2-09`).
      Pull request 23: each invariant names what checks it; five are
      decided by a search of the sources
      (`tests/test_architecture_invariants.py`), the others by tests of
      their own.
- [x] Test counts compared with "equal"; the logic pin shows its
      difference on `--update`; a changed pin needs its reason (`D4-01`,
      `D4-02`).
      Pull request 22 did the first two. `scripts/pin_reasons.py`, run by
      the CI of a pull request, names a commit that changes a pin file
      without a `Pin:` paragraph in its message.
      Changed on 2026-12-14 (pull request 158): the counts are compared
      with "at least". Compared with "equal", every pull request that
      added a test changed the same line of the pin, and three stacked
      ones re-pinned it eleven times in one day. A lower count fails as
      before.
- [ ] The measures of the ratchet that can be lowered without improving
      the code, first the untyped dictionaries (`C2-02`, `C2-05`).
      Pull request 24 counts `Mapping` annotations too (`C2-02`); pull
      request 29 plants a violation for four more measures, and a test
      now plants one each for `rust_missing_docs` and
      `rust_too_many_lines` in a crate of its own (2026-12-08). Open:
      the measures that can be lowered without improving the code, beyond
      the untyped dictionaries.

**Where reasons live** (summary point 3; touches decision 21)

- [ ] Decide what of the agent layer is documentation, and move that in:
      the reasons the code cites, the fingerprint check (`B3-02`, `E2-01`,
      `E2-02`, `E1-01`).
      Done of `B3-02` (2026-12-08, pull requests 83 to 85 and 87 to 89):
      under `crates/`, `python/`, `tests/`, `scripts/` and `benchmarks/`
      no comment cites a file under `.agent/`, and the comments that
      spoke in the words of a plan ("Milestone 3", "Slice 2") give their
      reason in their own words. Where a comment only pointed to a plan,
      the reason was taken from it. Open: the comments of `Cargo.toml`,
      `rustfmt.toml` and `pyproject.toml`, which still cite plans; the
      folder `experiments/`, whose patches are kept as they were made;
      plan words in strings the program prints; the reasons that were in
      no comment; and the fingerprint check (`E2-01`).
- [ ] The decisions in force as records (`E5-01`).
      A list of the earlier decisions the code cites, with their state,
      is [`../adr/EARLIER.md`](../adr/EARLIER.md) (2026-12-07). Open: the list is not a set of
      records. On 2026-12-08 the owner withdrew decision 13 and confirmed
      the one cited decision that was not theirs.
      [Record 0008](../adr/0008-the-meander-fallback-nothing-took.md)
      holds the removal of the meander fallback that nothing took.
- [x] The weights of the cost function: value, unit and what is known, in
      one place (`B3-03`, `B3-01`).
      [`../COST_WEIGHTS.md`](../COST_WEIGHTS.md) (2026-12-08). For most
      values the answer is "no derivation recorded"; an experiment per
      weight is a decision of its own.
- [ ] Why the electrical router is a router of its own (`B3-04`).

**Code that does nothing** (summary point 4)

- [ ] The obstacle mode that loses the clearance: fix or remove (`B6-05`).
      Measured again in the flow on 2026-12-02, and the finding is not as
      written. `B6-05` built the map with a bare configuration, where the
      rasterized mode has no rectangle and the hand-off sends the cells
      before the clearance. In a run the map of that mode has rectangles
      too (the bounding boxes of the polygons, widened by the clearance),
      so the hand-off sends those and not the rasterized cells:
      `benes_4x4_flat` with `--waveguide-clearance-um 4` has 1,260
      rectangles and 39,676 blocked cells, 3,148 of them outside every
      rectangle. With the default settings `benes_4x4_flat` and
      `cascade_8_compact` have the same SUMMARY line in both modes; with
      the 4 um clearance `benes_4x4_flat` routes in the rasterized mode
      (no verifier error) and finds no route for one net in the default
      mode. What the mode is meant to hand the kernel is not written
      anywhere; that comes first, as a question to the owner, before a
      fix or a removal.
- [x] The setting `--foreign-port-keepout-cells` (`B4-04`).
      Removed on 2026-12-07 with the keep-out it switched, by decision of
      the owner. Measured before: the value only switched the keep-out on
      or off; the benchmark files of the paper cells set it to 0, the
      path-length benchmarks and the private circuits ran with it on; nine
      paper cells, two path-length cells and five private circuits gave
      the same result with it on and off. After the removal all thirteen
      path-length benchmarks match `docs/plm_baseline.json`.
- [x] The unreachable branches of the final repair (`B4-10`).
      Pull request 25.
- [ ] The smaller ones: `B4-01`, `B4-05`, `B4-12`, `B4-14`, `B6-02`,
      `B6-03`, the fields without a reader (`B5-01` to `B5-03`, `B4-03`).
      Done: `B4-01` (the pitch check of the tile array is removed; the
      evaluator of the structure holds the bound); `B6-03` (the switch
      that made a band without a structure an error is removed: nothing
      could set it). `B6-02` stays as it is: the stage's refusal of a
      design outside the band model is its precondition and a test holds
      it; the flow asks the same question before and takes
      `flow.standard_router`, and `ARCHITECTURE.md` 2.3 says which of the
      two a run reaches.
      Done too: `B4-05` (the lateral windows of dense ports and their
      margin of 0 are removed; the owner groups decide alone, as they did
      in every run).
      Of `B5-02`: the field `error` of the plan record, which lost its
      writer with `B6-04`, is removed.
      Done: `B4-14` (five methods of the binding took a clearance radius
      and discarded it; the parameter is removed, and with it the field
      `EndpointClearance.radius_cells`, which only carried the value
      there).
      Of `B6-15`: the fallback `plm.meander_split` is counted where a
      plan of its result is taken, not before the status of the result is
      read and not for a split that is then refused.
      Of `B4-12`: the function that checks the two end directions is
      named for that and lost its unused length; the unreachable branch
      of the realization is removed, and with it the method of the
      binding only that branch called. The realization router is gone
      too: the kernel's method is a static method, and the verifier and
      the realization call it on the class and build no router.
      Of `B4-03`: the field `backend` of the obstacle map, which no code
      read, is removed.

**Second ways** (summary point 5)

- [ ] Decide per stage which unnamed branches are steps of the algorithm
      and which are fallbacks; name the fallbacks, make errors of the rest
      (`B6-01`, `B6-04`, `B6-06` to `B6-13`, `B6-15`), and bring
      `ARCHITECTURE.md` 2.17 up to it.
      Done: `B6-01` (a placement without `x` or `y` is an error), `B6-04`
      (a guided session whose design cannot be analysed is an error),
      `B6-09` (the help of `--net-order` and `ARCHITECTURE.md` 2.8 say that
      the order needs the repair), `B6-10` (pull request 45), of `B6-06` the kernel that was
      loaded from `target/` (the installed module is the only one), of
      `B6-13` and `B6-08` the crossing component that cannot be built (an
      error in the plan and in the realization; before, the plan went on
      with a half size of 0 and the realization placed no component). Open
      of `B6-13`: the generic PDK taken when none is active, the rotation
      of 0 for a crossing without a segment, the three ways to centre a
      component.
      `B6-15`: the fallback `plm.meander_per_edge` is removed
      ([record 0008](../adr/0008-the-meander-fallback-nothing-took.md)).
      Open of `B6-15`: `plm.meander_split` is counted before the status
      of the plan is read (overtaken 2026-12-15: the key went with the
      split, design note 0011, slice R3); a commit whose rectangle is
      blocked returns without a word (still open).

**What can be exchanged** (summary point 6; needs a scenario for goal 5)

- [x] A scenario for goal 5 with a number (`A2-01`).
      `PURPOSE.md` section 4 (owner, 2026-12-08); the test it names is not
      built.
- [ ] A design note for strategies behind an interface, the meander
      planning first (`B8-01`, `B8-03`, `B8-04`, `B8-06`, `B8-08`); the two
      interfaces that exist by name only (`B8-02`, `B8-09`).

**Main without the paper's division** ([record 0007](../adr/0007-main-follows-code-decisions.md))

- [x] One place in the documentation that cites the paper: what it
      presented, what each of its terms is in the code, where its results
      are reproduced (the frozen branch `DATE2027-results`, tag
      `date2027-results`).
- [x] A design note for the rest, before anything is renamed: the names
      for the three configurations and the two crossing modes, what main
      pins instead of the paper's table (goal 2 of decision 0001, the
      paper gate), and the wording of `PURPOSE.md` sections 1, 3 and 4.
      [Design note 0002](../design/0002-names-and-pins-of-main.md),
      agreed with its merge on 2026-12-07.
- [x] The rename, in the slices of that note (pull requests 44, 46, 58,
      59 and the one of the fifth slice).

**The document and the code** (through all of the above)

- [ ] The fifteen places where `ARCHITECTURE.md` differs from the code
      (`B2-01` to `B2-15`), each with the pull request that touches its
      stage.
      Corrected in pull requests 23, 27, 30 and 38: all but `B2-10`
      and `B2-14` (a move of code, not a correction of the text). Of
      `B2-10` the two sections are corrected (the one window, the merged
      first attempt, the price of a crossing), and its comments in the
      kernel no longer cite a function or a check that does not exist
      (2026-12-08). Open: `B2-14`.

## 2. After the code: the documentation

The standards ask for more than exists (`docs/standards/CODING.md` rule
7.3: a user guide and a developer guide, "none" at the review).

- [x] **A user guide**: install, route a first circuit, read the SUMMARY
      line and the reports, the three configurations and when to use
      which, path-length matching and heater wiring from the user's side,
      what to do when a net does not route.
      [`../USER_GUIDE.md`](../USER_GUIDE.md) (2026-12-08).
- [x] **A developer guide**: the path of a change from the stage to the
      check; how to add a benchmark, a statement of the logic harness, a
      setting; where a strategy is added once the interfaces exist.
      [`../DEVELOPER_GUIDE.md`](../DEVELOPER_GUIDE.md) (2026-12-08). The
      interfaces for strategies do not exist yet; the guide says so.
- [ ] **Per stage, the "why"**: a short part in each section of
      `ARCHITECTURE.md` 2 with the reason and the alternative that was not
      taken, as the endpoint correction has it today.
- [x] **A glossary**: band, lane, runway, stub, crossing tile, probe,
      window, the three configurations by both of their names.
      [`../GLOSSARY.md`](../GLOSSARY.md) (2026-12-08). The older names of
      the configurations stay in `ARCHITECTURE.md` section 6 only; the
      glossary points there.
- [ ] **The API of the package** as a generated reference (the docstrings
      are checked for existence, rule 4.7), and `cargo doc` of the kernel.
      Since 2026-12-08 `cargo doc` of the kernel builds without a warning
      and `scripts/lint.sh` and the CI hold that. Open: the reference of
      the package, and where either is published.
- [ ] **A check that keeps it true**: relative links, paths and names that
      a sentence cites, numbers that are also pins (`E6-01`).
      `tests/test_documents_cite_what_exists.py` holds the links, their
      anchors and the files and folders a living document names;
      `tests/test_names_of_the_variants.py` holds the results table of the
      README to its pin. The same file holds every cited name with an
      underscore (a function, a setting, a field) to the words of the
      code (2026-12-08). Open: the other numbers that are also pins.
- [ ] Decide whether the documents are also published as a site (GitHub
      Pages) or stay Markdown in the repository.

## 3. After the code: how the repository looks on GitHub

State on 2026-12-02: the repository is public, has no description, no
topics and no homepage; the README has no picture and no badge; no image
is tracked.

- [ ] **Description, topics, homepage** of the repository (a setting on
      GitHub, the owner's to make).
- [ ] **A picture at the top of the README**: one routed layout, and a
      small figure of the three configurations on the same circuit.
- [x] **Badges**: CI, licence, the Python and Rust versions that are
      supported. At the top of the README (2026-12-08): the CI of `main`,
      MIT, Python 3.12 (the version CI runs) and Rust stable
      (`rust-toolchain.toml`).
- [ ] **A short README**: what it is, the picture, install, one command
      that routes, where the documents are; the list of features and the
      reproduction move behind links.
- [ ] **The paper**: the citation (`CITATION.cff` exists), a link to the
      paper once it is public, the tag of the frozen results as a release.
- [x] **Templates for issues**, and a line on how questions are asked
      (`.github/ISSUE_TEMPLATE/`, `CONTRIBUTING.md` "Issues and questions").
- [ ] **Branches**: the fifteen merged ones removed (`E4-01`); a
      protection of `main` that asks for the checks of a pull request.
- [ ] A social preview picture.

## 4. After the code: CI runs that may make sense

A pull request runs lint, types, the ratchet, the Rust tests and the unit
tests, and since 2026-12-09 `scripts/check.sh --full` as a job of its own
(`D3-01`, [design note 0005](../design/0005-the-full-check-in-ci.md)): the
end-to-end tests, the two gates and the electrical suite, in about 25
minutes. The nightly run of the nine paper cells went with it. Three rows
of the table below are done by it and removed: the two gates, the
end-to-end tests and the electrical suite.

| Run | When | About | What it would hold |
| --- | --- | --- | --- |
| the invariants and the link check, once they are tests | every pull request | seconds | `C2-01`, `E6-01` |
| the fingerprints of 30 cells and 13 plans against `main` | a pull request that says it changes no behaviour | to be measured | `E2-01` |
| the 27 paper cells and the 13 path-length cells | weekly, and by hand before a release | 2.5 h | the full table, today a run on the owner's server |
| the performance pin | weekly, on one fixed runner | to be measured | goal 4; a shared runner is too noisy for a tight bound |
| the newest packages the bounds allow | weekly | as a pull request run | a break by a dependency before a user meets it |
| `cargo audit`, `pip-audit` | weekly | minutes | known vulnerabilities of dependencies |
| test coverage as a report, not as a gate | nightly | to be measured | which code no test reaches; a first number for the second ways of point 5 |
| a build on Windows and macOS | weekly | to be measured | `docs/WINDOWS_RUST_TOOLCHAIN.md` describes a setup nothing checks |

### A reviewer based on Claude

- [x] An automatic review of every pull request by Claude, as a workflow
      with `anthropics/claude-code-action` (documentation:
      `code.claude.com/docs/en/github-actions`). For a personal account
      this is the option that is open; the managed review service and
      Claude Approvals are documented for Team and Enterprise plans only.

What it needs, and what is the owner's to do or decide:

- the Claude GitHub App installed on the repository and one secret (a
  token of the subscription, or an API key); the quick way is
  `/install-github-app` in Claude Code, which opens a pull request with
  the workflow;
- instructions for the reviewer. The action reads `CLAUDE.md` from the
  repository, and the repository holds none (decision 21, finding
  `E1-01`). Either that file comes in, or the workflow gives the prompt:
  the questions of `PURPOSE.md` 6 and the standards under
  `docs/standards/`;
- limits, because the repository is public: pull requests from forks stay
  skipped (the default), the tools the reviewer may use are listed in the
  workflow, the full output is not written to the public log;
- what it costs: usage of the subscription or API tokens per review, and
  minutes of the runners; a bound on turns in the workflow.

The reviewer comments; it does not approve or merge. It is a second
reader next to the checks, not one of them: the gates decide whether the
numbers hold.

Not possible in the CI: the private circuits, which the repository does
not hold. Their check stays a local step of the full check.

To decide with these: which runs a merge requires (a protection of
`main`), and how many minutes of the hosted runners the weekly runs may
use.
