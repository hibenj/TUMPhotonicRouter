# 0002: The names and the pins of main, without the paper's division

Status: **implemented** (2026-12-07; agreed with the merge of the note on
the same day, carried out in five slices). `ARCHITECTURE.md` 6 and
`reproduction/PAPER.md` describe the result; this note is the record of why
and is not kept in step with later changes. The decision it carries out is
[record 0007](../adr/0007-main-follows-code-decisions.md), which left three
points open; this note proposes an answer to each.

## 1. Context

A run is chosen with `--configuration baseline | contribution1 |
contribution2` (`cli.py`, `_CONFIGURATION_FLAGS`), which expands to flags:

| Configuration | Flags | What the code does |
| --- | --- | --- |
| `baseline` | `--crossing-mode lidar-pure` | crossings are discovered by the search |
| `contribution1` | `--crossing-mode lidar-guided` | a crossing plan from the placement guides the search |
| `contribution2` | `--preplaced-crossing-grids true --verbose-routes` | crossing tiles are placed before routing |

The names say where a variant stood in the paper, not what it does, and
the two crossing modes are named after the reference router. On 2026-12-07
the words occur in these numbers of lines (package / kernel / tests /
scripts and benchmark files / documents): "contribution 1" 27 / 16 / 59 /
23 / 56; "contribution 2" 38 / 1 / 68 / 59 / 74; `lidar-pure` 29 / 51 / 58 /
76 / 39; `lidar-guided` 22 / 2 / 22 / 7 / 10. "baseline" also names the
pins (`plm_baseline.json`, `test_baseline.txt`), so its count says little.

The gate of every change compares nine cells with
`docs/paper_table_sources.json`. That file holds the paper's numbers and,
for seven cells whose result changed on purpose after the paper, a `current`
block that the comparison uses instead. So main is already pinned to its
own numbers, in a file that reads as the paper's.

`docs/PURPOSE.md` sections 1 and 3 describe the project by the paper's
three configurations and its table.

## 2. Goals and non-goals

Goals (goal 5 of `PURPOSE.md` section 4; goal 2 stays as it is):

- A name on main says what the code does.
- The numbers main is held to are in a file of main's own; the paper's
  numbers are cited in one place.
- No routed result changes.

Non-goals:

- The archives under `results/` and the frozen branch `DATE2027-results`
  keep the paper's names: they are the paper's data.
- The two crossing modes and the tile option are not merged into one
  option. That would change the command line more than a rename.
- The pins named "baseline" (`plm_baseline.json`, `test_baseline.txt`)
  keep their names: there the word means "the pinned state", not a variant.

## 3. Design

**Names.** Each variant is named by what happens to crossings:

| Today | Proposed | |
| --- | --- | --- |
| `--configuration baseline` | `discover` | crossings are discovered during the search |
| `--configuration contribution1` | `guided` | the crossing plan guides the search |
| `--configuration contribution2` | `tiles` | crossing tiles are placed first |
| `--crossing-mode lidar-pure` | `discover` | |
| `--crossing-mode lidar-guided` | `guided` | |

In prose: "the discovering router", "the guided router", "the tile
router". The old values stay accepted on the command line and in the
benchmark files as aliases, mapped in one place (`cli.py` for the
configuration, `crossings/crossing_modes.py` for the mode); a run that
uses one logs one line that names the new value. Inside the code only the
new names exist. The aliases are removed by a later decision of the owner.

**The pins of main.** A new file `docs/routed_results.json` holds, for
each of the 27 cells, the numbers main is held to: crossings, GDS length,
verifier errors. It starts as what `compare_paper.py` compares with today
(the `current` block where a cell has one, the paper's number otherwise),
so no number moves. `compare_paper.py` becomes `compare_results.py` and
reads that file and no longer the `current` blocks, so that a number is
in one file; `gate_short.sh` and `reproduce_paper.sh` keep their cells. `docs/paper_table_sources.json` stays, unchanged from then on, as
the paper's numbers; nothing on main is compared with it. Goal 2 of
decision 0001 keeps its wording ("the required cells keep their pinned
numbers"); only the file it points to changes.

**The one place that cites the paper.** `docs/reproduction/PAPER.md` gets
a first section: what the paper presented, the table above read from
right to left (each term of the paper and what it is in the code), and
where its numbers are reproduced (the branch and the tag). Every other
document and comment uses the names of the code.

**`PURPOSE.md`.** Section 1 describes the router by its three ways of
handling crossings, with the new names, and says in one sentence that
they were compared in a paper, with a link to the place above. Section 3
names `docs/routed_results.json` as the source of the 27 cells. Section 4
is unchanged: its second goal speaks of "the required cells" and "their
pinned numbers" and names neither the paper nor a file. The rule that the discovering router never receives a
crossing plan (`standards/CODING.md` rule 3.7) keeps its meaning under the
new name.

## 4. Alternatives considered

- **Keep the paper's names and add a glossary.** Not taken: a reader
  still meets a comparison of three variants in every file, which record
  0007 decided against.
- **Rename without aliases.** Not taken: the benchmark files of
  `benchmarks/private/` and the owner's own command lines use the old
  values; an alias costs one mapping and one log line.
- **Other names** (`search` / `planned` / `preplaced`; `A` / `B` / `C`).
  `planned` fits both the guided and the tile router; letters say nothing.
  `discover`, `guided`, `tiles` each name the one thing that differs.
- **Keep `paper_table_sources.json` as the pin of main.** Not taken: seven
  of its cells already carry a second number, and every further change of
  a result on purpose would edit a file that reads as the paper's.

## 5. Effect on the pins

None may move. Shown by: the gate and the 27-cell reproduction compare
equal against `docs/routed_results.json` before and after each slice;
`tests/baselines/logic_findings.json` is keyed by benchmark and
configuration, so slice 3 re-keys it and its counts stay equal; the test
counts change only by the tests of the aliases, re-pinned with the reason.

## 6. Checks

- A test that each old value maps to its new one and logs the line.
- A test of the sources (beside `tests/test_architecture_invariants.py`)
  that the words "contribution 1", "contribution 2", `lidar-pure` and
  `lidar-guided` occur on main only in the alias mappings, in
  `docs/reproduction/PAPER.md`, in `docs/paper_table_sources.json`, in
  `docs/history/`, in the decision records and in the changelog.
- A test that `docs/routed_results.json` names exactly the 27 cells.

## 7. Slices

1. `docs/reproduction/PAPER.md`: the place that cites the paper.
2. `docs/routed_results.json`, `compare_results.py`, the two gates read
   it. No name of a variant changes yet.
3. The new values with the old ones as aliases: command line, benchmark
   files, scripts, the key of the logic pin.
4. The rename inside the package, the kernel, the tests and the comments.
5. `PURPOSE.md` sections 1 and 3, `ARCHITECTURE.md`, `README.md`,
   `CONTRIBUTING.md`; the test of the sources from section 6.
