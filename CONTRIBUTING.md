# Contributing

TUMPhotonicRouter is a Rust + Python photonic waveguide router. This page is
how to build it, check a change, and commit it.
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) is the map of the code and
[`docs/CONFIGURATION.md`](docs/CONFIGURATION.md) lists every setting.

## Build

Needs a stable Rust toolchain (`rust-toolchain.toml` selects `stable`) and
Python 3.12.

```bash
python3.12 -m venv .venv
.venv/bin/pip install -e ".[dev]" pytest     # builds the Rust extension through maturin
```

The Rust side is a Cargo workspace: `crates/router-core` is the engine (no
Python dependency), `crates/router-py` the PyO3 bindings that maturin builds
into `photonic_router._rust` (`pyproject.toml`'s `manifest-path`). Rebuild
the extension after a change under `crates/`:

```bash
.venv/bin/maturin develop --release
```

Windows without Visual Studio: [`docs/WINDOWS_RUST_TOOLCHAIN.md`](docs/WINDOWS_RUST_TOOLCHAIN.md).

## Test

```bash
cargo test --release -p router-core                  # the engine; needs no Python
PYO3_PYTHON="$PWD/.venv/bin/python" cargo test --release -p router-py   # the bindings link the Python they are built for
.venv/bin/python -m pytest -q -m "not e2e" tests     # the fast suite, under 60 s
.venv/bin/python -m pytest -q tests                  # with the end-to-end runs
scripts/test_baseline.sh                             # both suites against tests/baselines/test_baseline.txt
```

`scripts/test_baseline.sh` passes when the Rust suite has no failure, the
Python failure list equals the pinned one (empty), neither pass count has
dropped below the pin and the fast suite stays under 60 s. A change that
adds or removes tests re-pins it with `TEST_BASELINE_UPDATE=1
scripts/test_baseline.sh`.

Tests sit next to what they test: Rust tests in their module (fixtures in
`search/test_support.rs`, `engine/test_support.rs`), Python unit tests in
`tests/`, full runs in `tests/e2e/` (marker `e2e`), the electrical stages in
`tests/electrical/`, synthetic layouts in `tests/fixtures/` only.

## Check

```bash
scripts/check.sh                          # the fast stage, about ten seconds
scripts/check.sh --full                   # also the kernel build, the test baseline and the two gates
git config core.hooksPath scripts/hooks   # once per clone: the fast stage runs before every commit
```

`scripts/check.sh` is the one entry to every check. The fast stage is
`scripts/lint.sh` and the tests of the harness
(`tests/test_coding_standards.py` holds `docs/CODING_STANDARDS.md` to the
lint configuration, `tests/test_quality_ratchet.py` covers the ratchet). Run
the full stage before a slice is committed.

`scripts/logic_check.py <benchmark>` (or `--all`) runs the logic harness:
after each stage it tests what the stage hands on against statements that
have to hold for the next stage to mean anything (docs/ARCHITECTURE.md
section 8.1), once per router configuration (`baseline`, `contribution1`,
`contribution2`). Its findings per public benchmark and configuration are
pinned in `tests/baselines/logic_findings.json` and compared in the test
baseline; a benchmark you add needs an entry (`--all --update --jobs 6`).
`--route-wide` also routes the designs from 16 x 16 on, which the pin
checks only up to the hand-off.
What the router has to route without an error is `REQUIRED_CELLS` there:
the paper's 27 cells (`--paper`) and the 13 path-length-matching benchmarks
with the standard router (`--plm`); the two crossing contributions are made
for the Benes and ADEPT designs.
`python -m photonic_router <benchmark> --verify-stages` runs the same checks
inside a normal run and ends it at the first stage that hands on an error.

## Lint

```bash
scripts/lint.sh          # check
scripts/lint.sh --fix    # apply ruff's and clippy's safe fixes
```

It runs `ruff format --check`, `ruff check`, the generated-file checks (below),
`mypy` on the whole package, the quality ratchet, `cargo fmt --all -- --check` and `cargo clippy --workspace
--all-targets -- -D warnings`. CI (`.github/workflows/ci.yml`) runs the same
checks, the Rust tests and the fast Python suite on every push, and the paper
gate nightly.

The quality ratchet (`scripts/quality_ratchet.py`) counts what does not meet
the proposed rules of [`docs/CODING_STANDARDS.md`](docs/CODING_STANDARDS.md)
yet (long signatures and functions, missing docstrings, `print`, imports of private names, three clippy lints) and
compares the counts with `tests/baselines/quality_ratchet.json`. A count
that rose fails. A count that fell fails until it is pinned with
`.venv/bin/python scripts/quality_ratchet.py --update`, in the same commit.

## The two gates

A change that can move a routed result runs both; they take a few minutes
each and print one line that decides.

```bash
scripts/results/gate_short.sh    # nine paper cells -> "all reproduced cells match"
scripts/results/plm_gate.sh      # two PLM cells    -> "all PLM cells match"
```

`gate_short.sh` compares crossings, GDS length and verifier errors of the
nine smallest paper cells with `docs/paper_table_sources.json`;
`plm_gate.sh` compares the path-length-matching quantities of `heater_s_mod`
and `cascade_8_compact` with `docs/plm_baseline.json`. The full runs behind
them are `scripts/results/reproduce_paper.sh` (27 cells, about 2.5 h) and
`scripts/results/plm_baseline.sh` (13 cells); see
[`docs/PAPER_REPRODUCTION.md`](docs/PAPER_REPRODUCTION.md) and
[`docs/PLM_REPRODUCTION.md`](docs/PLM_REPRODUCTION.md). A change to the
electrical router also runs
`.venv/bin/python scripts/benchmark_electrical.py --suite --check --compare-baseline`.

**A change that moves a pinned number re-pins it in the same commit, with the
reason.** This holds for both oracles. For the paper gate the paper's table
itself does not move: a commit that changes a reproduced crossing count or
length says so in its message, runs the full 27-cell reproduction, and
records the new numbers and their provenance in
`docs/PAPER_REPRODUCTION.md` (and the bounds in
`docs/paper_crossing_bounds.json` when the placement changes). For the PLM
gate the commit re-runs `plm_baseline.sh` and re-pins `docs/plm_baseline.json`
(`plm_table.py results_plm --json docs/plm_baseline.json`). The same rule
applies to `tests/baselines/`. A commit never moves a number silently.

## Experiments

An idea that may move a routed result is built behind a switch, measured
on the nine-cell gate with the switch off (exact) and on the 27-cell table
with it on, and decided by that table. What happens then is recorded in
[`experiments/`](experiments/README.md): an adopted switch keeps its code
in the main tree and leaves its tables and the re-pin in its folder; a
switch that is not adopted leaves the main tree, its commits become
`git format-patch` files in its folder together with the measurement
scripts and the compact table records, and the gate shows the tree without
it exact. The folder's `README.md` says what the idea was, what was built,
what was measured, why it closed and how to reproduce it, so that a later
attempt starts from the record and not from scratch. Switches that stay
in the tree are the configuration fields of `docs/CONFIGURATION.md` and the
ablation variants of `scripts/results/ablation.sh`.

## Generated files

Edit the generator or its sources, never the output; CI and the tests fail
when an output differs from a fresh generation.

| file | regenerate with | when |
| --- | --- | --- |
| `docs/CONFIGURATION.md` | `.venv/bin/python scripts/generate_config_reference.py` | a configuration field, overlay variable or flag changes |
| `python/photonic_router/_rust.pyi` | `.venv/bin/python scripts/generate_rust_stubs.py` (after `maturin develop`) | a binding in `crates/router-py/` changes |
| `docs/paper_crossing_bounds.json` | `.venv/bin/python scripts/results/crossing_lower_bound.py --all-paper-cells --json docs/paper_crossing_bounds.json` | a paper benchmark's placement changes |
| `docs/plm_baseline.json` | `.venv/bin/python scripts/results/plm_table.py results_plm --json docs/plm_baseline.json` | a PLM number moves on purpose |
| `tests/baselines/test_baseline.txt` | `TEST_BASELINE_UPDATE=1 scripts/test_baseline.sh` | tests are added or removed |
| `tests/baselines/quality_ratchet.json` | `.venv/bin/python scripts/quality_ratchet.py --update` | a count of the coding standards falls |
| `tests/baselines/electrical_suite_metrics.json` | `.venv/bin/python scripts/benchmark_electrical.py --suite --output tests/baselines/electrical_suite_metrics.json` | an electrical number moves on purpose |
| `benchmarks/<slice>.py`, `.toml` | `.venv/bin/python scripts/make_mesh_slice_benchmark.py` | a mesh slice is added |

Both `--check` options (`generate_config_reference.py --check`,
`generate_rust_stubs.py --check`) verify without writing.

## Style

[`docs/CODING_STANDARDS.md`](docs/CODING_STANDARDS.md) holds the normative
rules (limits, typing, documentation, how a rule is enforced) and the
measured distance of the code from them, which the quality ratchet holds.
The owner adopted it on 2026-11-22 on the condition that it stays close to
the public standards it names. What a tool checks
today:

- Python: `ruff format` and the `ruff check` rules in `pyproject.toml`. A new
  ignore carries a comment with its reason.
- Rust: `cargo fmt`, `cargo clippy -D warnings`. A crate- or workspace-level
  `allow` names the debt it stands for.
- Comments explain why, not what. Parameters that travel together become a
  dataclass or struct. One implementation per concern: before adding a
  helper, search for the one that exists.
- A configuration field is added on both sides (`crates/router-core/src/config.rs`,
  `python/photonic_router/config.py`, with an `ENV_OVERLAY` entry when it has
  a variable) and `docs/CONFIGURATION.md` is regenerated; a binding change
  regenerates `_rust.pyi`.
- No algorithm reads the environment; no stage reads the command line
  (`docs/ARCHITECTURE.md` section 10).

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
[`.github/pull_request_template.md`](.github/pull_request_template.md) and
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

## Where things go

| What | Where |
| --- | --- |
| A benchmark | `benchmarks/<name>.py` with `build_schematic()`, defaults in `benchmarks/<name>.toml` (`docs/ARCHITECTURE.md` section 8.2) |
| A search engine or negotiation policy | `docs/ARCHITECTURE.md` sections 4 and 5 |
| A routing phase | `python/photonic_router/routing/`, typed by a Protocol in `stages.py` |
| An electrical stage | `python/photonic_router/electrical/`, typed by a Protocol in `stages.py` |
| A configuration field | both config trees, the overlay table, then regenerate `docs/CONFIGURATION.md` |
| An experiment and its record | `experiments/<name>/` (`experiments/README.md`) |
