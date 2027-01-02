# Contributing

TUMPhotonicRouter is a Rust + Python photonic waveguide router. This page is
how to build it and check a change. The rules a change has to meet are the
standards under [`docs/standards/`](docs/standards/README.md);
[`docs/README.md`](docs/README.md) is the map of all documents.
[`docs/DEVELOPER_GUIDE.md`](docs/DEVELOPER_GUIDE.md) walks one change from
its stage to the merged pull request and is where a first change starts.
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) is the map of the code and
[`docs/CONFIGURATION.md`](docs/CONFIGURATION.md) lists every setting.

## Build

Needs a stable Rust toolchain (`rust-toolchain.toml` selects `stable`) and
Python 3.12.

```bash
python3.12 -m venv .venv
.venv/bin/pip install -e ".[dev]" pytest     # builds the Rust extension; the extra `dev` brings ruff, mypy and maturin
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
Python list of failed and errored tests equals the pinned one (empty),
neither pass count is below the pin and the fast suite stays under 60 s.
The pinned counts are lower bounds: a change that adds tests leaves the
pin alone, so two pull requests that add tests do not change the same
line; a change that removes tests re-pins it with `TEST_BASELINE_UPDATE=1
scripts/test_baseline.sh`. The pin is raised to the counts of `main` now
and then, in a commit of its own. A run that does not pass prints the lines of
the failed tests with their reasons and keeps its logs in the directory
its last line names; a run that passes removes them.

Tests sit next to what they test: Rust tests in their module (fixtures in
`search/test_support.rs`, `engine/test_support.rs`), Python unit tests in
`tests/`, full runs in `tests/e2e/` (marker `e2e`), the electrical stages in
`tests/electrical/`, synthetic layouts in `tests/fixtures/` only.

## Check

```bash
scripts/check.sh                          # the fast stage: the form, about a minute
scripts/check.sh --full                   # once per pull request: also the kernel build, the tests and the gates
scripts/check.sh --full --installation    # and the installation from a wheel, which needs the network
scripts/check_page.sh                     # the browser tests of the local page, about 40 s; needs Chrome or Chromium
git config core.hooksPath scripts/hooks   # once per clone: the fast stage runs before every commit
```

`scripts/check.sh` is the one entry to every check, and its header is the
one description of them: the stages of both runs in the order they run,
and what a run took on 2026-12-22. The fast stage is `scripts/lint.sh` and
the tests of the harness (`tests/test_coding_standards.py` holds
`docs/standards/CODING.md` to the lint configuration,
`tests/test_quality_ratchet.py` covers the ratchet); it runs no test of
the router. The full stage runs once per pull request, on its last state
([`docs/standards/CHANGES.md`](docs/standards/CHANGES.md), "Ready"); how
long it takes is in the header of `scripts/check.sh`.

`scripts/logic_check.py <benchmark>` (or `--all`) runs the logic harness:
after each stage it tests what the stage hands on against statements that
have to hold for the next stage to mean anything (docs/ARCHITECTURE.md
section 8.1), once per router configuration (`discover`, `guided`,
`tiles`). Its findings per public benchmark and configuration are
pinned in `tests/baselines/logic_findings.json` and compared in the test
baseline; a benchmark you add needs an entry (`--all --update --jobs 6`).
`--route-wide` also routes the designs from 16 x 16 on, which the pin
checks only up to the hand-off.
What the router has to route without an error is `REQUIRED_CELLS` there:
the paper's 27 cells (`--paper`) and the 13 path-length-matching benchmarks
with the standard router (`--plm`); `guided` and `tiles` are made for the
Benes and ADEPT designs.
`python -m photonic_router <benchmark> --verify-stages` runs the same checks
inside a normal run and ends it at the first stage that hands on an error.

## Working in a second worktree

A second worktree (`git worktree add`) has the tracked files only. Three
things are not tracked, and each one decides what a check measures there:

- **The environment.** `scripts/check.sh` and the other scripts call
  `.venv/bin/python` of their own checkout, so the worktree needs a
  `.venv`; a link to the one of the first checkout is enough. That
  environment holds an editable install: its file `photonic_router_rs.pth`
  names the folder `python/` of the checkout it was installed from. With
  nothing else set, every command that imports `photonic_router` in the
  worktree (pytest, the gates, a run) therefore takes the tests and the
  scripts from the worktree and the package from the first checkout, and
  reports on that. The worktree's own folders have to come first:

  ```bash
  export PYTHONPATH="$PWD/python:$PWD"     # in the root of the worktree, in every shell
  ```

  `scripts/check.sh` ends with exit code 2 and this line when the package
  it would import is not its own.
- **The kernel.** `python/photonic_router/_rust.abi3.so` is built, not
  tracked. Without it the fast stage fails at its checks of the generated
  files, and with it the commit hook. While `crates/` is the same in both
  checkouts the file of the first one can be copied. A worktree that
  changes `crates/` gets an environment of its own (Build, above):
  `maturin develop` installs into the environment it is called from, and
  that one is shared.
- **The commit hook.** `git config core.hooksPath scripts/hooks` writes
  into the configuration of the clone, which all its worktrees share; the
  path is relative, so each worktree runs its own
  `scripts/hooks/pre-commit`. Nothing sets it: no script and no step of
  the build. A clone in which the command was never run commits without
  the fast stage; `git config --get core.hooksPath` shows whether it is
  set. For a commit that stages a file under `python/photonic_router/ui/`,
  or one of the browser tests, the hook also runs `scripts/check_page.sh`, the browser tests of the
  local page: they are end-to-end tests, so the fast suite runs none of
  them, and nothing else runs the JavaScript of the page. That costs
  such a commit about 40 s. Without Chrome or Chromium the script fails
  and says so; it does not pass with its tests skipped.

## Lint

```bash
scripts/lint.sh          # check
scripts/lint.sh --fix    # apply ruff's and clippy's safe fixes
```

It runs `ruff format --check`, `ruff check`, the generated-file checks (below),
`mypy` on the whole package, the quality ratchet, `cargo fmt --all -- --check`, `cargo clippy --workspace
--all-targets -- -D warnings` and `cargo doc` with warnings as errors. CI (`.github/workflows/ci.yml`) runs the same
checks, the Rust tests and the fast Python suite for every pull request and
for every push to `main` (and to the branches of two earlier pieces of
work, `do-over/**` and `restructure/**`), and for every
pull request `scripts/check.sh --full` as a job of its own (without the
private circuits, which no runner has), followed there by
`scripts/check_installation.sh`: the wheel, installed into a fresh
environment, routes a circuit. That step needs the network; locally it is
the stage `scripts/check.sh --full --installation`. The check itself is
`scripts/check_installation.py` (standard library alone), which
`.github/workflows/wheels.yml` runs with `--wheel` against the wheel of
each platform it builds: Linux, macOS and Windows, by hand or for a tag
of a version, with the wheels as artifacts and nothing published.

The documents are built as a site by `scripts/build_site.py` (MkDocs with
the Material theme, the extra `site`; `mkdocs.yml`), with the reference of
`scripts/build_reference.py` beside them, and every link of the built site
that stays on it is followed. `.github/workflows/site.yml` does this for a
pull request that changes a document, the script or the settings of the
site. Nothing is published: no job gives the site to GitHub Pages yet
(issue 216).

The quality ratchet (`scripts/quality_ratchet.py`) counts what does not meet
the proposed rules of [`docs/standards/CODING.md`](docs/standards/CODING.md)
yet and compares the counts with `tests/baselines/quality_ratchet.json`:
13 counts, named in the table of section 8 there (the fields of the shared
session state, fallbacks nothing takes, imports upward and of private
names, untyped dictionaries, names only tests use, functions over the
complexity limit, the exceptions written at a function in both languages,
workspace-level allows, fields of the kernel without use, and two Rust
lints: `missing_docs` and `clippy::too_many_lines`). A count
that rose fails. A count that fell fails until it is pinned with
`.venv/bin/python scripts/quality_ratchet.py --update`, in the same commit.

## The two gates

A change that can move a routed result runs both; they take a few minutes
each and print one line that decides.

```bash
scripts/results/gate_short.sh    # nine paper cells -> "all reproduced cells match"
scripts/results/plm_gate.sh      # two PLM cells    -> "all PLM cells match"
```

`gate_short.sh` compares the verdict of the run (`ok` of its SUMMARY line),
crossings, GDS length and verifier errors of the
nine smallest paper cells with `docs/routed_results.json`, and holds their
count of search attempts and, on the machine of the pin, their routing
time together to 15 % above its pinned value;
`plm_gate.sh` compares the path-length-matching quantities of `heater_s_mod`
and `cascade_8_compact` with `docs/plm_baseline.json`. The full runs behind
them are `scripts/results/reproduce_paper.sh` (27 cells, about 2.5 h) and
`scripts/results/plm_baseline.sh` (13 cells); see
[`docs/reproduction/PAPER.md`](docs/reproduction/PAPER.md) and
[`docs/reproduction/PLM.md`](docs/reproduction/PLM.md). The full check also runs the electrical suite
(`.venv/bin/python scripts/benchmark_electrical.py --suite --check --compare-baseline`,
four heater benchmarks, a few seconds).

**A change that moves a pinned number re-pins it in the same commit, with the
reason.** This holds for both oracles. A commit that changes a crossing
count or a length of `docs/routed_results.json` runs the full 27-cell
reproduction and sets `since` of each cell that moved (and the bounds in
`docs/paper_crossing_bounds.json` when the placement changes). For the PLM
gate the commit re-runs `plm_baseline.sh` and re-pins `docs/plm_baseline.json`
(`plm_table.py results_plm --json docs/plm_baseline.json`). The same rule
applies to `tests/baselines/`. A commit never moves a number silently: its
message has a paragraph that starts with `Pin:` and gives the old value,
the new value and the reason. `scripts/pin_reasons.py --base origin/main`
names every commit of a branch that changes a pin file without such a
paragraph, and the CI of a pull request runs it.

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
| `docs/CONFIGURATION.md` | `.venv/bin/python scripts/generate_config_reference.py` | a configuration field or flag changes |
| `python/photonic_router/_rust.pyi` | `.venv/bin/python scripts/generate_rust_stubs.py` (after `maturin develop`) | a binding in `crates/router-py/` changes |
| `docs/paper_crossing_bounds.json` | `.venv/bin/python scripts/results/crossing_lower_bound.py --all-paper-cells --json docs/paper_crossing_bounds.json` | a paper benchmark's placement changes |
| `docs/plm_baseline.json` | `.venv/bin/python scripts/results/plm_table.py results_plm --json docs/plm_baseline.json` | a PLM number moves on purpose |
| `docs/plm_yardstick.json` | `.venv/bin/python scripts/results/plm_yardstick_table.py results_plm_yardstick --json docs/plm_yardstick.json` (after `scripts/results/plm_yardstick.sh`) | the state of a yardstick case changes, in either direction, or a number of a matched case moves on purpose |
| `tests/baselines/test_baseline.txt` | `TEST_BASELINE_UPDATE=1 scripts/test_baseline.sh` | tests are removed (the counts are lower bounds) |
| `tests/baselines/quality_ratchet.json` | `.venv/bin/python scripts/quality_ratchet.py --update` | a count of the coding standards falls |
| `tests/baselines/generated_circuits.json` | `.venv/bin/python scripts/generated_circuits_check.py --update`, then the issue of each new failure by hand | a generated circuit ends in another way, or the generator changes |
| `tests/baselines/electrical_suite_metrics.json` | `.venv/bin/python scripts/benchmark_electrical.py --suite --output tests/baselines/electrical_suite_metrics.json` | an electrical number moves on purpose |
| `benchmarks/<slice>.py`, `.toml` | `.venv/bin/python scripts/make_mesh_slice_benchmark.py` | a mesh slice is added |

Both `--check` options (`generate_config_reference.py --check`,
`generate_rust_stubs.py --check`) verify without writing.

## Style

[`docs/standards/CODING.md`](docs/standards/CODING.md) holds the normative
rules (limits, typing, documentation, how a rule is enforced) and the
measured distance of the code from them, which the quality ratchet holds.
The owner adopted it on 2026-11-22 on the condition that it stays close to
the public standards it names. What a tool checks
today:

- Python: `ruff format` and the `ruff check` rules in `pyproject.toml`. A new
  ignore carries a comment with its reason.
- Rust: `cargo fmt`, `cargo clippy -D warnings`, `cargo doc` without warnings. A crate- or workspace-level
  `allow` names the debt it stands for.
- Comments explain why, not what. Parameters that travel together become a
  dataclass or struct. One implementation per concern: before adding a
  helper, search for the one that exists.
- The files a configuration field is written in are its row of "Where
  things go" below; a binding change regenerates `_rust.pyi`.
- No algorithm reads the environment; no stage reads the command line
  (`docs/ARCHITECTURE.md` section 10).

## Commits and pull requests

One slice per commit, one self-contained change per pull request; the
message and the description follow
[`docs/standards/CHANGES.md`](docs/standards/CHANGES.md).

What stays out of every commit (`benchmarks/private/`, any foundry GDS,
the results roots) is said there, under "Commits".

## Issues and questions

An issue is opened from one of three forms (`.github/ISSUE_TEMPLATE/`):

| Form | For |
| --- | --- |
| Wrong result or failure | a run that fails, or that reports `ok=yes` for a layout that is not; with the complete command, the commit and the SUMMARY line |
| Idea | something the router could do, whose code changes are not yet known (label `idea`; `docs/standards/DESIGN_NOTES.md` section 3) |
| Question | how something works or is used; asked as an issue, so that the answer can be found again |

A confidential circuit is described in an issue and never attached.

## Where things go

| What | Where |
| --- | --- |
| A benchmark | `benchmarks/<name>.py` with `build_schematic()`, defaults in `benchmarks/<name>.toml` (`docs/ARCHITECTURE.md` section 8.2) |
| A search engine or negotiation policy | `docs/ARCHITECTURE.md` sections 4 and 5 |
| A routing phase | `python/photonic_router/routing/`, typed by a Protocol in `stages.py` |
| An electrical stage | `python/photonic_router/electrical/`, typed by a Protocol in `stages.py` |
| A configuration field | A setting of the router: `python/photonic_router/config.py`, with its smallest value in `MINIMUM` of `setting_values.py` when it has one. A field the kernel reads is also written in `crates/router-py/src/types.rs` and `crates/router-core/src/config.rs`; `tests/test_router_config_to_rust.py` holds the three defaults together. A choice of the flow: a field of one group of `FlowOptions` in `flow_options.py` and its flag in `run_arguments.py`. Then regenerate `docs/CONFIGURATION.md`. This row is the one place that names the files |
| An idea for later, whose changes are not yet known | an issue with the label `idea` (`docs/standards/DESIGN_NOTES.md` section 3) |
| An experiment and its record | `experiments/<name>/` (`experiments/README.md`) |
