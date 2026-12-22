# For an agent working in this repository

This file is a map: each line points to the document that holds the rule. Why it is tracked:
`docs/adr/0025-a-tracked-map-for-agents-and-an-advisory-full-check.md`.

## Read first

- The path of one change, from its stage to the merged pull request: `docs/DEVELOPER_GUIDE.md`.
- What the router is for, what a correct result is, how code is judged: `docs/PURPOSE.md` sections 1, 2 and 6.
- The stages, what each hands on and what it does when it fails: `docs/ARCHITECTURE.md` sections 2, 8.1 and 2.17.
- The rules: `docs/standards/README.md`. The commands: `CONTRIBUTING.md`.
- All documents: `docs/README.md`. The owner's decisions: `docs/adr/README.md`.

## Commands

```bash
scripts/check.sh                                   # the form only; it runs no test of the router
.venv/bin/python -m pytest -q -m "not e2e" tests   # the fast suite
scripts/check.sh --full                            # once per pull request, on its last state
python3 scripts/pin_reasons.py --base origin/main  # names a commit that moves a pin without a reason
scripts/check_installation.sh                      # when what the wheel ships changes; needs the network
.venv/bin/maturin develop --release                # after a change under crates/
```

## Hard rules

- `benchmarks/private/` and foundry files enter no commit, issue, log or prompt (`docs/standards/CHANGES.md`, "Commits").
- A pin moves only in the commit that moves the number, with a `Pin:` paragraph (`docs/standards/CHANGES.md`, "Commits").
- A change of what a run does with a circuit starts from what `main` does (`docs/standards/CHANGES.md`, "Pull requests").
- A second way is a named fallback or an error (`docs/standards/CODING.md` rule 3.8, `docs/PURPOSE.md` section 6).
- A generated file is regenerated, never edited (`CONTRIBUTING.md`, "Generated files").
- No check, pin or test is changed to pass; no commit uses `--no-verify` (`docs/standards/CHANGES.md`, "Ready").
- A new way through a stage or an expected move of a pin has a design note first (`docs/standards/DESIGN_NOTES.md` section 1).

## In a second worktree, before saying ready, in an unattended run

- A second worktree measures the first checkout until `PYTHONPATH` is set: `CONTRIBUTING.md`, "Working in a second worktree".
- A pull request is ready when the eight conditions of `docs/standards/CHANGES.md`, "Ready", hold; a selection of tests is none of them.
- `BROWSER=/bin/true` before a run. Neither `--open-debug-svgs` (a browser tab per file) nor `--debug-svgs` (flags: `docs/CONFIGURATION.md`).
