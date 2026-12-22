- `CLAUDE.md` at the root is tracked: a map of 39 lines for an agent that
  points to the documents and states no rule of its own; the line
  `/AGENTS.md` leaves `.gitignore`. GitHub's "Full check" stays advisory,
  and `docs/standards/CHANGES.md` defines in the paragraph "Ready" when a
  pull request is ready, green checks on GitHub included (decision record
  0025, which narrows decision 21 of 2026-11-05). `scripts/check.sh`
  refuses to run, with the `PYTHONPATH` to set, when the `photonic_router`
  it would import is not the package of its own checkout, as in a second
  worktree that shares the first one's `.venv` (`CONTRIBUTING.md`,
  "Working in a second worktree"), and `--full --installation` runs
  `scripts/check_installation.sh` as a last stage. The header of
  `scripts/check.sh` is the one description of the stages; the full stage
  runs once per pull request, not before every commit. The extra `dev`
  brings `maturin`. `docs/standards/CHANGES.md` says that a pull request
  which changes the review workflow is not reviewed, and
  `docs/standards/LOGIC_REVIEW.md` says when a logic review is done.
  Eleven statements of the documents were corrected against the tree.
