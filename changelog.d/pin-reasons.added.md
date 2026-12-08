- `scripts/pin_reasons.py --base <commit>` names every commit of a branch
  that changes a pin file (`tests/baselines/`, the pinned JSON files under
  `docs/`) and has no paragraph starting with `Pin:` in its message; the CI
  of a pull request runs it (review finding `D4-02`).
