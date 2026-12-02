- An entry of the changelog is a file under `changelog.d/`
  (`<slug>.<section>.md`), collected into `CHANGELOG.md` by
  `scripts/changelog.py --collect`; `scripts/lint.sh` checks the form
  (`--check`). On 2026-12-02 four pull requests conflicted in
  `CHANGELOG.md` because each inserted at the top of the same section.
  `docs/standards/CODING.md` rule 7.5 and `docs/standards/CHANGES.md` say
  where an entry goes (python 1019 to 1028).
