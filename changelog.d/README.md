# Entries of the changelog that are not collected yet

A change adds its entry of `CHANGELOG.md` here, as a file of its own:

    changelog.d/<slug>.<section>.md

`<section>` is `added`, `changed`, `fixed` or `removed`; `<slug>` is a few
words in lower case with hyphens. The file holds the entry as it would
stand in `CHANGELOG.md`: it starts with `- `, continuation lines are
indented by two spaces, and it ends with one newline.

Why: two pull requests that are open at the same time otherwise both
insert at the top of the same section of `CHANGELOG.md` and conflict.

`scripts/changelog.py --check` (part of `scripts/lint.sh`) holds the form;
`scripts/changelog.py --collect` moves the entries into `CHANGELOG.md` and
deletes the files, as a change of its own while no other pull request is
open. Until then the changelog is `CHANGELOG.md` and this folder together.
