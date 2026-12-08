- The comments and docstrings of the package no longer speak in the words
  of plans that are not in the repository ("Milestone 3", "Slice 2", "the
  2026-10 do-over", "speed pass S4") and no longer name kernel files that
  do not exist (`src/astar.rs`, `src/py_router.rs`): 67 places in 31
  files (issue 52). `docs/CONFIGURATION.md`, which is generated from some
  of them, loses the same words in nine lines.
  The pin of the quality ratchet `untyped_dict_annotations` goes from 285 to
  284: a removed docstring sentence quoted such an annotation.
