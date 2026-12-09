- The fan-out mode `legacy-runway` and its aliases (`legacy`, `staggered`,
  `staggered-runway`, `runway`) are removed; `static-stubs` is the default
  of `--fanout-access-mode`, and `off` stays. The 13 path-length cells and
  the private circuits, which ran with the old default, route to the same
  numbers with `static-stubs`; all other benchmark files chose it already.
