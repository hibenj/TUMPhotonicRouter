- The three variants have names that say what happens to crossings:
  `--configuration discover | guided | tiles` and `--crossing-mode
  discover | guided`. The older values (`baseline`, `contribution1`,
  `contribution2`; `lidar-pure`, `lidar-guided`) stay accepted as aliases,
  and a run that uses one prints a line that names the new value. The
  benchmark files, `reproduce_paper.sh` with its archive directories,
  `docs/routed_results.json` and the logic pin use the new names (third
  slice of design note 0002). Inside the code the modes keep their older
  values until the fourth slice.
