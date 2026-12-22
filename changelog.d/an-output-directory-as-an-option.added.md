- `--output-dir <directory>` (`OutputOptions.directory`) names the
  directory a run writes into, in place of `build` under the current
  directory (issue 42): the routed GDS, the folders of the reports
  (verification, crossings) and the debug artefacts. The default
  is `build` as before. From Python,
  `FlowOptions.from_names(directory=...)` lets two runs in one process
  keep their files apart.
