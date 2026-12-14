- `--debug-svgs` writes its SVGs and no longer opens them: until now every
  written file got a browser tab (`webbrowser.open_new_tab` in
  `flow_reporting`), also after a failed run, and `--debug-svgs all` on a
  large circuit is hundreds of files of several megabytes each. The new
  flag `--open-debug-svgs` (`DebugArtifactOptions.open_debug_svgs`, default
  off) opens the obstacle, route and electrical SVGs as before. `report_and_open_debug_svgs` is
  `report_debug_svgs`.
