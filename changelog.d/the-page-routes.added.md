- The local page routes the loaded circuit (issue 42, slice 5). Its
  form holds the settings of the technology and of the task, each a
  flag of the command line described from its parser
  (`photonic_router.ui.form`) and showing what a run of the loaded
  circuit takes for it, the `.toml` beside the circuit applied, and one
  text field for every other
  setting (`path=value` per line, the `--set` of the command line). A
  run is the run of the command line with those flags, in a process of
  its own (`python -m photonic_router.ui.child`) that the page can
  stop; it comes back as a `RunResult`. The page names the stages
  while the run goes on, then how it ended (in order, what is not in
  order, or the error with its class and traceback), and draws the
  routes of the written layout as centre lines with their width
  and the components the run added as boxes
  (`photonic_router.ui.routes_data`). A button opens the written GDS
  in KLayout.
