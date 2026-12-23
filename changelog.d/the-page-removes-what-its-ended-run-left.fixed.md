- A run of the local page that is ended while it writes its layout no
  longer leaves `unfinished_routed_<name>_<process>_<random>.gds` in the
  output directory: the process of a run names the layout it will write
  before it routes (`layout_name` beside its result), and the page
  removes the unfinished files of that process once it has ended
  (`flow_reporting.unfinished_files_of`, `ui.run.Run`). Files of other
  runs are not touched. With it, tests for what was named open after the
  smallest cut of the page (issue 42): a circuit read from a GDS on the
  page, "Stop" on the page with a real run, a request that is never
  answered, the list of the 2,176 nets of `benes_64x64_flat`, findings
  when nothing can be said per net.
