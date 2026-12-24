- A placement file is a circuit the reader takes (decision 0026, design
  note 0012, slice 1 of 2): a `.toml` given by its path that names a
  Python circuit (`circuit = "..."`) and holds places for some of its
  instances (`[place.<instance>]`, `x`, `y` in micrometres). `route`,
  `lengths`, `connectivity`, `route_file`, `run_file` and the local page
  take it like any other circuit; the run has the name of the file and
  the flags and settings of the circuit it names. A file that is not of
  the form, an instance the circuit does not have and a placement file
  that names a GDS or another placement file are refused as a wrong
  input. `circuits.placement_file.write_placement_file` writes the form
  and never goes over a file that is no placement file. Moving and
  saving on the page is the next slice (issue 42).
