- A circuit read from a GDS gets its tables for the path-length matching
  from the file: the inputs and outputs of the circuit, the input ports
  of the kinds the router knows, a delay of 0 for a coupler, and the
  internal delay of an `mmi1x2`, an `mmi2x2`, a `straight` and a
  straight heater from the settings the file holds. No table has to be
  written for `cascade_8_compact` to be matched from its GDS. What
  cannot be derived is not guessed: a run with matching on ends before
  it routes and prints the entries to add to the `.toml`, with a `?`
  for each value to fill in.
