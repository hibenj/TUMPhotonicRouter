- A run of a GDS says in its load step what was read: instances, kinds
  and nets, the inputs and outputs of the circuit, the nets of which
  the direction is not known and how many entries path-length matching
  lacks. `--describe-circuit true` prints the whole and routes nothing:
  for each kind its input ports and internal delay and what says each
  (the `.toml`, the built-in table, the settings of its cell), the ends
  of the circuit by name, the fixed technology values and the lines to
  write for what is missing. For a GDS without a netlist it prints a
  netlist to fill in, and the error of a missing netlist names the
  switch.
