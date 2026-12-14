- The `.toml` beside a GDS circuit says what the GDS does not:
  `[kinds.<kind>]` with `input_ports` and `internal_delay_um` for every
  component of a kind, `[instances.<name>]` with `node_type` and
  `internal_delay_um` for one instance. The input ports of a kind and
  an instance declared an `input`, an `output` or a `sink` point the
  nets along the light, and all of it is the circuit's tables for the
  path-length analysis. A kind, an instance or a port the GDS does not
  have, an unknown key and a value of the wrong form end the run with a
  message that names the file and what the file has.
