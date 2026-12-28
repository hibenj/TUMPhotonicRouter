- `circuits.gds_writer.write_circuit` writes a circuit as the GDS form the
  reader reads: the placed layout, a netlist and a `.toml` with the flags,
  the settings and the order of the nets (design note 0014, slice 1; issue
  42). It reads back what it wrote, writes under `[kinds]` and
  `[instances]` what the reader would otherwise derive differently (issue
  270: a delay given as `"auto"` becomes the number it resolves to) and
  refuses a circuit that does not come back as it was given. No command
  and no page calls it yet.
