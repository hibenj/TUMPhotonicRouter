- A GDS circuit with an instance without a name at a negative place is
  read (issue 228). The name the reader gives such an instance,
  `<cell>_<x>_<y>`, then holds a minus sign, which ends a word of a SPICE
  netlist: the netlist that `--describe-circuit true` prints named the
  instance so, was refused when read back (`Pin count mismatch`), and no
  netlist was printed. The printed netlist now writes a name of an
  instance or of a net that is no word in quotes (`X'<cell>_-942000_0'`),
  which the reader takes as it is; the same holds for a name you gave
  with such a character (`a-b`). A netlist line that names such an
  instance without quotes is still refused, now with the line and how to
  write it. The name itself is unchanged, so a file written before is
  read and checked as before, and no routed result moves.
