- A placement file turns and mirrors an instance (issue 42, decision
  0026): a place may hold `rotation` in degrees and `mirror` (`true` or
  `false`) beside `x` and `y`, with the meaning of the placement in the
  schematic. A place that does not say one of them leaves it as the
  circuit has it, so a file written before means what it meant. The
  local page does not turn or mirror yet; a move made there keeps what
  the loaded placement file says.
