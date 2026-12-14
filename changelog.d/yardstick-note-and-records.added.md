- Design note 0010, a yardstick for path-length matching: lengths
  measured in the written GDS (the length part of issue 55) and nine
  cases to measure the matching on: the seven after ELITE,
  `cascade_16_folded_compact` at 700 um and `heater_s_mod` in the order
  of its netlist. Decision records 0015 (the written GDS is checked in
  every run with matching, and the result counts for `ok`), 0016
  (ELITE's files vendored as they are, read by a builder), 0017 (a
  yardstick table with a pinned state per case, no failing gate) and
  0018 (the centre line is rounded to the grid before its length is
  booked, and written into the file as a path per net). No code
  changes with them.
