- `verify/gds_lengths.py` measures the length of every net in a written
  GDS, from the file and the nets of the circuit alone (slice 1 of design
  note 0010): the merged polygon of the route layer that ends at a net's
  two ports, and the mean of its two side lengths. The command
  `python -m photonic_router lengths <circuit> <gds file>` prints the
  lengths. Measured against the booked lengths of `cascade_8_compact`:
  all 81 nets within 5 nm + 5 ppm. A net through a crossing component
  is drawn in pieces and is reported as not measured. No stage of the
  flow calls it yet.
