- `verify/gds_connectivity.py` reads the circuit from a written GDS, from
  the file and the nets and instance names of the circuit alone: every
  net is walked over its route polygons from port to port, through the
  added instances (crossing components, tiles) straight across, through
  a bend from one of its two ports to the other, and from one added
  instance into the next where their ports abut, and compared with its
  paths; two nets may meet only in such an instance.
  The command `python -m photonic_router connectivity <circuit> <gds file>`
  prints the findings and ends with 0, 1 (a finding) or 2. No stage of
  the flow calls it yet.
