- The length a net is booked with is the length of its centre line on
  the grid of the written file (decision 0018): `with_centerline` rounds
  every point to the nearest database unit and sums the pieces
  (`records/file_grid.py`). After the meanders are planned, the groups
  are closed on these lengths (`plm/grid_closing.py`): one U-turn of a
  comb is moved by whole database units, which changes the length by an
  even number of them. A group counts as matched when its paths differ
  by at most 2 nm (was 1 nm, on lengths that were not on the grid); the
  checks of `logic_checks` use the same lengths and the same tolerance.
  All thirteen matching circuits close to at most 1.92 nm. The stored
  points of a record stay as computed: storing the grid points is refused
  by the kernel's tangent check at a port (20 of the 111 nets of
  `multiportmmi_8x8`).
