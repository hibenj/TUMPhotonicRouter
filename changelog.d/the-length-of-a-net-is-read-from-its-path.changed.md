- `verify/gds_lengths.py` and the command
  `python -m photonic_router lengths <circuit> <gds file>` read the
  centre-line paths of a written GDS (layer (201, 0), decision 0018). In
  a file with paths the length of a net is the length of the path that
  has its name (the sum over its integer points; the pieces of a cut
  line are joined first), and the path has to end at the net's two
  ports; a net whose path is missing, broken, there twice or ends beside
  a port is not measured, and is not read from the polygon instead. Each
  polygon is compared with its path widened to the path's width
  (`GdsFileView.net_drawing`): equal when nothing is left of their
  difference after a shrink by 1 nm. A net through a crossing component
  is now measured (its path is whole); its drawing is not checked, since
  its polygon is cut at the crossing. A file without paths is measured
  from the polygon sides as before. The last line of the command gained
  `measure=path|sides`, `drawing_checked=`, `drawing_unequal=` and
  `shapes_of_no_net=`, and `grid_pieces=`/`grid_pieces_measured=` for a
  file routed with pre-placed crossing grids, whose nets through a grid
  are listed piece by piece. The exit code is 1 also when a drawing is
  unequal, and 0 on a circuit with crossings whose file has paths
  (`benes_4x4_flat`: it was 1). Measured on routed files of
  `heater_s_mod`, `cascade_8_compact`, `cascade_16_folded`,
  `benes_4x4_flat`, `benes_8x8_flat` and `clements_8x8`: every net by
  its path, each path length the record's length to 3e-9 um, 562 of 562
  checked drawings equal, 24 not checked (crossings). No stage of the
  flow calls the reader yet.
