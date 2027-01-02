- A circuit read from a GDS whose top cell draws shapes of its own (a frame,
  a strip of waveguide) is written again, and changed and saved on the local
  page: `write_circuit` puts the shapes back into the top cell and no longer
  refuses such a circuit. The page shows them as the instance
  `shapes_of_the_top_cell`, which is moved and removed and not copied. The
  texts of the top cell are not read and not written; the save says how many
  the file held.
