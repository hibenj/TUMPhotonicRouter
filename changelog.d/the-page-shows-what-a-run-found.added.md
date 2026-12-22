- The local page shows what a run found out about its layout (issue
  42, slice 6). The list of nets says of each net its length, measured
  in the written file as the command `lengths` measures it, and its
  crossings; the sum is the one `lengths` prints. A net through a
  pre-placed crossing grid has no length, and the sum of its pieces is
  named as a part. What the check of the written file found is said in
  its two parts: the findings about the circuit, listed and marked in
  the drawing (a ring at the place of a finding, the whole net for one
  that is not connected), and, when matching ran, what does not hold of
  the lengths and the matched groups with the counts of the run, the
  tolerance and each spread. The process of a run measures and reads
  this when its run has ended and writes it beside its result
  (`photonic_router.ui.result_data`, `ui.child.found_by`); the server
  hands it on (`GET /api/result`). A report older than the layout, a
  part of another layout and a part of another circuit are not shown,
  and the page says so.
