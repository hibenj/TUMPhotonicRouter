- A run with path-length matching that writes a GDS reads the file back
  from disk and checks it (decision 0015, slice 2 of design note 0010;
  `verify/gds_length_check.py`, `flow_gds_check.py`): every net is
  measured by its path, the length of the path is the length its record
  books (to 1e-6 um), the spread of every matching group and of the
  matched outputs is recomputed from the lengths of the file with the
  walk and the predicate of the acceptance (2 nm), and the polygon of
  every net is its path widened. What does not hold ends the run with
  `ok=no` and names the net or the group with the numbers; the verdict
  stays one field and the SUMMARY line is unchanged. The run logs one
  line, `gds length check: passed=... nets=... measured=... groups=...
  largest_spread_um=... measure=... gds_length_check_s=...`, and writes
  `build/verification/<benchmark>_gds_verification.json`. A group the
  benchmark declares unmatched and a net through a crossing component
  (drawing not checked) are counted and do not fail. A run that writes no
  GDS says that it was not checked.
- A file written with `--centerline-paths false` is measured from the
  polygon sides, the new named fallback
  `verify.lengths_from_polygon_sides`: each net is held to 5 nm + 5 ppm
  of its booked length, and the spreads of the groups are reported and
  not judged.
- The check takes 0.3 s on `cascade_8_compact` and 3.6 s on
  `cascade_16_folded`, 5 to 16 % of a run. Its time is the last field of
  its line, `gds_length_check_s`; `scripts/results/plm_table.py` reads it
  into its table (`t_check s`) and its JSON beside `plm_phase_s`, for
  information and not compared.
