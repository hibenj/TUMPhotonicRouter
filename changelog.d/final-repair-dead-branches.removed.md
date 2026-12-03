- The branches of the final crossing repair that no input reaches
  (`routing/verify_repair.py`): the blockers of a footprint, which were
  written as an empty list at both places that write them; the reasons
  `collinear_route_overlap` and `crossing_footprint_contains_bend`, which
  the verification does not produce; and the overlapping peer crossing,
  which nothing sets. The tactic per reason of the kernel is unchanged and
  now has a test. The unused list `RUST_CROSSING_VERDICT_REASONS`, which
  lacked two reasons of the kernel, is removed too.
