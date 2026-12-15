- A run whose path-length matching fails its acceptance ends as a run that
  is not in order instead of with a traceback: exit code 1, the text of
  the failure on standard error, and a SUMMARY line with `ok=no`,
  `plm_groups` and `plm_over_tolerance`. On such a run
  `plm_over_tolerance` counts the groups the acceptance failed, the
  matched outputs among them, which `plm_groups` does not count; the
  other matching fields print `-`. No layout is written by that run; the
  text says so and names the routed GDS of an earlier run when one lies
  in its place.
- The failure message of the room report is here (design note 0011, the
  second change of slice R1). The text of a failed matching says, for
  each requirement without a plan, what the room report measured: the
  group, the need, and per way the planner tried and per net that could
  carry the length how much one comb adds to it at least, each strip by
  the two ends of its straight, and what holds it (a net by its name, a
  component or a kept-free area, the edge of the routing area, the
  height limit). The ways stand by how close they come, each with what
  its figures come to; a way in which every net reads enough says that
  the plan failed all the same, because the planner tries a fixed list
  of comb heights. Where the height limit is the bound the text says
  what was read without it and promises nothing of a higher limit:
  measured, a limit set to the height read left the run failing and
  could make a second group fail. The closing advice names what the tool
  lets a user change: the placement of the components a named net
  connects, the order of the nets, a larger chip or pitch, or
  `--path-length-declared-unmatched-groups`. The planner's own reason
  stands last.
- The report of a failed matching, with the whole room report and what
  the planner asked of each candidate (`candidate_requests`), is written
  to `build/verification/<benchmark>_failed_matching.json`. A later run
  with path-length matching removes it when it starts, and
  `scripts/results/run_and_archive.sh` archives it. The GDS meta info of
  a run that passes is what it was. An error while the failure is
  reported or its room put into words is a warning and does not take the
  place of the failure; the two second ways are named and counted
  (`plm.failure_not_reported`, `plm.failure_room_not_worded`). The
  error is `MatchingFailedError`, a `RuntimeError` as before.
- `scripts/benchmark_photonic.py --continue-on-failure` puts the first
  line of a failed benchmark's error into its table of failed
  benchmarks; the JSON and the CSV keep the whole text.
