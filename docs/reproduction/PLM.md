# Path-length matching: baseline and reproduction gate (phase 6 slice 0)

Phase 6 of the do-over touches path-length matching (PLM). Before any of it
is changed, this baseline pins what the PLM flow produces today on the
benchmarks that exercise it, the way the 27-cell paper reproduction
(`docs/reproduction/PAPER.md`) pins the crossing engine. Nothing in the
production code changed for this slice.

## What the baseline contains

Thirteen benchmarks, one run each, config label `plm`: `heater_s_mod` and
the twelve cascades `cascade_{8,12,16}_{compact,diagonal,folded,folded_compact}`.
Each is routed with its own `[flags]` table in `benchmarks/<bench>.toml` (the cascades carry
`heater_s_mod.toml`'s block), which `routing_flow.py <bench>` applies by itself:
`--allow-45-degree-turns false --bend-radius-um 10 --path-length-matching
true --path-length-match-outputs true --include-heater-obstacles true
--electrical-routing true --waveguide-clearance-um 3.0 --crossings false`.

Path-length matching with the crossing-aware search on is not a supported
combination (owner decision 10, 2026-11-05): every stable configuration runs
`--crossings false`, the flow prints a warning when both are requested, and no
PLM cell is pinned with crossings on.

`docs/plm_baseline.json` holds, per benchmark, the quantities the gate pins:

| quantity | source | compared |
|---|---|---|
| `rc` | run.txt | exact |
| `ok` | the flow's `SUMMARY` line, the verdict of the run (decision 0006) | exact |
| `photonic_error_count` | the photonic verification JSON (metrics.json) | exact |
| `electrical_error_count` | `electrical_routing.verification_error_count` in the GDS meta info | exact |
| `nets` | routed record count of the photonic verifier | exact |
| `gds_length_um` | total waveguide length on the routed GDS, WG layer area / 0.5 um (`summarize_run.py`; the meanders are part of the strips) | 0.01 um |
| `meander_inserted_um` | `meander_insertion_report.total_inserted_extra_length_um` (GDS meta info; the SUMMARY line prints it to 0.1 um) | 0.01 um |
| `plm_groups`, `plm_over_tolerance` | the flow's `SUMMARY` line | exact |
| `group_spread_um` | max over the matching groups of `realized_arrival_spread_um` (max minus min realized arrival of the group's incoming edges, `path_length_analysis.matching_group_diagnostics`) | 0.01 um |
| `output_spread_um` | the same for the output-coupler group (`output_matching_diagnostics`) | 0.01 um |
| `gds_length_errors` | the flow's `SUMMARY` line: the number of failures of the check of the written file (decision 0015; added 2026-12-15, as the three below) | exact |
| `measure` | `measure=` of the line `gds length check:` of the log: `path` when every length was read from the centre-line paths of the file | exact |
| `measured_group_spread_um` | `largest_spread_um=` of that line: the largest spread of a matching group on the lengths read from the file | 1e-6 um |
| `measured_output_spread_um` | `output_spread_um=` of that line: the same for the matched outputs | 1e-6 um |
| `routing_loop_s`, `plm_phase_s`, `wall_s` | `net routing phase` and `path-length matching phase` lines, run.txt | information only |
| `gds_length_check_s` | the time of the check of the written file, the last field of the line `gds length check:` (decision 0015; the table prints it as `t_check s`, added 2026-12-15 and not in the capture below) | information only |

The PLM result needs no extra archive step: gdsfactory writes the routed
layout's `info` (`path_length_analysis`, `meander_insertion_report`,
`meander_requirements`, `electrical_routing`, `photonic_verification`) into
the GDS as the top cell's `kfactory:info` meta info, and `plm_table.py`
reads it back with klayout. The e2e test
`tests/e2e/test_path_length_realized_gds.py` pins separately that these
realized lengths agree with the strips in the GDS net by net.

## Capture

Commit `6f1a46d` (branch `do-over/phase0-hygiene`), 2026-10-29, cda-server-4
(32 cores, worktree `/tmp/hien/photonic/TUMPhotonicRouter-final`, kernel built
16:07), all thirteen benchmarks at once through `parallel -j 13`; the whole
set took 24 s wall (the longest run, `cascade_16_diagonal`, 23 s). The
workstation reference run of `heater_s_mod` (6 s wall, routing loop 2.2 s
against 1.8 s on the server) reproduces the server's cell exactly, so the
baseline is machine-independent on the pinned quantities.

| benchmark | rc | errors ph/el | nets | GDS length um | meander um | groups | over tol | group spread um | output spread um | t_loop s | t_plm s | wall s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| heater_s_mod | 0 | 0/0 | 81 | 68839.215 | 23582.107 | 26 | 0 | 0.0000 | 0.0000 | 1.8 | 0.2 | 5 |
| cascade_8_compact | 0 | 0/0 | 81 | 56025.116 | 6304.830 | 26 | 0 | 0.0000 | 0.0000 | 2.0 | 0.2 | 5 |
| cascade_8_diagonal | 0 | 0/0 | 81 | 65190.465 | 6344.447 | 26 | 0 | 0.0000 | 0.0000 | 2.5 | 0.2 | 6 |
| cascade_8_folded | 0 | 0/0 | 81 | 68839.222 | 23536.447 | 26 | 0 | 0.0000 | 0.0000 | 1.8 | 0.2 | 5 |
| cascade_8_folded_compact | 0 | 0/0 | 81 | 66439.222 | 23536.447 | 26 | 0 | 0.0000 | 0.0000 | 1.7 | 0.2 | 5 |
| cascade_12_compact | 0 | 0/0 | 129 | 120375.664 | 15550.543 | 42 | 0 | 0.0000 | 0.0000 | 4.7 | 0.5 | 9 |
| cascade_12_diagonal | 0 | 0/0 | 129 | 152705.493 | 15926.182 | 42 | 0 | 0.0000 | 0.0000 | 7.8 | 0.4 | 12 |
| cascade_12_folded | 0 | 0/0 | 129 | 163651.201 | 69958.182 | 42 | 0 | 0.0000 | 0.0000 | 4.2 | 0.4 | 9 |
| cascade_12_folded_compact | 0 | 0/0 | 129 | 152851.202 | 69958.182 | 42 | 0 | 0.0000 | 0.0000 | 3.5 | 0.5 | 8 |
| cascade_16_compact | 0 | 0/0 | 177 | 212471.658 | 29021.448 | 58 | 0 | 0.0000 | 0.0000 | 11.0 | 0.6 | 18 |
| cascade_16_diagonal | 0 | 0/0 | 177 | 280353.835 | 29961.024 | 58 | 0 | 0.0000 | 0.0000 | 16.1 | 0.6 | 23 |
| cascade_16_folded | 0 | 0/0 | 177 | 302243.930 | 140481.024 | 58 | 0 | 0.0000 | 0.0000 | 7.3 | 0.7 | 14 |
| cascade_16_folded_compact | 0 | 0/0 | 177 | 278243.931 | 140481.024 | 58 | 0 | 0.0000 | 0.0000 | 6.3 | 0.6 | 13 |

All thirteen route clean: rc 0, no photonic or electrical verifier error,
every group within tolerance, realized spread 0 to the 4th decimal (the
acceptance summary's `max_physical_residual_um` is 9e-13, floating-point
noise). There is no `clements_8x8`-style residual in this set. The folded
cascades spend two to five times the meander length of the compact ones
(`cascade_16_folded`: 140 481 um of 302 244 um is meander), which is the
cost phase 6 is about; the baseline records it, it does not judge it.

## Re-pin of 2026-12-10: the MMIs carry their physical length

The capture above is the state of 2026-10-29. Since decision
[0013](../adr/0013-the-benchmark-tables-take-the-physical-mmi-length.md)
the tables give an `mmi2x2` 25.5 um instead of 0, and the compact fold
has a column pitch of 800 um instead of 700. Measured on the workstation
with `scripts/results/plm_baseline.sh`; `docs/plm_baseline.json` holds
the new numbers. All thirteen route clean as before.

| circuit | meander before, um | after, um | GDS length before, um | after, um | verdict, nets, errors, groups, over tolerance, spreads |
|---|---|---|---|---|---|
| heater_s_mod | 23582.107 | 25112.107 | 68839.215 | 70369.189 | unchanged |
| cascade_8_compact | 6304.83 | 7834.83 | 56025.116 | 57555.236 | unchanged |
| cascade_8_diagonal | 6344.447 | 7874.447 | 65190.465 | 66720.451 | unchanged |
| cascade_8_folded | 23536.447 | 25066.447 | 68839.222 | 70369.195 | unchanged |
| cascade_8_folded_compact | 23536.447 | 25066.447 | 66439.222 | 68769.196 | unchanged |
| cascade_12_compact | 15550.543 | 20140.543 | 120375.664 | 124965.867 | unchanged |
| cascade_12_diagonal | 15926.182 | 20516.182 | 152705.493 | 157295.802 | unchanged |
| cascade_12_folded | 69958.182 | 74548.182 | 163651.201 | 168241.715 | unchanged |
| cascade_12_folded_compact | 69958.182 | 74548.182 | 152851.202 | 161041.715 | unchanged |
| cascade_16_compact | 29021.448 | 38303.448 | 212471.658 | 221753.793 | unchanged |
| cascade_16_diagonal | 29961.024 | 39243.024 | 280353.835 | 289636.242 | unchanged |
| cascade_16_folded | 140481.024 | 149763.024 | 302243.93 | 311526.933 | unchanged |
| cascade_16_folded_compact | 140481.024 | 149763.024 | 278243.931 | 295526.934 | unchanged |

## Re-pin of 2026-12-15: the comb is chosen from the room

Since slice R2 of design note
[0011](../design/0011-the-rework-of-the-path-length-matching.md) the
planner takes, for a length on a net, the comb with the fewest U-turns
whose exact amplitude fits; before, it tried the height limit and then a
list of lower heights. On every circuit one or two combs are deeper and
have fewer U-turns, and no net has more. The area of the strips follows
the comb, so `gds_length_um` moves, by less than 1 um; a comb with other
legs closes on the grid at another point, so the spread of the outputs
moves, within the 2 nm. Measured on the workstation with
`scripts/results/plm_baseline.sh`, four runs at a time; the U-turns are
counted per drawn comb (note 0011, section 4.3) in a second run of each
circuit with electrical routing off.

| circuit | GDS length before, um | after, um | output spread before, um | after, um | U-turns before | after | most in one comb before | after | verdict, nets, errors, groups, over tolerance, meander length, group spread |
|---|---|---|---|---|---|---|---|---|---|
| heater_s_mod | 70369.175 | 70369.061 | 0.001776 | 0.001375 | 491 | 411 | 117 | 77 | unchanged |
| cascade_8_compact | 57555.269 | 57555.231 | 0.000377 | 0.000377 | 141 | 129 | 37 | 25 | unchanged |
| cascade_8_diagonal | 66720.481 | 66720.473 | 0.001185 | 0.001185 | 141 | 129 | 37 | 25 | unchanged |
| cascade_8_folded | 70369.182 | 70369.068 | 0.001749 | 0.001348 | 491 | 411 | 117 | 77 | unchanged |
| cascade_8_folded_compact | 68769.182 | 68769.068 | 0.001749 | 0.001348 | 491 | 411 | 117 | 77 | unchanged |
| cascade_12_compact | 124965.794 | 124965.812 | 0.001018 | 0.001018 | 329 | 309 | 61 | 41 | unchanged |
| cascade_12_diagonal | 157295.748 | 157295.754 | 0.001154 | 0.001154 | 335 | 313 | 63 | 41 | unchanged |
| cascade_12_folded | 168241.655 | 168240.871 | 0.001731 | 0.001276 | 1303 | 1155 | 219 | 145 | unchanged |
| cascade_12_folded_compact | 161041.655 | 161040.871 | 0.001731 | 0.001276 | 1303 | 1155 | 219 | 145 | unchanged |
| cascade_16_compact | 221753.727 | 221753.679 | 0.001919 | 0.001968 | 601 | 571 | 85 | 55 | unchanged |
| cascade_16_diagonal | 289636.039 | 289636.078 | 0.001231 | 0.001173 | 613 | 583 | 87 | 57 | unchanged |
| cascade_16_folded | 311527.170 | 311526.193 | 0.001320 | 0.001356 | 2473 | 2255 | 321 | 213 | unchanged |
| cascade_16_folded_compact | 295527.171 | 295526.193 | 0.001320 | 0.001356 | 2473 | 2255 | 321 | 213 | unchanged |

## Re-run and compare

```
scripts/results/plm_baseline.sh                  # all thirteen, sequential, into results_plm/
scripts/results/plm_baseline.sh cascade_16_folded  # one benchmark
parallel -j 13 scripts/results/plm_baseline.sh ::: $(scripts/results/plm_baseline.sh --list)
.venv/bin/python scripts/results/plm_table.py results_plm                 # the table
.venv/bin/python scripts/results/plm_table.py results_plm --compare docs/plm_baseline.json
.venv/bin/python scripts/results/plm_table.py results_plm --json docs/plm_baseline.json   # re-pin (decision 0014)
scripts/results/plm_gate.sh                      # the short gate, about 10 s
```

`plm_baseline.sh` archives through `run_and_archive.sh` under `RESULTS_ROOT`
(default `results_plm/`, git-ignored, never `results/`), one hour timeout per
run (`PLM_TIMEOUT_S`), log `reproduce.txt`, and `touch results_plm/STOP`
skips the runs not yet started. A failed run (PLM acceptance raises before
the GDS is written) keeps its rc and the `Path-length matching failed: ...`
line in the table's note column; its groups and its over-tolerance count are
those of its SUMMARY line (there the count is of the groups the acceptance
failed, the matched outputs among them, and can be larger than the number
of groups), its other cells stay empty, and the compare
reports it as a mismatch against a clean baseline. Its archive holds the
report of the matching (`<benchmark>_failed_matching.json`) beside the log.

`plm_gate.sh` routes `heater_s_mod` and `cascade_8_compact` into a temporary
root and compares them by name (`--benchmarks`), so a cell without a run is
a mismatch; it exits 0 only when both
cells match (`all PLM cells match`). A compared quantity that an entry of
the baseline does not hold is a mismatch (`... missing in the baseline`),
so a baseline written before a quantity was added does not pass. It is the check for every later phase 6
slice; a slice that changes a pinned quantity on purpose re-runs the full
baseline and re-pins `docs/plm_baseline.json` in the same commit, with the
reason in the CHANGELOG.
