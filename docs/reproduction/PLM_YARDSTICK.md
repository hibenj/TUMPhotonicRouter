# The yardstick for path-length matching: nine cases with a pinned state

The thirteen circuits of [`PLM.md`](PLM.md) have to route and match. The
nine cases here do not: they are what the rework of the matching
([issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40), design
note [0011](../design/0011-the-rework-of-the-path-length-matching.md)) is
measured on, and several of them do not work today. Each has a pinned
*state*, and a state that changes, in either direction, is a re-pin with
its reason (decision
[0017](../adr/0017-the-yardstick-cases-have-a-table-of-their-own.md)).
The design is note
[0010](../design/0010-a-yardstick-for-path-length-matching.md), section 4.

## The cases

| # | case | what it is |
|---|---|---|
| 1 to 7 | `elite_opa4`, `elite_opa9`, `elite_opa16`, `elite_odl6`, `elite_bba8a`, `elite_bba8b`, `elite_bba14` | circuits after the seven cases of ELITE (<https://github.com/O-EDA/ELITE>, commit `85183b6`), built by `benchmarks/elite.py` from ELITE's own `path.yml`, vendored unchanged under `benchmarks/data/elite/` with its licence (BSD 3-Clause; decision [0016](../adr/0016-the-elite-cases-are-vendored-as-they-are.md)) |
| 8 | `cascade_16_folded_compact_700` | `cascade_16_folded_compact` at the column pitch of 700 um it had before decision [0013](../adr/0013-the-benchmark-tables-take-the-physical-mmi-length.md) moved it to 800 um |
| 9 | `heater_s_mod_netlist_order` | `heater_s_mod` with its 81 nets declared in the order of its netlist, the order the reader of a GDS gives them |

The 15 vendored files (per case `path.yml` and the `final_paths.txt` of
ELITE's output folder, and `LICENSE`) are byte for byte those of
<https://github.com/O-EDA/ELITE> at commit
`85183b6cd63c143cd472d7677a5b074938cfab43`, compared with a clone on
2026-12-15. `benchmarks/data/elite/SHA256SUMS` lists their SHA-256 and
`tests/test_elite_cases.py` holds the files to it.

The seven are cases *after* ELITE, not ELITE's cases. Taken over: the pins
with their directions, the box, the obstacles, the bend radius of 10 um,
the width of 0.5 um, the one matching group, and the delays of ODL6. Not
taken over: ELITE's absolute target length (here the outputs are matched
to the latest arrival, as in every circuit), its grid of 10 um and its
length measure, which counts a corner as sharp. The clearance is 3 um, as
on the thirteen; ELITE states none. So a length of this router on a case
and a length ELITE reports are not comparable; what is comparable is in
the section "Beside ELITE".

No case is in `scripts/results/plm_baseline.sh`, in the PLM gate or in
`REQUIRED_CELLS` of `scripts/logic_check.py`. As public benchmark modules
they are in `tests/baselines/logic_findings.json`, and the seven that do
not work are named in `KNOWN_ERRORS` of
`tests/logic/test_logic_findings.py` with issue 40.

## The state of a case

One of three, read by `scripts/results/plm_yardstick_table.py` from the
exit codes and the verdicts (`ok` of the SUMMARY line) of two runs and
from nothing else:

| state | the run of the case (`routing_flow.py <case>`) | the same with `--path-length-matching false` |
|---|---|---|
| `matched` | exit code 0, `ok=yes` | not run |
| `routed and not matched` | anything else | exit code 0, `ok=yes` |
| `not routed` | anything else | anything else |

`ok=yes` of a run with matching holds every net routed, no error of the
verifier, the booked acceptance of the matching and the check of the
written file (decisions 0006 and 0015). The second run is there because a
run whose matching fails and a run whose routing fails print the same
SUMMARY line today (`ok=no` and `-` in every other field) and differ only
in the text of the error, which is not read. The state therefore does not
depend on how a failed matching ends.

## The pin

`docs/plm_yardstick.json` holds per case:

| quantity | for | compared |
|---|---|---|
| `state` | every case | exact |
| `rc`, `ok`, `nets` of the run of the case | every case | exact |
| `routed_rc`, `routed_ok` of the run without matching (`null` where it was not run) | every case | exact |
| every compared quantity of `docs/plm_baseline.json` ([`PLM.md`](PLM.md)) | a matched case | as there: exact, 0.01 um, or 1e-6 um for the spreads measured in the file |
| times, stamps, the commit | every case | information only |

A case that is not matched holds no other number of its run: such a run
gives none today, and what a failed matching prints once it ends as an
`ok=no` run (design note 0011, slice R1b) is not part of the pin. The
outputs are the only group of the seven cases after ELITE, so their
`plm_groups` is 0 and `measured_group_spread_um` is `null`.

Pinned on 2026-12-15:

| case | state | rc | ok | nets | without matching: rc, ok | GDS length um | meander um | groups | over tol | file errors | measure | measured group spread um | measured output spread um | t_loop s | t_plm s | wall s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| elite_opa4 | routed and not matched | 1 | no | 4 | 0, yes | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- | 3 |
| elite_opa9 | routed and not matched | 1 | no | 9 | 0, yes | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- | 4 |
| elite_opa16 | not routed | 1 | no | 16 | 1, no | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- | 13 |
| elite_odl6 | routed and not matched | 1 | no | 6 | 0, yes | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- | 4 |
| elite_bba8a | matched | 0 | yes | 8 | -- | 7565.714 | 1840.000 | 0 | 0 | 0 | path | -- | 0.000233 | 0.1 | 0.1 | 3 |
| elite_bba8b | not routed | 1 | no | 8 | 1, no | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- | 7 |
| elite_bba14 | matched | 0 | yes | 14 | -- | 19960.147 | 6720.000 | 0 | 0 | 0 | path | -- | 0.000466 | 0.1 | 0.1 | 4 |
| cascade_16_folded_compact_700 | routed and not matched | 1 | no | 177 | 0, yes | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- | 14 |
| heater_s_mod_netlist_order | routed and not matched | 1 | no | 81 | 0, yes | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- | 6 |

The states in words: two of the seven cases after ELITE match
(`elite_bba8a`, `elite_bba14`), three route and do not match
(`elite_opa4`, `elite_opa9`, `elite_odl6`), two do not route
(`elite_opa16`, `elite_bba8b`: also with matching off). Cases 8 and 9
route and do not match, as decision 0013 and design note 0011 record.

## Why a case is not matched

One sentence per case, from its run. The numbers of the five cases that
route and do not match are those of the room report of the run
(`MeanderInsertionReport.room`, read in the process of the run on
2026-12-15, one run each, the tree of the pin); the two cases that do not
route show the line of the routing that fails. This is shown for the
reader (net names in italics). No pin and no test reads it: the state comes from the exit codes
and `ok` alone.

"One comb adds" is the largest length the room report finds for one comb
on the net as routed, under the height limit of 80 um; the smallest comb
adds 24.83 um and is 21.03 um deep.

| case | state | why, from the run |
|---|---|---|
| `elite_opa4` | routed and not matched | one of three requirements is unmet: *net_1* needs 160.0 um and one comb adds 142.8 um (212.8 um without the height limit); two combs on its two straights would add 142.8 + 52.8 um; the strips are held by *net_0* and *net_2* |
| `elite_opa9` | routed and not matched | four of eight are unmet: *net_2* needs 168.6 um, one comb adds 158.3; *net_3* 280.0 against 158.3; *net_4* 320.0 against 263.8; *net_6* 280.0 against 316.6, so its room is larger than its need and the search does not find the comb. The strips are 35 um deep and held by the two neighbours of each net in the bus |
| `elite_opa16` | not routed | the routing fails at *net_8*, the ninth of 16: "Negotiated repair did not converge for net 9 within 10 rounds; 9 net(s) still unrouted"; the same with matching off |
| `elite_odl6` | routed and not matched | *net_2* and *net_3* need 60.0 um each and no comb fits: 15.0 um are free on either side of their straights of 100 um, held by the neighbouring nets, and the shallowest comb is 21.03 um deep. *net_0* and *net_1* need 20.0 um each, less than the smallest comb, and are disregarded |
| `elite_bba8b` | not routed | the routing fails at *net_2*, the third of 8: "No route found"; the same with matching off |
| `cascade_16_folded_compact_700` | routed and not matched | two of 64 are unmet: *mmi_extra_34_o3_to_gc_out_0_o1* and *mmi_extra_34_o4_to_gc_out_1_o1* need 9649.9 um each and one comb adds 571.3 and 1142.6 um; upstream, *mmi_extra_1_o3_to_mmi_extra_26_o1* has room for 19710.5 um, which the search does not use |
| `heater_s_mod_netlist_order` | routed and not matched | one of 28 is unmet: *heater_post_1_to_mmi_extra_0_lower_in* needs 149.92 um and no comb fits beside its straight of 120 um: 17.53 um are free on the left, held by *mmi_b_0_lower_to_mmi_extra_0_upper_in*, and 16.47 um on the right, held by *mmi_b_1_lower_to_mmi_extra_2_lower_in* |

## Re-run, compare, re-pin

```
scripts/results/plm_yardstick.sh                    # all nine, sequential, into results_plm_yardstick/
scripts/results/plm_yardstick.sh elite_odl6         # one case
parallel -j 9 scripts/results/plm_yardstick.sh ::: $(scripts/results/plm_yardstick.sh --list)
.venv/bin/python scripts/results/plm_yardstick_table.py results_plm_yardstick                 # states and compared quantities
.venv/bin/python scripts/results/plm_yardstick_table.py results_plm_yardstick --compare docs/plm_yardstick.json
.venv/bin/python scripts/results/plm_yardstick_table.py results_plm_yardstick --json docs/plm_yardstick.json   # re-pin
scripts/results/plm_yardstick_gate.sh               # the nine into a temporary root, compared; about half a minute
```

`plm_yardstick.sh` archives through `run_and_archive.sh` under
`RESULTS_ROOT` (default `results_plm_yardstick/`, git-ignored), the run of
a case under the config label `plm` and the run without matching under
`routed`. `plm_yardstick_gate.sh` exits 0 when every case is as pinned
(`all yardstick cases as pinned`). That a case does not match is no
failure of it; a case whose state is no longer the pinned one is, and the
answer is a re-pin: the new `docs/plm_yardstick.json`, the entries of the
case in `tests/baselines/logic_findings.json` and `KNOWN_ERRORS`, and the
`Pin:` paragraph of the commit with the old state, the new one and the
reason. The comparison is the end-to-end test
`tests/test_plm_yardstick.py::test_the_nine_cases_are_in_their_pinned_state`
and so part of `scripts/check.sh --full`; it is not one of the two gates.

## The table

`scripts/results/plm_yardstick_report.py <results_root>` prints, from the
same archives, what the yardstick shows beside the state: the columns of
design note 0010, section 4.3, and the quantities design note 0011,
section 1.4, adds (the U-turns of all combs, the area of the comb boxes,
the smallest column pitch of the compact fold). **Every column of this
section is shown, not judged**: nothing here is compared with a pin, and
no number is a verdict.

| column | read from |
|---|---|
| arrival of the outputs | `path_length_analysis.output_matching.target_output_arrival_um` of the GDS meta information: the arrival every output is matched to |
| longest net before matching | per net its length read from the written file (`<case>_gds_verification.json`) less the meander drawn on it (`meander_insertion_report`), the largest |
| meander | `meander_inserted_um`, as in [`PLM.md`](PLM.md) |
| total length in the file | the sum over the nets of the lengths read from the written file (the centre-line paths); not `gds_length_um`, which is area by width |
| bends per net | the absolute turning of the centre-line path of a net in the file, in quarter turns, least to most over the nets; a comb of n U-turns adds 2n + 2 |
| U-turns | the line `drawn combs:` of the log: the U-turns of all drawn combs, the most in one comb, the nets with a comb. `plm_yardstick.sh` runs every case through `scripts/results/run_counting_combs.py`, which is `routing_flow.py` with that line: it reads the plan on the record of each net at the stage `realized`. The meander report in the GDS cannot be counted (one entry per requirement, each with the plan of its first drawn net; on `heater_s_mod` 788 over the entries, 486 over the distinct first nets, 491 drawn) |
| comb boxes | the same line: the summed area of the boxes the drawn combs were placed in |
| measured spread | the largest spread of a group and of the outputs measured in the file, in nm |

A case that is not matched has no written file and no drawn comb; its
cells are empty.

Capture of 2026-12-15 (the tree of the pin; nine cases at once on the
workstation, one run each):

| case | state | nets | arrival of the outputs um | longest net before matching um | meander um | total length in the file um | bends per net | U-turns: all combs / most in one / nets with a comb | comb boxes um2 | measured spread nm: groups / outputs | file errors | t_loop s | t_plm s | wall s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| elite_opa4 | routed and not matched | 4 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 3 |
| elite_opa9 | routed and not matched | 9 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 4 |
| elite_opa16 | not routed | 16 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 13 |
| elite_odl6 | routed and not matched | 6 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 4 |
| elite_bba8a | matched | 8 | 945.707 | 945.707 | 1840.000 | 7565.660 | 1 to 17 | 26 / 7 / 6 | 46449 | -- / 0.233 | 0 | 0.1 | 0.1 | 3 |
| elite_bba8b | not routed | 8 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 7 |
| elite_bba14 | matched | 14 | 1425.707 | 1425.707 | 6720.000 | 19959.906 | 1 to 29 | 96 / 13 / 12 | 161098 | -- / 0.466 | 0 | 0.1 | 0.1 | 4 |
| cascade_16_folded_compact_700 | routed and not matched | 177 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 14 |
| heater_s_mod_netlist_order | routed and not matched | 81 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 6 |

### Beside ELITE

The reference line is computed from ELITE's committed
`final_paths.txt` (`benchmarks/elite.py`, `reference_lengths_um`): each
path with a quarter arc of 5 um at every corner, the largest radius every
one of the 65 paths admits (the paths have stretches of one grid, 10 um,
between two bends, which a radius of 10 um cannot draw). A corner
shortens a path by `(2 - pi/2) R`. The line favours ELITE by the smaller
radius.

| case | after | nets | state here | ELITE's paths: spread um, corners sharp / with arcs of 5 um | bends per net: here / ELITE | total length um: here, in the file / ELITE's paths with arcs of 5 um (corners sharp) |
|---|---|---|---|---|---|---|
| elite_opa4 | OPA4 | 4 | routed and not matched | 0.00 / 0.00 | -- / 4 | -- / 1405.7 (1440) |
| elite_opa9 | OPA9 | 9 | routed and not matched | 0.00 / 0.00 | -- / 8 | -- / 5965.5 (6120) |
| elite_opa16 | OPA16 | 16 | not routed | 0.00 / 0.00 | -- / 10 | -- / 23976.6 (24320) |
| elite_odl6 | ODL6 | 6 | routed and not matched | 0.00 / 4.29 | -- / 8 to 10 | -- / 1095.5 (1220) |
| elite_bba8a | BBA8A | 8 | matched | 0.00 / 0.00 | 1 to 17 / 5 | 7565.7 / 7514.2 (7600) |
| elite_bba8b | BBA8B | 8 | not routed | 0.00 / 0.00 | -- / 9 | -- / 22725.5 (22880) |
| elite_bba14 | BBA14 | 14 | matched | 0.00 / 0.00 | 1 to 29 / 11 | 19959.9 / 19689.5 (20020) |


| quantity | comparable? |
|---|---|
| matched or not | yes: both say spread zero, each in its own measure. ODL6 is the one case whose match does not survive real arcs (4.29 um: its nets differ by two bends) |
| ELITE's lengths and targets | no: corners are counted sharp |
| total length | against the reference line |
| bends per net | yes; ELITE equalises them, this router does not, and the spread of the bends is shown and not gated |
| loss | not in the table: it would be ELITE's formula applied to both geometries |
| run time | no: ELITE reports none and is not run |

### The smallest column pitch of the compact fold

`scripts/results/compact_fold_pitch_sweep.py <results_root>` routes
`cascade_16_folded_compact` at column pitches from 700 to 800 um in steps
of 10 um (each run a process that sets
`benchmarks.cascade.FOLDED_COMPACT_COLUMN_PITCH_UM` before the module is
imported) and writes the smallest pitch that matches into the root, where
the report reads it. Sweep of 2026-12-15, one run per pitch: 700 to 750 um
do not match, 760 to 800 um match. The number is 760 um, as in decision
0013; design note 0011 holds the rework to 700 um or less.
