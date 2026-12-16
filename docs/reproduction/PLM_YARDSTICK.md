# The yardstick for path-length matching: nine cases with a pinned state

The thirteen circuits of [`PLM.md`](PLM.md) have to route and match. The
nine cases here do not: they are what the rework of the matching
([issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40), design
note [0011](../design/0011-the-rework-of-the-path-length-matching.md)) is
measured on, and six of them do not work today. Each has a pinned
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
they are in `tests/baselines/logic_findings.json`, and the five that do
not work are named in `KNOWN_ERRORS` of
`tests/logic/test_logic_findings.py` with issue 40.

## The state of a case

One of three, read by `scripts/results/plm_yardstick_table.py` from one
run, the case as it is (`routing_flow.py <case>`): from its exit code and
from three fields of its SUMMARY line, and from nothing else.

| state | exit code | `ok` | `plm_groups`, `plm_over_tolerance` |
|---|---|---|---|
| `matched` | 0 | `yes` | filled (compared as for a matching circuit) |
| `routed and not matched` | any | `no` | both filled |
| `not routed` | any | `no` | both `-` |

`ok=yes` of a run with matching holds every net routed, no error of the
verifier, the booked acceptance of the matching and the check of the
written file (decisions 0006 and 0015). A run whose matching fails its
acceptance ends with exit code 1 and `ok=no` and still prints the two
counts of its matching: `plm_groups`, the matching groups (the group of
the outputs is not counted), and `plm_over_tolerance`, the groups the
acceptance failed, the outputs among them (so `0` and `1` on a case whose
only group is the outputs). A run whose routing fails ends before there
is a matching to count and prints `-` in both. Any other run has no state
and is not as pinned: one that has not ended or has no SUMMARY line, one
with `ok=yes` and another exit code or `ok=no` and the exit code 0, one
with only one of the two fields filled. No text of an error is read.

Until the failed matching ended this way (design note 0011, slice R1b)
the two kinds of failure printed the same SUMMARY line, and every case
that was not `ok=yes` was routed a second time with
`--path-length-matching false` to tell them apart. That second run is
gone. Before it was removed, on 2026-12-15, fresh runs of all nine cases
were read both ways, and the reading from one run gave the state of the
two runs, the pinned one, on every case.

What the reading does not tell apart: a run whose matching passed and
that is `ok=no` for another reason (an error of the verifier, a failure
of the check of the file) also has both fields filled and reads `routed
and not matched`. Its `plm_over_tolerance` is then 0, and the pin holds
the count, so the comparison shows it.

## The pin

`docs/plm_yardstick.json` holds per case:

| quantity | for | compared |
|---|---|---|
| `state` | every case | exact |
| `rc`, `ok`, `plm_groups`, `plm_over_tolerance` of the run: what the state is read from (`null` where the run printed `-`) | every case | exact |
| `nets` | every case | exact |
| every compared quantity of `docs/plm_baseline.json` ([`PLM.md`](PLM.md)) | a matched case | as there: exact, 0.01 um, or 1e-6 um for the spreads measured in the file |
| times, stamps, the commit | every case | information only |

The two counts are compared for a case that is not matched because the
state rests on them: both are counts of groups, given by the circuit and
by what the acceptance failed, and no length. A case that is not matched
holds no other number of its run. The outputs are the only group of the
seven cases after ELITE, so their `plm_groups` is 0 and, where they
match, `measured_group_spread_um` is `null`.

Pinned on 2026-12-15, the row of case 9 on 2026-12-16:

| case | state | rc | ok | nets | GDS length um | meander um | groups | over tol | file errors | measure | measured group spread um | measured output spread um | t_loop s | t_plm s | wall s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| elite_opa4 | routed and not matched | 1 | no | 4 | -- | -- | 0 | 1 | -- | -- | -- | -- | -- | -- | 4 |
| elite_opa9 | routed and not matched | 1 | no | 9 | -- | -- | 0 | 1 | -- | -- | -- | -- | -- | -- | 4 |
| elite_opa16 | not routed | 3 | no | 16 | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- | 12 |
| elite_odl6 | routed and not matched | 1 | no | 6 | -- | -- | 0 | 1 | -- | -- | -- | -- | -- | -- | 4 |
| elite_bba8a | matched | 0 | yes | 8 | 7565.714 | 1840.000 | 0 | 0 | 0 | path | -- | 0.000233 | 0.1 | 0.0 | 3 |
| elite_bba8b | not routed | 3 | no | 8 | -- | -- | -- | -- | -- | -- | -- | -- | -- | -- | 5 |
| elite_bba14 | matched | 0 | yes | 14 | 19960.147 | 6720.000 | 0 | 0 | 0 | path | -- | 0.000466 | 0.1 | 0.1 | 4 |
| cascade_16_folded_compact_700 | matched | 0 | yes | 177 | 287526.194 | 149763.036 | 58 | 0 | 0 | path | 0.000994 | 0.001356 | 6.5 | 1.9 | 25 |
| heater_s_mod_netlist_order | matched | 0 | yes | 81 | 70369.033 | 25166.354 | 26 | 0 | 0 | path | 0.000967 | 0.001375 | 2.1 | 1.0 | 11 |

The states in words: two of the seven cases after ELITE match
(`elite_bba8a`, `elite_bba14`), three route and do not match
(`elite_opa4`, `elite_opa9`, `elite_odl6`), two do not route
(`elite_opa16`, `elite_bba8b`). Cases 8 and 9 match.

Re-pin of 2026-12-15, case 8: `routed and not matched` became `matched`
(`rc` 1 to 0, `ok` no to yes, `plm_over_tolerance` 1 to 0; 58 groups,
149763.036 um of meander on 57 nets, 2255 U-turns). The reason is slice
R2 of design note 0011: the planner takes the comb with the fewest
U-turns whose exact height fits beside a straight, where it tried the
height limit and a fixed list of lower heights and found no comb for the
two nets into `gc_out_0` and `gc_out_1` (decision 0013). The other eight
cases are in the state and at the compared numbers they had. On
`elite_opa9` nothing that is pinned here moved; its run plans five of
its eight requirements where it planned four (the net 6 of the case, 280 um,
now has its comb), and three stay unmet.

Re-pin of 2026-12-16, case 9: `routed and not matched` became `matched`
(`rc` 1 to 0, `ok` no to yes, `plm_over_tolerance` 1 to 0; 26 groups,
25166.354 um of meander, `gds_length_um` 70369.033, measured spreads
0.967 nm over the groups and 1.375 nm over the outputs, no error of the
check of the written file). The reason is the claim of decision
[0021](../adr/0021-the-matching-may-claim-room-back-from-the-routing.md),
on by default since slice R6e of design note 0011
(`--path-length-claim-rounds`, default 3): the first matching leaves
149.92 um unmet on `heater_post_1_to_mmi_extra_0_lower_in`, which has no
room for one comb between two routed nets; one round rips up that net
and the two nets beside it (one of them enters the same component) and
routes them again together (212.830 to 190.000, 798.040 to 789.455,
1485.290 to 1516.705 um), and the second matching passes. The other
eight cases are in the state and at the compared numbers they had. On
`elite_opa9` nothing that is pinned here moved; its first round routes
five nets again, after which one requirement stays unmet where three
did (the net 4 of the case, 320 um; its nets 2 and 3 have their combs), and its
second round brings every net back on its line, so the case ends routed
and not matched. `elite_opa4` and `elite_odl6` make one round each that
brings every net back on its line.

## Why a case is not matched

**This section is generated**: it is the third table of
`scripts/results/plm_yardstick_report.py <results_root>`, pasted as
printed, from fresh runs of the nine cases on 2026-12-16 (one run each,
the tree of the re-pin of case 9). It is shown for the reader. No pin and no test
reads it, and the state of a case comes from its exit code and its
SUMMARY line alone. Regenerate it when a state changes or the matching
changes what it reports:

```
scripts/results/plm_yardstick.sh
.venv/bin/python scripts/results/plm_yardstick_report.py results_plm_yardstick
```

and replace the text below, down to the next heading, by what the report
prints under "Why a case is not matched". The report reads the state of
each case and gives the rows to whichever case is routed and not matched
in the root, so a case that comes to match drops out without a change of
the script.

Where the numbers come from: a run whose matching fails writes the report
of its matching, `<case>_failed_matching.json`, which `run_and_archive.sh`
archives beside the log. A row is a net that keeps a residual over the
tolerance (`path_length_acceptance.failed_groups`); the need is the
length asked of it; the two lengths of one comb and the holders are those
of the room report (`meander_insertion_report.room`). **What the numbers
mean**: one comb beside one straight of the net as routed, measured
before the first meander was planned. "At least" is a lower bound, the
longest comb the planner's acceptance step took there; several combs on a
net add more, and that sum is not read, so there is no "at most". A
holder is a net's name, `fixed obstacle`, `planned meander`, `grid edge`
or `height limit`. A status `below_minimum_bump` is a need under the
smallest comb, which the matching disregards. For a case that is not
routed the last line of its log is shown as it is.

Routed and not matched: per net that keeps a residual over the tolerance, from the report of the matching in the archive. The room is what the room report measured before the first meander was planned, per net for ONE comb beside one straight. It is not all a net can take: several combs on a net add more, and a meander planned earlier in the run can have taken the room. The planner tries the endpoint insets largest first; within one inset it takes the comb with the fewest U-turns at the exact height the length asked needs, and that can be a comb of another height than the one read here. The report has no upper bound.

The smallest comb adds 24.83 um, replaces 50.00 um of straight and needs a strip 21.03 um deep; the height limit is 80.00 um (elite_opa4, elite_opa9, elite_odl6).

| case | group | net | needs um | planner's status | one comb adds at least um | the same without the height limit um | who holds the room (per side of a straight) | ways on other nets the planner tried: asked um, one comb at least um |
|---|---|---|---|---|---|---|---|---|
| elite_opa4 | output_arrivals | net_1 | 160.00 | no_candidate | 142.83 | 212.77 | left of the straight of 64.00 um: one comb of 142.83 um (1 U-turns of 80.00 um), bounded by height limit; right of the straight of 64.00 um: one comb of 92.77 um (1 U-turns of 54.97 um), bounded by net_0; 2 more strip(s) | none |
| elite_opa9 | output_arrivals | net_4 | 320.00 | no_candidate | 263.83 | 263.83 | left of the straight of 250.00 um: one comb of 263.83 um (9 U-turns of 34.97 um), bounded by net_5; right of the straight of 250.00 um: one comb of 263.83 um (9 U-turns of 34.97 um), bounded by net_3 | none |
| elite_odl6 | output_arrivals | net_0 | 20.00 | below_minimum_bump | 0.00 | 0.00 | left of the straight of 100.00 um: no comb, 15.00 um deep is free, held by net_1; right of the straight of 100.00 um: no comb, 15.00 um deep is free, held by net_5 | none |
| elite_odl6 | output_arrivals | net_1 | 20.00 | below_minimum_bump | 0.00 | 0.00 | left of the straight of 100.00 um: no comb, 15.00 um deep is free, held by net_2; right of the straight of 100.00 um: no comb, 15.00 um deep is free, held by net_0 | none |
| elite_odl6 | output_arrivals | net_2 | 60.00 | no_candidate | 0.00 | 0.00 | left of the straight of 100.00 um: no comb, 15.00 um deep is free, held by net_3; right of the straight of 100.00 um: no comb, 15.00 um deep is free, held by net_1 | none |
| elite_odl6 | output_arrivals | net_3 | 60.00 | no_candidate | 0.00 | 0.00 | left of the straight of 100.00 um: no comb, 15.00 um deep is free, held by net_4; right of the straight of 100.00 um: no comb, 15.00 um deep is free, held by net_2 | none |

Not routed: the last line of the log of the run, as it is (nothing is read from it).

| case | nets | last line of the log |
|---|---|---|
| elite_opa16 | 16 | error: No route found for net_8: src_8,o1 -> tgt_8,o1. source=(13, 292, 0), target=(311, 292, 0), allow_45_degree_turns=False. error=Negotiated repair did not converge for net 9 within 10 rounds; 9 net(s) still unrouted |
| elite_bba8b | 8 | error: No route found for net_2: src_2,o1 -> tgt_2,o1. source=(647, 13, 2), target=(356, 647, 0), allow_45_degree_turns=False. error=No route found |

## Re-run, compare, re-pin

```
scripts/results/plm_yardstick.sh                    # all nine, sequential, into results_plm_yardstick/
scripts/results/plm_yardstick.sh elite_odl6         # one case
parallel -j 9 scripts/results/plm_yardstick.sh ::: $(scripts/results/plm_yardstick.sh --list)
.venv/bin/python scripts/results/plm_yardstick_table.py results_plm_yardstick                 # states and compared quantities
.venv/bin/python scripts/results/plm_yardstick_table.py results_plm_yardstick --compare docs/plm_yardstick.json
.venv/bin/python scripts/results/plm_yardstick_table.py results_plm_yardstick --json docs/plm_yardstick.json   # re-pin
scripts/results/plm_yardstick_gate.sh               # the nine into a temporary root, compared; about a quarter of a minute
```

`plm_yardstick.sh` archives through `run_and_archive.sh` under
`RESULTS_ROOT` (default `results_plm_yardstick/`, git-ignored), one run
per case under the config label `plm`. A root can be used again: the
table reads the newest archive of a case, and `plm_yardstick.sh` exits 1
and says `NO LOG OF THIS RUN` in `reproduce.txt` when a run left no log
of its own there, so that an older run does not stand for it.
`plm_yardstick_gate.sh` exits 0 when every case is as pinned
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
cells are empty. What its run says instead is the third table of the
report, the section "Why a case is not matched" above.

Capture of 2026-12-16 (the tree of the re-pin of case 9; the nine cases
at once on the workstation, one run each):

| case | state | nets | arrival of the outputs um | longest net before matching um | meander um | total length in the file um | bends per net | U-turns: all combs / most in one / nets with a comb | comb boxes um2 | measured spread nm: groups / outputs | file errors | t_loop s | t_plm s | wall s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| elite_opa4 | routed and not matched | 4 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 4 |
| elite_opa9 | routed and not matched | 9 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 4 |
| elite_opa16 | not routed | 16 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 12 |
| elite_odl6 | routed and not matched | 6 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 4 |
| elite_bba8a | matched | 8 | 945.707 | 945.707 | 1840.000 | 7565.660 | 1 to 17 | 26 / 7 / 6 | 46449 | -- / 0.233 | 0 | 0.1 | 0.0 | 4 |
| elite_bba8b | not routed | 8 | -- | -- | -- | -- | -- | -- | -- | -- / -- | -- | -- | -- | 7 |
| elite_bba14 | matched | 14 | 1425.707 | 1425.707 | 6720.000 | 19959.906 | 1 to 29 | 96 / 13 / 12 | 161098 | -- / 0.466 | 0 | 0.1 | 0.1 | 4 |
| cascade_16_folded_compact_700 | matched | 177 | 19055.029 | 7017.330 | 149763.036 | 287522.500 | 2 to 432 | 2255 / 213 / 57 | 3422521 | 0.994 / 1.356 | 0 | 6.9 | 1.6 | 30 |
| heater_s_mod_netlist_order | matched | 81 | 9801.752 | 4174.500 | 25166.354 | 70368.019 | 2 to 152 | 386 / 75 / 26 | 587623 | 0.967 / 1.375 | 0 | 2.1 | 1.0 | 11 |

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
the report reads it. Sweep of 2026-12-15 before slice R2 of design note
0011, one run per pitch: 700 to 750 um do not match, 760 to 800 um
match; the number was 760 um, as in decision 0013. With the comb chosen
from the room 700 um matches (case 8 above), so the number is 700 um or
less. The sweep has not been run again, and no pitch under 700 um has
been run with this planner; design note 0011 runs it again in its slice
R7.
