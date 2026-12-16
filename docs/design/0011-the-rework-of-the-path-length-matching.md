# 0011: The rework of the path-length matching

Status: **Direction chosen 2026-12-14: alternative B, built as A first
(record 0021). Built 2026-12-15: slice R1 for one comb per net (the room
report in the kernel and in the meander report, and what the message of
a failed matching says from it) and slice R1b (a failed matching ends
as an `ok=no` run with its report and without a traceback), and slice
R2 (the comb is chosen from the room: the fewest U-turns whose exact
amplitude fits; the list of depths is gone), and slice R3 (one ordered
pass in the kernel; the selection pass, the final pass, the retry edge
by edge and the same-edge split are gone), section 6. Built
2026-12-15 and 2026-12-16: slice R6, the claim (the session stays open,
the rule names the claim, the rounds route its nets again; on by
default with at most three rounds; case 9 of the yardstick matches by
it), 3.2 and section 6. Not built of R1: what several combs add to a
net. Nothing else is built.** The
record is
[0021](../adr/0021-the-matching-may-claim-room-back-from-the-routing.md);
questions 2 to 4 of section 7 are open.

Written from
[issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40), from a
survey of the matching made for that issue on 2026-12-14 (not in the
repository), from design note
[0010](0010-a-yardstick-for-path-length-matching.md), the records 0011
to 0020, and ELITE's paper and code (commit `85183b6`), both read for
this note.

How a statement is marked:

- **[measured, probe]**: run for this note on 2026-12-14 on `main` at
  `b4511b92`, one run each unless said, electrical routing off,
  `BROWSER=/bin/true`, no `--debug-svgs`. The runs were made by four
  probe scripts that are not in the repository: a room probe, a spike of
  the claim, a linear program, and a reader of ELITE's committed paths.
  They are probes, not tests, and changed no file of the tree; where a
  run differs from the tree, the probe replaced a value at run time.
- **[measured, survey]**: measured for the survey of issue 40 on
  2026-12-14, on `main` at `b4511b92` and, for `heater_s_mod`, also on
  the tree of pull request 176 at `14f80945`, by probes outside the
  repository. Not run again for this note unless said.
- **[measured, M1]** to **[measured, M7]**: the pre-measurements of
  section 4, made on 2026-12-14 on `main` at `b4511b92` by probes
  outside the repository, one run per cell (M7: three).
- **[measured, record]**: a number held in a file of the repository or
  in a decision record.
- **[read]**: read in the code, a document, the paper or ELITE's
  repository.
- **[measured, R1]**: measured on 2026-12-15 with the room report of
  slice R1 (the kernel's, `crates/router-core/src/meander/room.rs`), one
  run each, electrical routing off where a pitch was replaced,
  `BROWSER=/bin/true`, no `--debug-svgs`. The tree: `main` at `e5323147`
  with the first commit of the slice (`dcc23a20`), that is before main
  of that day was merged into the branch. The 700 um case of 4.1, the
  netlist-order case and the times of 4.4 were run again the same day
  on the merge (`576c8a0c`) with the rework of the slice; the numbers of
  4.1 came out the same, and 4.4 gives those of the second run. A value
  the tree does not hold (the column pitch, the order of the nets) was
  replaced at run time by a script outside the repository.
- **[measured, R1b]**: measured on 2026-12-15 on the tree of the second
  change of slice R1 (the message and the end of a failed matching), one
  run each, started as the program (`cli.run_as_program`), electrical
  routing off, `BROWSER=/bin/true`, no `--debug-svgs`; the order of the
  nets and the column pitch replaced at run time as above.
- **[measured, R2]**: measured on 2026-12-15 on the tree of slice R2
  (from `main` at `948d89a9`) and, as its "before", on `948d89a9`
  itself: one run each, four runs at a time on a machine of 16 cores,
  `BROWSER=/bin/true`, no `--debug-svgs`. The thirteen were run twice
  per tree: by `scripts/results/plm_baseline.sh` (the pinned
  quantities) and, with electrical routing off, by a script outside the
  repository that counts the U-turns per drawn comb as in 4.3 and
  replaces the column pitch and the order of the nets at run time.
- **[supposed]**: a conclusion. Not shown.

"Room model" below is the estimate of the room probe, not the kernel's
number: the free room beside a net in cells of the planner's grid, 2
cells kept free around every other route, combs of one radius.

---

## 1. The problem: what a user with matched groups gets, and should get

### 1.1 Today

What works [measured, record: `docs/plm_baseline.json`; the spreads from
record 0019]:

- Thirteen circuits match (`heater_s_mod`, twelve cascades). 26 to 58
  groups each, none over tolerance.
- With the grid closing (record 0019) the lengths are those of the line
  on the grid of the file. The largest spread left is 0.994 nm in a
  group and 1.919 nm over the outputs (1.968 nm since slice R2, section
  6). The tolerance is 2 nm.
- The matching costs 0.34 to 1.2 s per circuit. The routing loop costs
  1.7 to 11.4 s.
- The inserted length is 7.8 mm (`cascade_8_compact`) to 149.8 mm
  (`cascade_16_folded`).

What fails, and why:

| case | what the user gets | cause |
|---|---|---|
| `heater_s_mod`, nets in the order of the netlist (the order a GDS gives) | `RuntimeError`, residual 149.92 um on `heater_post_1,o2 -> mmi_extra_0,o1`, `no_candidate` [measured, survey: three runs in that order on `main`, six on the tree of pull request 176; once more by the room probe on `main`] | **No room where the net runs.** The net has one straight of 120 um. Two other routed nets run 20 and 22 um beside it (centre lines), one on each side: its own group partner above, an unrelated net below. No fixed obstacle is involved [measured, probe; the survey gives the centre lines 21.25 um above and 20.63 um below, 17.5 and 16.5 um to their kept-free bands, and no static cell in the strip]. The comb needs a strip 90 um long and 46.1 um deep. The upstream candidate net is 115 um long with straights of 32, 19 and 32 um; the narrowest comb is 50 um wide. Room model: 0 um of extra length possible on either net. |
| `cascade_16_folded_compact` at a column pitch of 700 to 750 um | until slice R2 it failed; two nets into `gc_out_0` and `gc_out_1` need 9649.92 um each [measured, record 0013; again by the room probe at 700 and in M1 at 650, 700 and 750]. Since slice R2 it matches at 700 um [measured, R2]; 650 and 750 um were not run again | **Room is there; the search did not find it.** See 1.2. |
| `cascade_12_folded_compact` at a column pitch of 610 to 640 um | fails; two nets into `gc_out_0` and `gc_out_1` need 6364.79 um each [measured, M1] | The same picture in the room model (4.1). No run with a changed search was made. |
| the seven cases after ELITE | two are matched, three are routed and not matched, two are not routed, with matching off as well [measured 2026-12-15, 4.6] | per case in 4.6: on the three, the search misses room that is there or the net as routed has too little; the two fail in the routing. Since slice R2 the one requirement the search missed with room in one comb (`net_6` of `elite_opa9`) is planned; the states are the same (4.6, "After slice R2") |
| any failure of the matching | until 2026-12-15 a traceback, and the SUMMARY line showed `-` in every matching field [measured, survey: one run of `heater_s_mod` in netlist order]. Since slice R1b: exit code 1 with the text of the failure, the SUMMARY line with `ok=no`, `plm_groups` and `plm_over_tolerance`, and the report of the matching written to `build/verification/` [measured, R1b: the same case, and `cascade_16_folded_compact` at 700 um] | the acceptance raised before the layout was drawn and nothing took the error up; it still ends the run there, and no layout is written |
| every matched run | the verdict rests on booked lengths; the written file is not read back [read, `PURPOSE.md` section 2] | the rest of note 0010 is not built ([issue 184](https://github.com/hibenj/TUMPhotonicRouter/issues/184)) |

Whether a circuit matches depends on the order its nets are declared
in. The order acts only in the routing: every variant routed in netlist
order fails, every variant routed in module order passes, whatever
order the matching sees [measured, survey: eight runs of `heater_s_mod`
on the tree of pull request 176, the order of the routing, of the graph
and of the records switched one by one].

### 1.2 Two different failures (this decides the design)

**`cascade_16_folded_compact` at 700 um is a failure of the search.**
[measured, probe] Slice R2 changed the search, and the circuit matches
at 700 um: `ok=yes`, 58 groups, 0 over tolerance, `verifier_errors=0`,
`meander_inserted_um=149763.0`, all 64 requirements planned, both sides
tried, the limit at 80 um; the second net takes its 10039.83 um in the
gap with 209 U-turns of 56.394 um [measured, R2]. What follows is the
state before that slice.

- The two short nets into the outputs cannot hold the length. Room
  model: 975.8 and 1142.7 um within the largest depth of 80 um, 1295.8
  and 2186.7 um without that limit; the need is 9.65 mm each. The
  planner rightly looks upstream. One candidate puts the length on two
  long nets: `mmi_extra_1_o3_to_mmi_extra_26_o1` (straight of 5544 um)
  and `heater_post_0_o2_to_heater_extra_13_o1` (straight of 6180 um; it
  already carries 389.9 um of its own). Room model: 20.9 mm and 15.7 mm
  possible. Need: 9.65 and 10.04 mm.
- The candidate fails at its second net (`failed_edge_index` 1, read
  from the run with `--debug-meanders`).
- The same circuit at 700 um ends **`ok=yes`, 58 groups, 0 over
  tolerance, `verifier_errors=0`, `meander_inserted_um=149763.0`**, all
  64 requirements planned, when two settings of the search are changed
  and nothing else: combs are tried on the right side only
  (`side_policy`, replaced at run time; it has no switch), and the
  largest depth is 54 um instead of 80 um
  (`--path-length-meander-height-um 54`). No net is routed again. No
  room is made. Run twice, by two separate probes; the second also ran
  the tree's settings at 700 um, which fail as in record 0013.
- Neither setting is a fix. Right side only at 80 um: 18 requirements
  fail. Both sides at 56 um: the same two fail. 50 um: 14 fail. (One
  run each; not repeated.)
- Why [supposed, from the code read and the arithmetic]: the kernel
  tries the depths 80, 40, 30, ... um in turn
  (`default_meander_box_depths_um` in
  `crates/router-py/src/meander_py.rs`), and at each depth takes the
  fewest U-turns whose amplitude is under that depth, on the longest
  straight, left side first (`at_depth` in
  `crates/router-core/src/meander/search.rs`). The two long nets run
  60.6 um apart. The gap takes a comb of about 42 to 54 um amplitude.
  At depth 80 the gap is too shallow. At depth 40 the comb needs 319
  U-turns and is 6410 um wide, on a straight of 6180 um. No amplitude
  between 40 and 80 is ever tried.
- The kernel's room report and the planner's own counters for the
  second net bear this out [measured, R1]; the numbers are in 4.1. The
  gap takes a comb of up to 56.44 um amplitude.

**`heater_s_mod` in netlist order is a failure of room.** [measured,
probe and survey]

- Nothing the planner could do in the room left helps: there is none
  beside this net.
- The room was taken by two routes that were laid before anyone knew
  that length was needed there. In module order the partner runs 21 um
  higher for 512 um and joins only for the last 10 um; the comb then
  fits below [measured, survey].
- A spike [measured, probe, run twice]: after the routing, the net, its
  group partner and the one net below it are ripped up and routed again
  in one batch, with the calls the detour pass uses. The three come
  back with the lengths of the module-order run (190.000, 789.455,
  1516.705 um). The run ends **`ok=yes`, 26 groups, 0 over tolerance,
  `verifier_errors=0`, `meander_inserted_um=25166.4`**. A box reserved
  beside the net made no difference: the result is the same with and
  without it.
- Two simpler tries failed [measured, probe]: a box reserved below the
  net with only the lower neighbour ripped up ("Negotiated repair did
  not converge for net 8 within 10 rounds"); a box above with only the
  partner ripped up (the partner must come back to the same MMI; still
  `no_candidate`, residual 141.3 um).
- Limits of the spike: one circuit; the three nets were picked by hand,
  knowing who held the room.

Two points the survey left open, answered by arithmetic [supposed,
consistent with its counts]: the depths up to 30 um end as
`rejected_planning_failed` because a comb for 149.92 um under 30 um of
amplitude needs 7 U-turns and the net is allowed 5
(`max(1, 2*floor(120/40)-1)`, `_route_geometry_max_meander_bumps` in
`plm/meander_planning.py`); the upstream net fails at every depth
because its one allowed U-turn would need an amplitude of 83.5 um, over
the limit of 80.

### 1.3 The inserted length cannot go down on these circuits

[measured, probe, on `heater_s_mod`, `cascade_8_compact`,
`cascade_16_folded`; measured, M5, on all thirteen] A linear program
over the arrivals (every group and the outputs equal, extra length per
net not negative, no room considered) gives the least total extra
length that any assignment could reach with the routed lengths. On each
of the thirteen circuits it is the total the run inserts, to under
1e-6 um (4.2; for the three above: 25112.107, 7834.830 and
149763.024 um). Today's rule (latest arrival, shared delay upstream) is
already at the minimum. The formulation is this note's; no second,
independently derived one was computed.

So the goal of issue 40 "less inserted length ... for the same match"
has nothing to gain on these circuits from the matching. The length
falls only when the routing makes the longest paths shorter. What the
rework can gain is: circuits that fail today, fewer U-turns, less room
used, and a verdict that holds in the file.

### 1.4 What "good" means, measurably

The yardstick of note 0010, per case, with three quantities added
(marked new). `gds_length_errors` is a field note 0010 plans; it is not
in the code.

| quantity | read from | good |
|---|---|---|
| state | the run | matched; today two known cases are "routed and not matched" |
| measured spread of each group and of the outputs | the written GDS (note 0010, 3.3) | at most 2 nm on the paths of the file |
| `gds_length_errors` (planned) | the written GDS | 0 |
| `meander_inserted_um` | the report | equal to the least total of 1.3; it cannot be less |
| U-turns of all combs (new) | the plans of the drawn combs; the report entries of today count double (4.3) | not more than today on the thirteen (4.3); fewer where a deeper comb fits |
| area of the comb boxes (new) | the report | shown, not gated |
| smallest column pitch at which `cascade_16_folded_compact` matches (new, one number) | a sweep | 700 um or less; today 760 um |
| `plm_phase_s` | the run | not more than twice today's value on any of the thirteen |
| the same result for any order of the nets | the ninth case | matched |

---

## 2. ELITE, step by step

Sources: the paper (author's version, 7 pages) and the repository at
`85183b6`, both read for this note. The survey of issue 40 read the
paper separately and agrees with what is said of it here. What follows
adds what the code does where the paper is silent. All of it [read]
unless marked. A name in backticks in 2.1 is a name of ELITE's
repository, not of this one.

### 2.1 What ELITE's code really does

- **Grid.** Paths are lists of integer grid points. The pitch is 10 um
  in every case file. Nothing in the repository holds a coordinate in
  um or draws an arc. It contains no GDS writer (no match for nazca,
  gds, klayout); the paper's export is not published.
- **Radius.** `min_bend_radius_um: 10.0`, one pitch. The committed
  final paths hold stretches of one pitch between two bends: 4, 19, 58,
  24, 10, 21 and 88 per case [measured, probe: the reader of ELITE's
  paths; note 0010 says "4 to 88"]. Two arcs of 10 um need 20 um. These
  paths cannot be drawn with the stated radius.
- **How the deviation is measured.** `max_length_difference` is the
  largest minus the smallest Manhattan length of the group in grid
  units, corners sharp, plus a per-net constant for ODL6. No tolerance
  exists: the lengths are integers. In OPA4 all four nets measure 35
  against a target of 36; the reported difference is 0 because they are
  equal to each other.
- **Target.** An absolute `target_length` from the case file, not the
  longest path as in the paper. ODL6 gets one target per net, written
  by hand ("preserves the trusted geometry", its own note).
- **Room.** The room check is the paper's: free grid cells of the
  region against the summed deficit times 1.03. The region may grow
  into rows or columns that are entirely empty, up to the box of the
  case.
- **Diffuse** (pushing the other paths to the boundary) is tried only
  when detours in place fail. In the committed outputs six of seven
  cases are `all_paths_direct_detour_feasible`; only ODL6 needs the
  diffuse step [measured, probe: counted in ELITE's
  `outputs/*/02_detour/detour_metadata.json`].
- **Without room.** A candidate that fails is recorded. The best result
  that does not exceed the target is taken, also when it is short of it
  (`closest_not_exceed_target`). With no result at all: `RuntimeError`.
  The final padding writes `no_feasible_u_bend` or `partial` into a CSV
  and goes on. There is no verdict.
- **The last step of length** is a U-turn whose bridge is moved by half
  the deficit. BBA8B: five of eight nets are padded by half a pitch,
  and the final paths hold 10 points off the grid [measured, probe].
  This is the tip move of record 0019, in steps of 5 um.
- **Obstacles** are blocked grid points. The detour, the bend insertion
  and the padding check them. The lookup-table step is handed the paths
  only (`NativeLutOptimizer.optimize(paths)`); it checks against other
  paths, not against obstacles.
- **The lookup table** is taken only when it lowers the largest loss:
  in 3 of 7 cases (OPA4, ODL6, BBA8A; ELITE's `outputs/summary.csv`).
- **Bends.** Bends are inserted until every net of the group has the
  largest bend count, at constant Manhattan length. [supposed] This is
  more than a matter of loss for ELITE: a 90 degree arc is shorter than
  its sharp corner by `(2 - pi/2) r`, so equal Manhattan length gives
  equal drawn length only when the bend counts are equal. ODL6, where
  they differ by 2, is 4.29 um apart with arcs of 5 um [measured,
  record: note 0010, 4.3].

### 2.2 Each step against this router

This router routes all nets first, on a grid with obstacles, with bends
of one radius, and matches afterwards.

| ELITE step | fits here? | would replace | assumes what does not hold here | cannot do what this router must |
|---|---|---|---|---|
| 1. Matched nets routed first, the others around them | **No, as a rule.** In a cascade nearly every net is in a group; there are no "others". The idea behind it (the net that needs length gets its room before the others) is taken, as a step after the fact (3.2, the claim). | the order of the nets | the group and its target are known before routing | targets from the latest arrival through chains: a need is known only when everything upstream is routed |
| 2. A* on a Manhattan grid of one pitch, loss as cost | No. The kernel's search stays. | nothing | pitch equal to the radius; one wire per cell | eight headings, crossings, obstacles on a 2 um grid |
| 3. Detour region: a bundle of parallel paths that keep their order and enter and leave through the same two sides | **No.** A group here is two nets into one MMI from different places, or the outputs. [supposed; not counted on the thirteen] | nothing | bundles; no component inside the region | heaters and components inside the region |
| 4. Room check: free cells against the summed need, with slack | **Yes, in substance.** Know the room before planning, and say it when it is short. Here per net and per straight, because a comb needs a strip of a given length and depth, not a count of cells. | nothing; today no such number exists | any free cell is usable | the report "no room" with numbers (goal 1) |
| 5. More room by growing the region into empty rows | Partly: a deeper comb where the room is deep. Today's limit of 80 um stays a setting. | the list of depths | the region is a rectangle | obstacles |
| 6. Diffuse: push the other paths to the boundary | **The aim yes, the method no.** Here the others are routed nets among obstacles; they are moved by the kernel's rip-up and reroute, not by shifting. The spike of 1.2 did this once. | `no_candidate` as the end | paths can be shifted sideways freely | a neighbour that enters the same MMI cannot be pushed away (measured in 1.2) |
| 7. Spiral detour on the longest segment, again and again until the length is reached | **Yes: several pieces of extra length on one net.** The shape stays the comb, with every arc of the one radius. | "one net, one comb"; the split that is planned and refused | grid units; corners | the owner's rule of 2026-12-14: "Alle Bögen und Geraden müssen genau gleich sein" (record 0019) |
| 8. Lookup table: replace a piece by one of equal Manhattan length and fewer bends | **No.** With arcs counted, fewer bends is another length (8.58 um per bend at 10 um). The comb is solved in closed form; there is nothing to look up. | nothing | length ignores arcs | 2 nm |
| 9. Bend equalisation | **No as a step, yes as a number.** Here the length includes the arcs, so equal bends are not needed for equal length. The count is shown (1.4); what a bend costs in loss and phase is not measured (note 0010, 4.3). | nothing | see 2.1 | none |
| 10. Final padding by moving the bridge of a U-turn | **Already here**: the tip move of the grid closing (record 0019), in steps of 1 nm instead of 5 um. | nothing | half a pitch is fine | 2 nm |
| 11. The rest of the nets with rip-up and reroute by loss | Exists as the negotiated loop. | nothing | | |
| no room after all | ELITE accepts a short result in silence | | | "A result is correct or the run says it is not" (goal 1) |

In short. Integrating ELITE makes sense for three things: **know the
room before planning** (step 4), **several pieces of length on one
net** (step 7), and **give the net that needs length its room, moving
others** (steps 1 and 6, by other means). It does not make sense for
the grid model, the detour region, the lookup table and the bend
equalisation. ELITE has no answer for obstacles inside a region,
heaters, a tolerance, groups that share nets, or targets through chains
of components; these stay this router's own.

---

## 3. Three whole alternatives

Common to all three: the comb and its length formula
(`crates/router-core/src/meander/geometry.rs`) stay as they are. Groups
and targets are derived as today (non-goal of issue 40; 1.3 shows the
rule is at the minimum). The closing on the grid and the 2 nm stay
(record 0019; the owner on 2026-12-14: "Ich will die Toleranz nicht
vermindern", then "Wenn das Raster das nicht hergibt dann müssen wir
die Toleranz eben auf genau 2 ändern"). No slanted leg, no other
radius. The internal delays are the physical lengths (record
[0012](../adr/0012-the-internal-delay-is-the-physical-length.md)).

"The room report", "a claim" and every name of a slice in section 6 are
planned; none is in the code.

### 3.1 Alternative A: after routing only, with a planner that knows the room

- **Where length is planned:** after routing, as today.
- **Who owns the room:** the routing. The matching takes what is left.
- **The planner:**
  1. *Room first.* For every net that may take length (a requirement's
     own net and its upstream candidates), the kernel reads the free
     depth beside each straight, on both sides, and from it the largest
     extra length the net can take, in one comb and in several. This is
     the room report. It also names who holds the rest (which net,
     which obstacle).
  2. *The comb is chosen from the room.* For a requested length, over
     all straights and both sides: the fewest U-turns whose exact
     amplitude fits a free window. The list of depths and "left first"
     go.
  3. *Several combs on one net* when no single one fits: the length is
     divided over the free windows by what each can take (unequal
     parts, each at least the smallest comb of 24.83 um). A record
     carries a list of combs.
  4. *Order.* Requirements are placed in the order of their slack (room
     minus need), the tightest first. Where two places are equal for a
     net, it takes the one that no other open requirement can use. One
     pass with reservations replaces the selection pass and the final
     pass. The order no longer comes from the netlist.
  5. *The last nanometres:* the tip move of the grid closing (record
     0019), on one U-turn of any comb of the net.
- **Groups that depend on each other:** as today. The requirements and
  the upstream candidates come from the graph; a comb upstream serves
  every group behind it.
- **No room:** the run says so with the numbers of the room report: the
  group, the need, what each candidate could take, who holds the strip.
  It ends as an `ok=no` run, not as a traceback.
- **What stays of `crates/router-core/src/meander/`:** `geometry.rs`
  whole. Of `search.rs`: the strip and box checks and the free-segment
  search; the loop over depths and sides is replaced. Of `plan.rs`: the
  registration and the reservation; the two passes, the equal split and
  the edge-by-edge retry are replaced by the one ordered pass. Python's
  `plm/meander_planning.py` (2125 lines) loses its two-pass
  bookkeeping.
- **Cost:** medium. Kernel and the Python wrapper of one stage. No
  other stage changes.
- **Risk:** low. A comb of the thirteen may move where two requirements
  want the same room.
- **Removes:** `cascade_16_folded_compact` at 700 um [supposed from the
  measurement of 1.2: there a changed search alone matched it]. The gap
  "the final sequence does not plan and no edge needed a split"
  (`ARCHITECTURE.md` 2.17). The refused split (`B6-14`). The depth list
  in the binding (`B2-14`).
- **Does not remove:** `heater_s_mod` in netlist order. Room model:
  nothing fits on that net as routed.

### 3.2 Alternative B: A, and the matching may claim room back from the routing

- **Where length is planned:** after routing, with one way back into
  it.
- **Who owns the room:** the routing first. When the room report shows
  that a requirement cannot be met on any of its candidates, the
  matching makes a **claim**: the net that needs the length, the nets
  that hold the strip beside it (the room report names them), and its
  group partner. The routing stage rips these up and routes them again
  in one batch, the net that needs the length first; a box for the comb
  may be reserved against the others. Then the lengths are analysed
  again from scratch and the planner of A runs again.
- **Groups that depend on each other:** a reroute changes lengths, so
  every need is computed again after each round. Rounds are bounded
  (three, as `MAX_PASSES` of the detour pass). A round must lower the
  number of unmet requirements; if not, the run stops and reports, with
  the records of the last good round.
- **What it needs in the code:** the routing session must still be open
  when the matching runs (today it has ended). The matching becomes a
  caller of the one batch entry point (`ARCHITECTURE.md` section 10,
  invariant 4, counts three modules that call the binding; this is a
  fourth). The second way gets a name in `records/fallbacks.py` and is
  counted (`PURPOSE.md` section 6, rule 3).
  **Direction of 2026-12-15, not a decision:** "a fourth caller", here
  and in the consequences of record 0021, is met by one shared function
  and not by a fourth module that calls the binding. The detour pass and
  the crossing repair each carried their own copy of the same steps (rip
  up, pack, batch, record, correct the endpoints); a third copy for the
  claim would have been a third place to keep in step, and the copies
  had already lost a step together: a rerouted net that ends at a target
  fan-out anchor was recorded without the anchor's stub, 12 um short of
  its port on `multiportmmi_8x8`, and the verification did not see it.
  Since slice R6a the two passes call
  `routing/reroute.py::rip_up_and_reroute`, which appends the stub, and
  invariant 4 counts two modules that call the binding (the first
  routing and that function). The claim calls the same function; what
  the record asks for, that the matching reroutes through the one batch
  entry point, holds.
  **Limit, direction of 2026-12-15, not a decision:** "its group
  partner" is built as the other nets that enter the node the net
  enters. A net into an output of the circuit enters its node alone;
  its group is the group of the outputs, and the rule names none of
  the other outputs, because such a group can be sixteen nets and a
  claim is bounded at twelve. The claim says so per requirement
  (`partners_named`), as it says when the room of a net was not read
  (`room_read`), and the log line repeats both. The limit is not rare:
  the three ELITE cases that end routed and not matched with a claim
  (`elite_opa4`, `elite_odl6`, `elite_opa9`) all fail in the group of
  the outputs, so their claims hold the net and its holders only (3, 4
  and 5 nets). A spike outside the tree, 2026-12-15, routed those
  claims again and none of the three matched (unmet 1 to 1, 2 to 2,
  3 to 1 and then 1 to 1). Whether the other outputs in the claim
  would match them is not measured.
  **The rounds as built (slice R6d), directions of 2026-12-16, not
  decisions.** Where this section or record 0021 words it otherwise,
  the code does this:
  (1) *The matching calls no binding.* The rules of the rounds are
  `plm/claim_rounds.py::match_with_room_claims`, which is given the
  matching and the reroute as callables; the routing stage
  (`routing/api.py`) hands it the open session's `reroute`, which calls
  `rip_up_and_reroute`. The matching hands over the nets as a value.
  (2) *No net is routed "first".* The nets go into the batch in the
  claim's order (the net that needs the length, its holders, its
  partners). All six orders of the three nets of 1.2 gave the same
  routes [measured by the spike of 2026-12-15]; what repairs the case
  is that the net and its partner are routed again together once every
  other net lies.
  (3) *No box is reserved.* The kernel can close cells for every net,
  the claimed one too, and cannot give single cells back; the case does
  not need it.
  (4) *"With the records of the last good round"* is built as: the run
  ends by the failure of the last matching that was not worse than the
  one before it, with its analysis, its report and its claim, and the
  rounds added to its text. The kernel map is not restored after a
  failed round; the run ends there and draws nothing, so no layout can
  come from that state. A batch that does not route every net closes
  the session.
  (5) *A round whose nets all come back on their lines* ends the loop
  without another matching (it would be the same).
  (6) *No claim with crossings on.* A rerouted net with a crossing is
  not corrected at its ports (issue 224), and the cells a crossing
  repair closed stay closed in the open kernel. The log and the text
  of the failure say so. Every configuration with matching in the
  yardstick and the thirteen routes with crossings off.
  (7) *No field in the SUMMARY line.* The rounds are in the log (one
  line per round), in the count of the fallback `plm.room_claim`, in
  the text of a failure and as `room_claims` in `path_length_analysis`.
  A field would have moved every pinned SUMMARY text for a number that
  is 0 on every pinned circuit but one.
  (8) *The paragraph of the rounds stands after the planner's reasons*
  in the text of a failure, not before the advice: the text of the
  matching is made when it fails, before a round is made.
  (9) *The static map of the meander planning is built for every
  matching*, not once: a round is rare and the map is a small part of
  one.
  (10) *The setting* `--path-length-claim-rounds` (0 to 3) was 0 in
  slice R6d, so that no result moved with it; since slice R6e it is 3.
  Measured 2026-12-16 with the setting at 3, one run each:
  `heater_s_mod_netlist_order` makes one round of three nets (212.830
  to 190.000, 798.040 to 789.455, 1485.290 to 1516.705 um) and ends
  `ok=yes`, 26 groups, 0 over the tolerance, 25166.4 um of meander,
  measured spread 1.375 nm, the circuit and the lengths of the written
  file checked; `elite_opa4` and `elite_odl6` make one round whose nets
  come back on their lines; `elite_opa9` goes from 3 unmet to 1 in
  round 1 and its second round brings every line back; the three end
  routed and not matched as before.
- **Cost:** A plus a medium step in the routing interface.
- **Risk:** the loop may not settle on some circuit; the bound and the
  report hold that. The thirteen cannot move by it: none of them makes
  a claim (the count of the named fallback is 0 and is checked).
- **Removes:** both known failures. `heater_s_mod` in netlist order by
  the claim [measured once by the spike of 1.2, with the nets picked by
  hand]. This is the answer to the question issue 40 holds since
  2026-12-08, "what the router does when no meander candidate is
  found", and the content of the withdrawn decision 13
  (`docs/adr/EARLIER.md`).
- **Does not give:** the same routing for every net order. It repairs
  the case where the order costs the match.

### 3.3 Alternative C: length is planned before routing (ELITE's order, carried over)

- **Where length is planned:** both. Before routing, the needs are
  predicted from the port positions (shortest conceivable length of
  each net, arrivals through the graph). Nets with a predicted need are
  routed first, each with a box for its comb reserved against the
  others. After routing, the planner of A places the combs in the
  reserved boxes and closes on the grid.
- **Who owns the room:** the matching, from the start.
- **Groups that depend on each other:** by the prediction. A net routed
  longer than predicted changes the needs behind it; the reserved boxes
  then are too small or too large, and a round of B is needed anyway.
- **Cost:** large. The order of the nets and the reservation are new in
  the routing stage. Every one of the thirteen is routed differently
  and re-pinned.
- **Risk:** high. How good the prediction is, is not measured. In the
  measured failure a reserved box did not matter; the order did (1.2).
  Reserved room that is not used costs routing room on dense circuits.
- **Removes:** [supposed] both failures, by construction where the
  prediction holds.
- **What it has over B:** the room is never taken in the first place.

### 3.4 What could be a contribution beyond ELITE

To be shown by measurement before it is claimed (issue 40). Candidates,
with what each rests on:

1. **Length equal on the drawn curve to the grid of the file, checked
   in the written file.** ELITE matches Manhattan grid units; its
   committed paths cannot be drawn with its radius, and one of seven
   cases is 4.29 um apart once arcs are drawn (2.1). Here: 2 nm, one
   radius, read back from the GDS. Needs the rest of note 0010 (issue
   184).
2. **Groups from the circuit, through chains.** ELITE takes a list of
   nets and one target. Here the needs follow from the graph, delay is
   shared upstream, and the total inserted is at the minimum of the
   linear program on all thirteen (1.3, 4.2). To claim it: the linear
   program on the yardstick cases, and a second formulation of it.
3. **Room made among obstacles by rip-up and reroute, driven by a room
   report** (B), where ELITE shifts paths in an empty region and
   accepts a short result. To claim it: more than one case.
4. **A comparison on both sets:** the seven cases here (the yardstick),
   and this repository's circuits given to ELITE. The second half is
   not part of this design (note 0010 excludes it).

### 3.5 What was chosen

**B, built as A first.** The owner, on 2026-12-14, asked "Darf der
Abgleich Netze neu routen lassen, wenn der Platz fehlt? Ich empfehle
ja, als begrenzten Schritt.": "3. das macht sinn ja" (record
[0021](../adr/0021-the-matching-may-claim-room-back-from-the-routing.md)).

The reasons that were put with the recommendation:

- The two known failures have two different causes (1.2). A removes the
  first with no change outside the stage. Only a way back into the
  routing removes the second.
- A alone leaves the question of 2026-12-08 in issue 40 without an
  answer. C answers it at the price of re-routing everything, on a
  prediction that is not measured, when the one measured case was
  repaired by a reroute of three nets.
- B keeps the stage order of this router. It is a feature on the same
  router, and the thirteen stay as they are routed.
- From ELITE it takes what fits: the room check, several pieces on a
  net, room for the net that needs it.
- C stays in reserve. It is taken up only if the claims of B fail to
  settle on a yardstick case (section 4, M3).

On "who owns the room" (the case of `heater_s_mod` in netlist order):
in B the routing owns it until the matching shows a need it cannot
meet; then the need wins, and the routes that took the room are laid
again. The room is claimed back, not reserved ahead. The case is
weighed this way because the measured repair needed the order of three
nets and no reservation.

The record holds the choice. How a claim is bounded (three rounds,
which nets it takes, the named and counted fallback) is the design of
this note and may change with M2.

---

## 4. What must be measured before anything is built

| # | run | the number | what it decides | state |
|---|---|---|---|---|
| M1 | The room report as a probe (no change of behaviour) on `cascade_16_folded_compact` at 650, 700, 750 um and on the 8- and 12-mode folds at their failing pitches | per failing requirement: what its best candidate could take, against the need | Whether A alone reaches these. If room is short at some pitch, that pitch is a case for the claim of B, not for the search. | done in the room model (4.1); by a run with a changed search at 700 um only |
| M2 | The claim of 1.2 with the nets chosen by rule (the net, the holders of its strip, its partner), on `heater_s_mod` in netlist order and on one other order of its nets | `ok`, rounds needed, nets rerouted | Whether B's rule is enough, or whether a claim needs more (a reserved box, more nets). | the rule is built (slice R6c, `plm/room_claim.py`) and names on the netlist order the three nets that were picked by hand; a test holds it. The reroute by that rule is measured by a spike outside the tree only (2026-12-15, one round of three nets, no reservation): `ok=yes` on the netlist order, and on each of the 14 of 25 other orders (the reversed one and 24 shuffles) that fail today, after one round each. By the built rounds (slices R6d and R6e, 2026-12-16): `ok=yes` on the netlist order after one round of the same three nets, with the circuit and the lengths checked in the written file; the 25 other orders were not run again with the built rounds |
| M3 | The seven cases after ELITE, as they are today (slice 4 of note 0010) | state of each; for a failing one, the room report | The priority of "several combs on one net" (ODL6: six nets in 100 x 150 um), and whether any case fails where neither A nor B helps. That would open C. | done for the states and the room of each failing case (4.6); nothing after a change of the planner |
| M4 | `scripts/private_circuits_check.py` with matching on (`benchmarks/private/` was not read for this note) | circuits that end `no_candidate` today, and after A | How pressing each part is on the circuits that count. | not done |
| M5 | The linear program of 1.3 on the other ten circuits | least total against `meander_inserted_um` | Confirms that inserted length is not a goal of this rework. | done on all thirteen (4.2) |
| M6 | U-turns per circuit today | the sum | The base for "fewer U-turns". | done (4.3) |
| M7 | Time of the room report on `cascade_16_diagonal` | seconds against `plm_phase_s` 1.2 s | Whether it runs always or only on failure. | done for the probe, which is Python; says nothing on a kernel version (4.4) |

M1, M5, M6 and M7 were measured on 2026-12-14 on `main` at `b4511b92`
by probes outside the repository: each run calls the command line with
electrical routing off, `BROWSER=/bin/true` and no `--debug-svgs`; one
run per cell, three for M7; at most four runs at a time on one machine
of 16 cores. No file of the tree was changed. The column pitch of a
compact fold has no switch; the probes set
`FOLDED_COMPACT_COLUMN_PITCH_UM` of `benchmarks/cascade.py` (800.0 in
the tree) before the benchmark module is imported. That the pitch
arrives shows in the right edge of the layout: 8760.551 um at 700
against 9260.551 um at 800.

### 4.1 M1: the room probe on the compact folds

What the probe measures. It runs after the planner, on the centre lines
before the planning, and changes no result. Per net, per axis-parallel
straight of 50 um or more, per side: the free depth in cells of the
planning grid (2 um) up to the first blocked cell; blocked are static
cells, cells within 2 cells of any other centre line, and the boxes of
the planned meanders of other nets. From it "one comb" (the largest
extra length of a single comb on one straight, amplitude up to the
limit of 80 um) and "several combs" (the sum over all straights,
several combs per straight). It
looks at the requirements that did not plan, their own net and every
net of their candidates.

The sweep of the column pitch (the runs at 800 um are those of 4.2):

| circuit | pitch um | ok | groups | `meander_inserted_um` | requirements not planned | ends with |
|---|---|---|---|---|---|---|
| `cascade_8_folded_compact` | 800, 750, 700 | yes | 26 | 25066.4 | 0 | |
| `cascade_8_folded_compact` | 650, 620, 610 | yes | 26 | 24906.6 | 0 | |
| `cascade_8_folded_compact` | 600, 580, 560 | no | - | - | matching not reached | "No route found" for one net |
| `cascade_12_folded_compact` | 800, 750, 700 | yes | 42 | 74548.2 | 0 | |
| `cascade_12_folded_compact` | 650 | yes | 42 | 73794.8 | 0 | |
| `cascade_12_folded_compact` | 640, 630, 620, 610 | no | - | - | 2 of 46 (requested 73794.799, inserted 61065.224) | "Path-length matching failed", at most 6364.79 um |
| `cascade_12_folded_compact` | 600 | no | - | - | matching not reached | "No route found" for one net |
| `cascade_16_folded_compact` | 800 | yes | 58 | 149763.0 | 0 | |
| `cascade_16_folded_compact` | 750, 700 | no | - | - | 2 of 64 (requested 149763.024, inserted 130463.193) | at most 9649.92 um |
| `cascade_16_folded_compact` | 650 | no | - | - | 2 of 64 (requested 148050.789, inserted 128979.257) | at most 9535.77 um |

- The 8-mode fold has no pitch in the range run at which the matching
  fails: it matches down to 610 um, and from 600 um down the routing
  finds no way. There is no room number for it.
- The 12-mode fold fails in the matching at 610 to 640 um.
- Not run: 16 modes under 650 and between 750 and 800 um (record
  [0013](../adr/0013-the-benchmark-tables-take-the-physical-mmi-length.md)
  holds 760, 780 and 800 as clean); 12 modes between 640 and 650 and
  between 600 and 610 um; 8 modes between 600 and 610 um.

In each of the seven failing runs the same two requirements fail: the
nets into `gc_out_0` and `gc_out_1`. Their own nets, room model against
need, in um:

| runs | need | one comb | several combs | several, without the limit of 80 um |
|---|---|---|---|---|
| 16 modes, 650 | 9535.77 | 571.3 / 1142.7 | 975.8 / 1142.7 | 1295.8 / 2186.7 |
| 16 modes, 700 and 750 | 9649.92 | 571.3 / 1142.7 | 975.8 / 1142.7 | 1295.8 / 2186.7 |
| 12 modes, 610 to 640 | 6364.79 | 571.3 / 1142.7 | 975.8 / 1142.7 | 1295.8 / 2186.7 |

Both requirements have the same six candidates and the same best one
(largest ratio of "several combs" to the request, the smaller of its
two nets counting): in all seven runs the upstream candidate
`recursive_transparent_serial_upstream` on two nets, A and B. 16 modes:
A is `mmi_extra_1_o3_to_mmi_extra_26_o1`, B is
`heater_post_0_o2_to_heater_extra_13_o1`. 12 modes: A is
`mmi_extra_1_o3_to_mmi_extra_18_o1`, B is
`heater_post_0_o2_to_heater_extra_9_o1`. "Requested" is what the
planner gave the kernel per net (for B the need plus the 389.91 um B
already carries). In um:

| run | longest straight A / B | A: requested | A: one comb | A: several | B: requested | B: one comb | B: several | smallest ratio, several | smallest ratio, one comb | `failed_edge_index` |
|---|---|---|---|---|---|---|---|---|---|---|
| 16 modes, 650 | 5296 / 5930 | 9535.77 | 18853.8 | 19996.5 | 9925.68 | 13940.3 | 14997.5 | 1.51 | 1.40 | 1 |
| 16 modes, 700 | 5544 / 6180 | 9649.92 | 19710.8 | 20853.5 | 10039.82 | 14509.3 | 15661.3 | 1.56 | 1.45 | 1 |
| 16 modes, 750 | 5792 / 6430 | 9649.92 | 20567.8 | 21710.4 | 10039.82 | 15078.3 | 16230.3 | 1.62 | 1.50 | 1 |
| 12 modes, 610 | 3616 / 4250 | 6364.79 | 12854.9 | 13997.5 | 6754.70 | 9957.3 | 11014.5 | 1.63 | 1.47 | 1 |
| 12 modes, 620 | 3648 / 4280 | 6364.79 | 12854.9 | 13997.5 | 6754.70 | 9957.3 | 11109.3 | 1.64 | 1.47 | 1 |
| 12 modes, 630 | 3672 / 4310 | 6364.79 | 12997.7 | 14140.4 | 6754.70 | 10052.2 | 11204.2 | 1.66 | 1.49 | 1 |
| 12 modes, 640 | 3704 / 4340 | 6364.79 | 13140.5 | 14283.2 | 6754.70 | 10147.0 | 11299.0 | 1.67 | 1.50 | 1 |

- In all seven runs the room model has more room than requested on both
  nets of this candidate, also with one comb per net. The planner
  reports `no_candidate` at the second net (B). The counters the run
  prints with it, `candidate_runs=3, candidate_intervals=0,
  rejected_box_blocked=0, rejected_planning_failed=13`, are not those of
  B: see "What the kernel's room report shows" below.
- The other five candidates each have a net with 0 um in the room model
  (at 16 modes and 700 um, nets of 115.29 to 155.29 um), or the
  requirement's own net with 0.10 to 0.18 of the need.
- At 700 um, 16 modes, the room of A lies under its long straight (140
  to 180 um free) and that of B on the side towards A (best single
  comb: 305 U-turns at 56 um amplitude); on B's other side 30 um are
  free up to a static cell. So the two nets do not count the same strip
  in the model. Not looked at for the other six runs.

What M1 decides, and its doubts:

- In the room model all seven failing runs are cases for the search of
  A, none for the claim of B.
- **The room model is not the kernel.** "Room is there" means: in the
  model. That the kernel plans the two combs when the search is set
  otherwise was shown by a run at 700 um, 16 modes, only (right side,
  54 um; 1.2). For the other six runs no such run was made.
- The model does not subtract the meander a net already carries (B:
  389.91 um), and it does not know the requirements that would be
  planned after the one looked at. Each net is computed alone: two nets
  that need the same strip both count it.

What the kernel's room report shows at 700 um, 16 modes [measured, R1].
The report is read before the first meander is planned; the planner was
then asked for single nets on the same registration, by a script
outside the repository.

| net | longest straight um | U-turns allowed | asked um | one comb takes um | that comb | what keeps the comb from being deeper |
|---|---|---|---|---|---|---|
| A, right side | 5544 | 275 | 9649.92 | 19710.5 | 275 U-turns of 80 um | the limit of 80 um (without it: 43947.7 um, 275 U-turns of 167.82 um) |
| A, left side | 5544 | 275 | 9649.92 | 12168.9 | 255 U-turns of 56.12 um | B |
| B, right side | 6180 | 307 | 10039.82 | 14643.9 | 305 U-turns of 56.441 um | A |
| B, left side | 6180 | 307 | 10039.82 | 8846.4 | 305 U-turns of 37.495 um | a fixed obstacle |

"One comb takes" is the report's figure for one comb
(`one_comb_extra_um` per net, the longest of these rows): a length the
planner's acceptance step took, so one comb adds at least this, read
before any comb was planned. It is not the room "in one comb and in
several" of 3.1; what several combs add is not read.

- The kernel's numbers agree with the room model in size (A: 19710.5
  against 19710.8 um; B: 14643.9 against 14509.3 um). The room is
  there, by the planner's own checks: every length of the table was
  accepted by the step of the depth sweep that accepts a comb.
- **Why the planner fails at B.** Asked for B alone, it answers
  `no_candidate` with `candidate_runs=1, candidate_intervals=0,
  rejected_box_blocked=2, rejected_planning_failed=12`; the first
  rejection is `projected_strip_blocked_or_too_short` on the left side
  at a strip depth of 79.320 um for a stretch of 2850 um. That is the
  explanation of 1.2, now with the counters: at the depth 80 the comb
  of fewest U-turns has 141 of them at 79.29 um amplitude, and the
  planner rejects its strip on both sides of B (the two strip
  rejections; the room report's combs are 37.495 um deep on the left
  and 56.441 um on the right); at each of the twelve
  shallower depths no comb is formed at all (at 40 um the length needs
  319 U-turns, B is allowed 307). In the sequence A is planned first, on
  its right side with 135 U-turns, away from B; B fails there with the
  same counters, so A's comb is not what takes B's room.
- **The planner places the comb when the depth is right.** B alone,
  asked for its 10039.82 um under a limit of 56.441 um on the
  amplitude (the room report's), plans on the right side with 209
  U-turns. Asked for the room itself, 14643.904 um, it plans with 305
  U-turns; asked for 0.01 um more, it does not.
- **The counters quoted for B before were those of another candidate.**
  The message of a failed requirement carries the reason of the first
  candidate the kernel refused (`_first_failure_reason` in
  `plm/meander_planning.py`), not of the candidate that came nearest.
  Here the first candidate is `recursive_transparent_serial_upstream`
  on `mmi_extra_26_o3_to_heater_extra_21_o1` and
  `mmi_extra_26_o4_to_mmi_extra_34_o1`; its first net has a longest
  straight of 52.49 um and is allowed one U-turn, which by the comb's
  length adds at most 142.8 um at 80 um amplitude, so none of the 13
  depths forms a comb for 9649.92 um: `candidate_runs=3`,
  `rejected_planning_failed=13`, no strip looked at.
- The other candidates [measured, R1]: each has a net on which one comb
  takes 0 um (its longest straight is 32.49 or 36.49 um, under the
  50 um of the narrowest comb, or 52.49 um with a free depth of 0 um
  on both sides), or it is
  `mmi_extra_26_o4_to_mmi_extra_34_o1` with 1571.1 um (3723.1 um without
  the limit of 80 um), or the requirement's own net with 571.3 um
  (906.8 um without the limit).
- `heater_s_mod` in netlist order [measured, R1; held by
  `tests/e2e/test_the_matching_reports_the_room.py`]: the net that
  misses 149.92 um takes 0 um, with the limit and without. Its one
  straight of 120 um has 17.527 um free on the left, up to its group
  partner, and 16.473 um on the right, up to
  `MMI_B_1_LOWER_TO_MMI_EXTRA_2_LOWER_IN`; the smallest comb needs a
  strip of 21.032 um. The net of its upstream candidate has no straight
  over 32.493 um.
- Not measured with the kernel's report: the six other failing runs of
  the sweep.

### 4.2 M5: the linear program on all thirteen

The program: unknowns are the arrival per node, the extra length per
edge (not negative) and one common arrival of the outputs; per edge the
arrival at its target equals the arrival at its source plus the
internal delay of the source, the routed length and the extra length;
a node without an input arrives at 0; the sum of the extra lengths is
minimised. No room, no smallest comb, no tolerance. The inputs are the
node timings of the run's analysis. Solver: `scipy.optimize.linprog`,
method `highs`; status 0 ("Optimal") on all thirteen.

| circuit | nodes / edges / outputs | least total (program) um | the run um | pinned `meander_inserted_um` | edges with extra length in the program | nets with a comb in the run | nets on which the two differ by more than 0.001 um | largest difference on a net um |
|---|---|---|---|---|---|---|---|---|
| `heater_s_mod` | 63 / 81 / 8 | 25112.107 | 25112.107 | 25112.107 | 28 | 25 | 16 | 3606.548 |
| `cascade_8_compact` | 63 / 81 / 8 | 7834.830 | 7834.830 | 7834.83 | 28 | 25 | 16 | 1144.888 |
| `cascade_8_diagonal` | 63 / 81 / 8 | 7874.447 | 7874.447 | 7874.447 | 28 | 25 | 16 | 1150.548 |
| `cascade_8_folded` | 63 / 81 / 8 | 25066.447 | 25066.447 | 25066.447 | 28 | 25 | 16 | 3606.548 |
| `cascade_8_folded_compact` | 63 / 81 / 8 | 25066.447 | 25066.447 | 25066.447 | 28 | 25 | 16 | 3606.548 |
| `cascade_12_compact` | 99 / 129 / 12 | 20140.543 | 20140.543 | 20140.543 | 46 | 41 | 26 | 1877.037 |
| `cascade_12_diagonal` | 99 / 129 / 12 | 20516.182 | 20516.182 | 20516.182 | 46 | 41 | 26 | 1911.186 |
| `cascade_12_folded` | 99 / 129 / 12 | 74548.182 | 74548.182 | 74548.182 | 46 | 41 | 26 | 6823.186 |
| `cascade_12_folded_compact` | 99 / 129 / 12 | 74548.182 | 74548.182 | 74548.182 | 46 | 41 | 26 | 6823.186 |
| `cascade_16_compact` | 135 / 177 / 16 | 38303.448 | 38303.448 | 38303.448 | 64 | 57 | 36 | 2609.186 |
| `cascade_16_diagonal` | 135 / 177 / 16 | 39243.024 | 39243.024 | 39243.024 | 64 | 57 | 36 | 2671.825 |
| `cascade_16_folded` | 135 / 177 / 16 | 149763.024 | 149763.024 | 149763.024 | 64 | 57 | 36 | 10039.825 |
| `cascade_16_folded_compact` | 135 / 177 / 16 | 149763.024 | 149763.024 | 149763.024 | 64 | 57 | 36 | 10039.825 |

- On all thirteen the least total of the program equals the total of
  the run (booked and drawn), to under 1e-6 um. Every run ends
  `ok=yes`, `verifier_errors=0`, `plm_over_tolerance=0`. The three of
  1.3 give the numbers of the first probe again.
- The distribution over the nets is not the same: the program's
  solution puts extra length on 28 / 46 / 64 edges, the run draws 25 /
  41 / 57 combs, and on 16 / 26 / 36 nets the lengths differ. The sum
  is equal. So several distributions have the least sum [supposed: one
  solution of the solver was seen].
- No edge of the program's solution is under 24.83 um.

Doubts:

- **The formulation is this note's.** It assumes that every node with
  more than one input is a group and that all outputs arrive together
  (26 / 42 / 58 such nodes, the number of groups of the run). A second,
  independently derived program was not computed; the agreement of the
  sums to 1e-6 um is the only cross-check.
- Whether a distribution with the same sum and fewer combs than 25 /
  41 / 57 exists was not computed.

### 4.3 M6: U-turns per circuit today

Counted is the field `u_turns` of the kernel's plan (a comb has
`u_turns` + 1 legs) per comb the final pass puts on a net, taken in
memory at `_settle_requirements_with_final_plans` of
`plm/meander_planning.py`, which the probe wrapped at run time. A net
carries one meander. The same thirteen runs as in 4.2 (the compact
folds at 800 um, as pinned; `heater_s_mod` in module order).

| circuit | meanders (nets with a comb) | U-turns | most in one meander | mean per meander | left / right | sum over the report entries (all / without mirrored) |
|---|---|---|---|---|---|---|
| `heater_s_mod` | 25 | 491 | 117 | 19.6 | 18 / 7 | 788 / 603 |
| `cascade_8_compact` | 25 | 141 | 37 | 5.6 | 18 / 7 | 226 / 173 |
| `cascade_8_diagonal` | 25 | 141 | 37 | 5.6 | 18 / 7 | 226 / 173 |
| `cascade_8_folded` | 25 | 491 | 117 | 19.6 | 18 / 7 | 788 / 603 |
| `cascade_8_folded_compact` | 25 | 491 | 117 | 19.6 | 17 / 8 | 788 / 603 |
| `cascade_12_compact` | 41 | 329 | 61 | 8.0 | 30 / 11 | 498 / 385 |
| `cascade_12_diagonal` | 41 | 335 | 63 | 8.2 | 30 / 11 | 508 / 393 |
| `cascade_12_folded` | 41 | 1303 | 219 | 31.8 | 30 / 11 | 1962 / 1517 |
| `cascade_12_folded_compact` | 41 | 1303 | 219 | 31.8 | 29 / 12 | 1962 / 1517 |
| `cascade_16_compact` | 57 | 601 | 85 | 10.5 | 42 / 15 | 874 / 681 |
| `cascade_16_diagonal` | 57 | 613 | 87 | 10.8 | 42 / 15 | 892 / 695 |
| `cascade_16_folded` | 57 | 2473 | 321 | 43.4 | 42 / 15 | 3584 / 2789 |
| `cascade_16_folded_compact` | 57 | 2473 | 321 | 43.4 | 41 / 16 | 3584 / 2789 |

- Over the thirteen: 11185 U-turns in 517 meanders. The largest comb
  is on the net from `mmi_b_3` to `mmi_extra_13` (8 modes and
  `heater_s_mod`), from `mmi_b_5` to `mmi_extra_23` (12 modes) and from
  `mmi_b_7` to `mmi_extra_33` (16 modes).
- In every run the inserted length summed over the counted combs equals
  the report's total of physically inserted length; no comb lacks the
  field; no split was refused in the final pass.

Doubts:

- **Counting `u_turns` over the report entries counts double.** The
  report, and with it the meta information of the GDS, has one entry
  per requirement (28 / 46 / 64), each with the plan of its first drawn
  edge only, and mirrored entries repeat the plan; 6 / 10 / 14 entries
  have more than one drawn edge. The last column is that sum and is not
  the number of U-turns drawn. The yardstick column of 1.4 therefore
  needs a count per drawn comb, which the report does not give today.
- Counted in memory at the final pass; the written GDS files were not
  read back.

### 4.4 M7: time of the room probe on `cascade_16_diagonal`

`cascade_16_diagonal` matches; no requirement fails. So two forms,
three runs each: "on failure" (the probe as in M1, only requirements
that did not plan: 0 nets here, what is left is building the occupancy
from all 177 centre lines, the static cells and the meander boxes), and
"always" (all 64 requirements with their candidate nets, 101 nets).
Times taken inside the probe; seconds.

| form, run | nets looked at | building the occupancy | per net | probe in all | the planner alone | the run's routing phase |
|---|---|---|---|---|---|---|
| on failure, 1 | 0 | 4.248 | 0.000 | 4.445 | 1.481 | 18.766 |
| on failure, 2 | 0 | 4.303 | 0.000 | 4.527 | 1.501 | 20.198 |
| on failure, 3 | 0 | 4.343 | 0.000 | 4.534 | 1.438 | 18.736 |
| always, 1 | 101 | 3.218 | 870.107 | 873.517 | 1.047 | 12.362 |
| always, 2 | 101 | 4.267 | 872.448 | 876.890 | 1.469 | 19.778 |
| always, 3 | 101 | 4.321 | 873.160 | 877.653 | 1.505 | 19.623 |

- Against the pinned `plm_phase_s` of 1.196 s: the probe "on failure"
  takes 4.4 to 4.5 s, the probe "always" 874 to 878 s (8.6 s per net on
  average).
- All six runs end `ok=yes`, 58 groups, `meander_inserted_um=39243.0`;
  the probe does not change the result.

Doubts:

- **This is a Python probe under load, and no statement on a kernel
  version.** Its part per net is a dynamic computation per straight
  that grows faster than linearly with the length of the straight. The
  time of a room report in the kernel is not measured [supposed: the
  870 s are the time of this Python computation, not of the task].
- The first "always" run began alone; every other run shared the
  machine with two or three probe runs, and its times for routing and
  planner are about half again as large (19.6 to 20.2 s against 12.4 s;
  1.44 to 1.51 s against 1.05 s). No run without any load was made.

So M7 does not answer its question. The kernel's room report answers
it [measured, R1; one run each, the machine shared with one other
check]: for the 101 nets of the 64 requirements of
`cascade_16_diagonal` it takes 0.371 s (three calls: 0.371, 0.371,
0.370 s), in a matching phase of 1.583 s without it (`main` at
`fcacbff8`) and 1.839 s with it on the same machine (pinned
`plm_phase_s` in `docs/plm_baseline.json`: 1.604 s). On
`heater_s_mod`: 0.039 s for 45 nets, in a phase of 0.492 s without it
and 0.540 s with it. On `cascade_16_folded_compact` at 700 um:
0.136 s. That is under half of the matching phase, so by the threshold
of section 7 the room is read in every matching run.

What the cost grows with, for the slices that call the report more
often or on larger circuits (R2, R3). The first two were
timed by the review of the slice, by script, on 2026-12-15, and were
not repeated; the third is measured:

- **The holders.** Naming who holds a row of cells asks the open cells
  of every registered route once: about 37 ns per strip and route, so
  about 4 ms per net at 10,000 nets. An index of the routes by place
  would take the factor of the routes out.
- **The free depth has no cap.** It is searched to the first blocked
  row, by doubling and halving: 1.7 ms per net where 16 um are free,
  19 ms where 8000 um are free. Nothing reads a free depth beyond what
  the comb without the height limit uses; a cap would have to be a
  decision on what that comb is for.
- **The cells two routes share** are collected at every registration,
  also at the one of the final pass that reads no room; their order,
  which only the room report needs, is made per call of the report
  (17,432 cells in 0.4 ms on `cascade_16_diagonal`).

Where the rest of the time goes was not measured.

### 4.5 Left open, and of no weight for the choice

Left open by the survey of 2026-12-14, and not needed to choose between
the alternatives: why the router takes another way for one net in
netlist order, and which of the 31 swapped pairs of nets triggers it (a
matter of the routing; B repairs the effect); the run from the GDS
instead of the module (the same result with the nets as the GDS reader
names them);
dates of single sentences of the owner; the published version of the
paper; the row "250x4300" of its table. The two ways of building record
0018 have been answered since by record 0020: the stored points stay as
computed, and the rework books through `with_centerline` either way.

### 4.6 M3: the seven cases after ELITE, and the two known failures as cases

**How it was measured.** 2026-12-15, worktree at `98903444` (`main` with
pull request 193) with the nine cases of slice 4 of note 0010 on top (they
came into the tree with pull request 195); the kernel as built for that tree. The states: one run per case
through `scripts/results/plm_yardstick.sh` (the command line of a case
with its own `.toml`; a second run with `--path-length-matching false`
when the first is not `ok=yes`), nine at once on one workstation,
`BROWSER=/bin/true`, no `--debug-svgs`; the comparison ran twice more with
the same states. The state is read from exit code and `ok` only. The
room numbers: one further run per case by a probe outside the repository
that keeps the `MeanderInsertionReport` of the failing run (its `room`,
pull request 192) in the process; no file of the tree was changed for it.
The routing messages are read from the log of the first run. The
records of these runs lie outside the repository and are not kept.

"One comb" below is the largest extra length the room report gives for
one comb on the net as routed, within the height limit of 80 um; the
smallest comb adds 24.83 um and is 21.03 um deep. [measured] marks what a
run printed; [supposed] what is concluded from it and was not run.

| case | state | from the run [measured] |
|---|---|---|
| `elite_opa4` | routed, not matched | 1 of 3 requirements unmet. `net_1` needs 160.0 um; one comb 142.8 um (212.8 without the height limit). Its two straights (64 and 66 um) have free strips of 115 and 55, and 35 and 35 um, held by `net_0` and `net_2`; the combs they admit add 142.8, 92.8, 52.8, 52.8 um |
| `elite_opa9` | routed, not matched | 4 of 8 unmet, 1048.6 of 1857.2 um. `net_2`: 168.6 needed, one comb 158.3. `net_3`: 280.0 against 158.3 (a second straight admits 52.8). `net_4`: 320.0 against 263.8. `net_6`: 280.0 against 316.6. Every strip is 35 um deep (15 um on some) and held by the two bus neighbours. The run also took the counted fallback `plm.meander_split` |
| `elite_opa16` | not routed | fails at `net_8`, the ninth of 16: "Negotiated repair did not converge for net 9 within 10 rounds; 9 net(s) still unrouted". The same with matching off, without the obstacles, with a pin stub of 1 um, and with a clearance of 0.5 and 1.5 um (one run each) |
| `elite_odl6` | routed, not matched | 5 requirements. The run reports 220.0 um requested, of which 100.0 um are inserted (1 planned, on `net_4`) and 120.0 um unmatched (`net_2`, `net_3`, 60.0 um each); beside them it reports 40.0 um disregarded as `below_minimum_bump` (`net_0`, `net_1`, 20.0 um each), which the 220.0 um do not hold. Each of the four nets has one straight of 100 um with 15.0 um free on either side, held by its neighbours; no comb fits (room 0) |
| `elite_bba8a` | matched | 6 requirements planned, 1840.0 um, 26 U-turns, outputs within 0.233 nm in the file |
| `elite_bba8b` | not routed | fails at `net_2`, the third of 8: "No route found". The same with matching off and under the four variations of `elite_opa16` |
| `elite_bba14` | matched | 12 requirements planned, 6720.0 um, 96 U-turns, outputs within 0.466 nm |
| `cascade_16_folded_compact_700` | routed, not matched | 2 of 64 unmet, 19299.8 of 149763.0 um: the two nets into the outputs need 9649.9 um each, one comb 571.3 and 1142.6 um (906.9 and 1829.7 without the limit); upstream `mmi_extra_1_o3_to_mmi_extra_26_o1` has 19710.5 um of room. As 1.2 |
| `heater_s_mod_netlist_order` | routed, not matched | 1 of 28 unmet: `heater_post_1_to_mmi_extra_0_lower_in` needs 149.92 um; room 0: 17.53 um free on the left (held by `mmi_b_0_lower_to_mmi_extra_0_upper_in`), 16.47 um on the right (held by `mmi_b_1_lower_to_mmi_extra_2_lower_in`). As 1.2 |

**What it says for the alternatives.** A net of a case after ELITE runs
from pin to pin and has no upstream net: a requirement can only be met on
its own net.

- **Failures of the search, for A** [supposed, from the room numbers]:
  `net_6` of `elite_opa9` (room over need in one comb, and the search
  does not find it); `net_1` of `elite_opa4`, if several combs on one
  net are built (142.8 + 52.8 um on two straights against 160.0 um; one
  comb suffices only above the height limit); the eighth case (as 1.2).
  That a requested length is met exactly by the combs the room admits was
  not run.
- **Room is short on the net as routed, for the claim of B at the
  earliest** [measured that it is short; supposed that a claim helps]:
  `net_2`, `net_3` and `net_4` of `elite_opa9` (need over the sum the
  report gives: 168.6 against 158.3; 280.0 against 158.3 + 52.8; 320.0
  against 263.8) and the ninth case. On `elite_opa9` the holders are the
  bus neighbours, which carry requirements themselves; whether three
  rounds of claims settle there was not run.
- **`elite_odl6` is the case section 4 asks about.** "Several combs on
  one net" does not help it: no strip admits one comb, so none admits
  two. A claim would have to widen a bus of six nets in a box of 100 by
  150 um from 15 um to at least 21.03 um beside a straight, on two nets.
  And two requirements of 20 um are under the smallest comb of 24.83 um:
  neither A nor B draws them; today they are disregarded and the run
  fails on the other two. ELITE meets this case by routing the length.
  [supposed] This is the one case where neither
  A nor B is seen to help, and so the one that speaks for C or for a way
  to take a short length in the routing; it is one small case.
- **`elite_opa16` and `elite_bba8b` say nothing on the matching.** They
  fail in the routing, with matching off as well. They are a finding on
  the routing of dense buses between facing pin rows, outside this note;
  as yardstick cases they stay pinned `not routed`.
- **Priority of "several combs on one net"** [supposed]: it decides one
  requirement of nine cases (`net_1` of `elite_opa4`), and is not what
  `elite_odl6` lacks.

**Not measured.** Any of the above after a change of the planner; M2 and
M4; a second run of the room probe; the cases under the `discover` and
`tiles` configurations beyond the logic harness, where the states are the
same.

**After slice R2** [measured 2026-12-15, one run per case through
`scripts/results/plm_yardstick.sh`, the tree of the re-pin of case 8].
The table above is the morning before the slice and stays as it was
measured. Against it: `cascade_16_folded_compact_700` is matched (58
groups, 149763.036 um, 2255 U-turns). On `elite_opa9` the requirement of
`net_6` (280 um) is planned, with 11 U-turns, so 5 of 8 are planned and
three stay unmet: `net_2` 168.585 um, `net_3` 280 um, `net_4` 320 um;
the run no longer takes `plm.meander_split`. The other seven cases are
in the same state.

---

## 5. How the rest of note 0010 fits

The rest of the yardstick is held by
[issue 184](https://github.com/hibenj/TUMPhotonicRouter/issues/184);
drawing the polygons from the grid points (record 0020) by
[issue 183](https://github.com/hibenj/TUMPhotonicRouter/issues/183),
which this rework does not need.

**Before the rework**, in this order:

1. The grid closing (record 0019): booked length on the grid, closing,
   2 nm. The rework builds on its closing pass.
2. The `PATH` layer and the length from the path (rest of slice 1a,
   issue 184 item 1). Without it the file is read from polygon sides,
   38 nm uncertain on the longest net, and the check cannot hold 2 nm
   (note 0010, 3.1a).
3. The check of the written GDS in every matching run (slice 2, issue
   184 item 2). Reason: record
   [0014](../adr/0014-a-pinned-result-may-move-when-the-verification-holds.md)
   lets a result move "wenn unsere verifikation gut ist". The rework
   moves combs. The check is that verification; it must exist first.
4. The measured spread in the gate (slice 3, issue 184 item 3).
5. The nine yardstick cases and their table (slices 4 and 5, issue 184
   items 4 and 5), with the new quantities of 1.4. Reason: the two
   known failures are cases eight and nine; each slice of the rework is
   then a re-pin of a state with its reason (record
   [0017](../adr/0017-the-yardstick-cases-have-a-table-of-their-own.md)).
   M3 comes out of this for free.

**With the rework:** the check and the `PATH` layer must take a net
with several combs (slice R4 below).
**After:** nothing of note 0010.

If the rework is wanted sooner: R1 (the room report) changes no result
and can go before steps 2 to 5. R2 and later should not.

---

## 6. Slices

One change per pull request. "The thirteen" are the rows of
`docs/plm_baseline.json`. The 27 paper cells run with matching off; no
slice touches their path, and `scripts/results/gate_short.sh` shows it
in each. "Case 8" and "case 9" are the eighth and ninth yardstick case
of note 0010 (4.4a, 4.4b); both are in the tree since pull request 195,
with their states pinned in `docs/plm_yardstick.json`.

| # | change | verifies | pinned numbers it may move |
|---|---|---|---|
| R1 | **The room report.** The kernel computes, per requirement and candidate net, the largest extra length it can take and who holds the rest. It goes into the meander report and into the failure message. No plan changes. Its time is measured against `plm_phase_s` (4.4). **Built 2026-12-15 for one comb per net:** the kernel's report (`registered_room`) and the entry `room` of the meander report are in the tree, the cases 8 and 9 were read with it (4.1) and the time is measured (4.4). Its figure is `one_comb_extra_um`: a length one comb adds at least, by the planner's own acceptance step, read before any comb is planned. **The message, built 2026-12-15:** a failed matching says per requirement without a plan the group, the need, and per way the planner tried what was asked of each net, that one comb adds "at least" so much to it, each strip by the two ends of its straight and who holds it; where the height limit is the bound, what was read without it (`plm/matching_failure.py`). The ways are those the planner's call held (a requirement without a recorded way gets none); they stand by how close one comb per net comes to what was asked, and each ends with what its figures come to. The text says what the figure is and does not say that there is no room: at 700 um the planner tried six ways for each output, and in the one that stands first both nets read enough (`mmi_extra_1_o3_to_mmi_extra_26_o1` 19710.5 um in one comb against 9649.92 um asked, `heater_post_0_o2_to_heater_extra_13_o1` 14643.9 um against 10039.83 um), and the plan fails. The text promises nothing of a higher height limit and does not advise one: with the limit set to each height read without it (121.941, 122.941, 167.816, 177.816 um) the run at 700 um still fails, and at the first two the group `mmi_extra_24` fails as well, which matched at 80 um [measured, R1b: one run per height]. The cause is the planner's list of heights (the limit, then a fixed list of lower ones, `ARCHITECTURE.md` 2.13): a limit above a strip's free depth leaves that strip the highest of the lower ones, 40 um on that day, as its highest try. That is R2's subject (an exact amplitude within the limit), not the message's. The closing advice names what a user of the tool can change: the placement of the components a named net connects, the order of the nets (1.2), a larger chip or pitch, or the declaration of the group as unmatched. The text is bounded (3 requirements, the 3 closest ways of each, 2 strips of a net; the rest counted), gives the planner's own reason last and names the file with the whole report. **Not built:** what several combs add to a net (the "in several" of 3.1; R3's slack needs it or a decision to do without). | unit tests on built strips; case 8 shows room over need on the candidate that fails; case 9 shows 0 and names the two nets | none |
| R1b | **A failed matching ends as an `ok=no` run:** SUMMARY with its matching fields, the report, no traceback. **Built 2026-12-15:** the acceptance raises `MatchingFailedError` before the layout is drawn, as before; the run counts `plm_groups` and `plm_over_tolerance` (the groups the acceptance failed), writes what the layout's info would have carried to `build/verification/<benchmark>_failed_matching.json`, prints the SUMMARY line with `ok=no` and ends with exit code 1 and the text of the failure. No GDS is written (`ARCHITECTURE.md` 2.17: the failure ends the run before the layout is drawn), and `meander_inserted_um` stays `-`; the text says that this run wrote no layout and names the routed GDS of an earlier run when one lies in its place. An error of the reporting is a warning and the run ends by the failure all the same. The report file is removed at the start of the next run with matching, so it does not lie beside a later result, and `scripts/results/run_and_archive.sh` archives it. Open beside it, as question 5 of section 7: the group of the outputs is none of the groups `plm_groups` counts, in a run that passes too; the pinned rows hold that number. | the forced-failure test (`tests/test_path_length_flow.py`), the tests of the end (`tests/test_failed_matching_end.py`); case 9 (`tests/e2e/test_the_matching_reports_the_room.py`) | none; tests of the SUMMARY text |
| R2 | **The comb is chosen from the room:** fewest U-turns whose exact amplitude fits, over all straights and both sides. The depth list leaves the binding. Built so that a requirement that plans today keeps its comb unless a deeper one with fewer U-turns fits. **Built 2026-12-15.** For a length on a net every number of U-turns the net is allowed has one amplitude; the search (`CombSearch` in `crates/router-core/src/meander/search.rs`) tries those within the height limit from the fewest U-turns, the deepest comb, to the most, each on the straights longest first and left before right, and takes the first place that plans. Every comb is checked beside every straight and side by the strip check; the search reads nothing from the room report (a first build left out the combs deeper than the free depth of a side, which changed no comb on the thirteen and on the nine cases and was taken out before the merge; without it the meander planning of `cascade_16_folded` took 1.75 to 1.77 s where it took 1.66 to 1.69 s, three runs each). The order of a comb's places is the one the list had, so a comb that planned at the limit is kept, and where the list went on to 40 um the search now stops at the first deeper comb that fits. The list of depths and the argument `box_depths_um` are gone from the binding and from the kernel. The search is still run per endpoint inset, the largest first: fewest U-turns holds within one inset. Measured [measured, R2]: on each of the thirteen the verdict, nets, groups, over-tolerance, `meander_inserted_um` (to 0.001 um) and the two spreads of the groups are what they were; `gds_length_um` moves by 0.006 to 0.978 um (the most on the two 16-mode folds, 311527.170 to 311526.193 um) and the spread of the outputs on nine circuits, all within 2 nm (the largest is 1.968 nm on `cascade_16_compact`, where it was 1.919 nm), re-pinned in `docs/plm_baseline.json` with the table in `docs/reproduction/PLM.md`; no net has more U-turns, one or two nets per circuit have fewer (the nets of the largest combs of 4.3 and, on the folds and `heater_s_mod`, one more; now 54 to 56 um deep where they were under 40 um), 10087 U-turns in all where there were 11185 (per circuit, in the order of 4.3: 411, 129, 129, 411, 411, 309, 313, 1155, 1155, 571, 583, 2255, 2255); on the three compact folds that comb changed from the right side to the left. The matching phase took 0.57 to 2.13 s where it took 0.56 to 2.14 s under the same load. Case 8 matches (1.2). Case 9 fails as before, with the same residual. | kernel tests; the thirteen: verdict, nets, groups, over-tolerance unchanged, `meander_inserted_um` unchanged to 0.01 um, U-turns not more per net (counted per drawn comb, 4.3); case 8 expected to flip to matched (`tests/e2e/test_the_comb_is_chosen_from_the_room.py`) | `gds_length_um` of the thirteen (area by width follows a comb; expected under 1 um); the two spreads (within 2 nm). Shown before and after (`docs/reproduction/PLM.md`). Case 8 is re-pinned as matched in `docs/plm_yardstick.json` (state, `rc` 0, `ok` yes, `plm_over_tolerance` 0, its compared numbers) and in `tests/baselines/logic_findings.json`, and it leaves `KNOWN_ERRORS`. On `elite_opa9` no pinned number of the yardstick moved (still routed and not matched, 0 groups, 1 over tolerance); its run plans five of eight requirements where it planned four (`net_6`, 280 um), three stay unmet (`net_2` 168.59, `net_3` 280, `net_4` 320 um), and the two notes `fallback.plm.meander_split` leave its logic findings. |
| R3 | **One ordered pass:** tightest requirement first, contested room last; the selection pass, the final pass and the edge-by-edge retry go. **Built 2026-12-15.** One kernel function (`plan_registered_requirements_in_order` in `crates/router-core/src/meander/plan.rs`, one binding `plan_in_order`) reads the room once, takes the requirements by slack (least first, then the larger need, then what names the net, the place in the list only for a full tie), reserves each comb for what follows, and plans a net that is asked again for its total with its own comb left out. A place whose strip is held by a net that still waits for a comb (a net in a way of a requirement not yet taken, or a later net of the same bundle) is tried after the other places of the same number of U-turns. The same-edge split is not asked for and its kernel code is removed with the two passes, its fallback key with it. **Slack is read from one comb per net (direction of 2026-12-15, not a decision):** several combs on one net are R4, and until then a net with two places reads as free as its better place, so a net that needs more and has a second place with more U-turns is taken before a net that has the one place only, and can take it. **Three points as they are.** (1) The gap of `ARCHITECTURE.md` 2.17 is closed by construction: each requirement takes its own endpoint inset, so no sequence at one inset is left to fail; no request that reached the gap is known, so no test fails before and passes after. (2) The test of two nets and one gap is a built pattern, not case 8: case 8 matches since R2 and its combs do not depend on the order. (3) The order moves nothing on the thirteen [measured 2026-12-15, one run each]: with the pass alone every comb of the thirteen and of the nine lies where it lay, U-turn for U-turn. The contested rule moves 92 combs on the twenty circuits run (1 to 12 per circuit, each to another place of the same number of U-turns), makes no requirement plan that did not, and gives no net more U-turns; `gds_length_um` of `cascade_12_compact` reads 124965.813 where it read 124965.812, the other fields are equal. | the thirteen as in R2; a test with two nets that want one gap (the pattern of case 8); the gap of `ARCHITECTURE.md` 2.17 closed | none moved |
| R4 | **Several combs on one net:** the record carries a list; the length is divided into unequal parts by room, designed anew (the equal same-edge split went with R3); the closing pass, the harness statements on legs, the GDS check and the `PATH` layer take the list; its fallback key gets a name that says what was taken (issue 40, second comment of 2026-12-08). | a test that forces two combs; the fallback test; the thirteen unchanged (none needs it today) | none expected; a move is shown |
| R5 | **One interface for "add this length to this net"**, the comb its first strategy, registered in one place. | the test of `PURPOSE.md` goal 5: a stand-in strategy added by one file and one registration | none |
| R6 | **The claim** (record 0021): the session stays open through the matching; the matching hands a claim to the routing; bounded rounds; a named, counted fallback. **Built 2026-12-15 in three slices that move no result:** R6a, one function rips nets up and routes them again (3.2); R6b, the session stays open through the matching and is closed before a route is drawn; R6c, the rule names the claim (the planner keeps the slack of a requirement without a plan, the room report gives a holder that is a net by its key, the failure carries the claim and the report of a failed matching writes it as `room_claim`). **R6d, built 2026-12-16, moves no result either:** the rounds (`plm/claim_rounds.py`) with the reroute through the open session (`RouteNetsRustSession.reroute`), the fallback `plm.room_claim` and the setting `--path-length-claim-rounds` (0 to 3), which is 0, off; with it at 3 case 9 matches after one round of three nets (3.2 lists where the build parts from the wording of this note and of record 0021). **R6e, built 2026-12-16:** the setting is 3 by default. Case 9 is pinned as `matched` in `docs/plm_yardstick.json` (26 groups, 0 over the tolerance, 25166.354 um of meander, `gds_length_um` 70369.033, measured spreads 0.967 and 1.375 nm) and leaves `KNOWN_ERRORS`; in `tests/baselines/logic_findings.json` its three configurations lose `flow.run_failed` and gain the notes of a matched run and `fallback.plm.room_claim` 1, and `elite_opa4`, `elite_odl6` (1 each) and `elite_opa9` (2) gain that note, their state and every number of the yardstick as before. On `elite_opa9` one requirement stays unmet where three did. The other seven yardstick cases, the thirteen of `docs/plm_baseline.json` and the nine cells of the short gate are what they were; a test holds that no required cell has the note. **R6 is built.** Not built of it: a box reserved for the comb, the other outputs as partners of a net into an output, a claim with crossings on. | case 9 flips to matched; a forced test; on the thirteen the fallback count is 0, so nothing can move; invariant 4 and its test name the fourth caller | none of the thirteen; case 9 re-pinned |
| R7 | **Close:** `ARCHITECTURE.md` 2.13 and 2.17, the note marked implemented, the sweep of the compact fold run again. | the sweep | none, unless the pitch is moved (section 7, question 3) |

Not a slice now, and why: an assignment of the delay that takes the
room into account (the linear program with the room as upper bounds)
would replace the upstream candidates found by structure. Today's rule
is at the minimum and found the right nets in case 8; it is built only
if a yardstick case shows a need that has room elsewhere in the graph
and not on its candidates.

---

## 7. Open questions

### For the owner

1. **May the matching route nets again when the room is short?**
   Answered on 2026-12-14: yes, as a claim with bounded rounds, only
   when a requirement cannot be met (B). Record
   [0021](../adr/0021-the-matching-may-claim-room-back-from-the-routing.md)
   holds the question, the three alternatives and the owner's words.
   This is the question of the withdrawn decision 13
   (`docs/adr/EARLIER.md`; issue 40, comment of 2026-12-08: "Whether a
   reroute is the answer is decided here").
2. **What counts as "worse" for a matched circuit?** Record 0014 sends
   a worse result to the owner; for matching, the reading of its author
   names only crossings and length. Proposed order: the verdict; then
   `meander_inserted_um`; then the number of U-turns. Room used is
   shown and not judged. The other option is to leave the reading as it
   is.
   Recommended: the proposed order.
3. **The column pitch of the compact fold.** Record 0013 chose 800 um
   because 700 failed. Since R2 the 16-mode fold matches at 700
   [measured, R2]; no other pitch was run again.
   (a) Keep 800 pinned and hold 700 as the yardstick case.
   (b) Go back to the smallest pitch that matches plus 40 um, after the
   sweep.
   Recommended: (a) until the sweep of R7 is in, then (b) put again
   with its numbers.
4. **Which contribution to aim at** (3.4)? Nothing has to be decided
   before R1. It decides what is measured along the way: for 2 the
   linear program on every case, for 3 more cases that need a claim.
   Recommended: 1 and 2 first; they rest on what is nearly built.
5. **What do `plm_groups` and `plm_over_tolerance` count?** Open since
   slice R1b. `plm_groups` counts the matching groups and not the group
   of the matched outputs (`output_arrivals`), in every run; the pinned
   rows of `docs/plm_baseline.json` hold that number. In a run that
   passes, `plm_over_tolerance` counts those of the counted groups that
   stay unequal, so the outputs are in neither field. In a run whose
   matching fails it counts the groups the acceptance failed, the
   outputs among them, so that `ok=no` does not stand beside a 0; it
   can then be larger than `plm_groups` (at 700 um:
   `plm_groups=58 plm_over_tolerance=1`, failed on the outputs alone
   [measured, R1b]). The two readings are written where the fields are
   explained (`docs/USER_GUIDE.md` section 3,
   `scripts/results/plm_table.py`).
   (a) Leave it: two readings, documented.
   (b) Count the group of the outputs in both fields of every run that
   matches its outputs; one reading, and the pinned rows of such runs
   move by one group.
   (c) Give the outputs a field of their own and keep the two fields
   for the matching groups; a failed run then shows a 0 beside `ok=no`
   when only the outputs failed, and the new field says why.
   Recommended: (b) together with the next change that moves the
   pinned rows anyway; until then (a) stands.

### Taken as a default, open to a word

- Groups and targets are derived as today. No target is raised except
  by today's lift for a need under the smallest comb.
- The comb is the only shape. Every arc has the bend radius, every leg
  is axis-parallel.
- The limit of 80 um on the amplitude stays a setting; within it the
  amplitude is exact, not from a list.
- Fewest U-turns is what the search minimises for one net; it is not
  equalised within a group. The count is a column of the yardstick, not
  a gate.
- The room report runs in every matching run if it costs under half of
  today's `plm_phase_s`; otherwise only on failure. M7 did not settle
  this; measured on the kernel's report in R1 (4.4), it costs 0.04 to
  0.37 s, under a third of the phase, and runs in every matching run.
- A claim rips up the net, the holders of its strip and its group
  partner; three rounds at most; a round that does not lower the unmet
  count ends the run with a report.
- A failed matching ends as an `ok=no` run with a report, not as a
  traceback (R1b).
- The decisions of the planner stay in the kernel (invariant 8); Python
  builds the request and books the result.
- Matching together with planned crossings (earlier decision 10) is not
  part of this rework.
- No heater and no component is ever moved by a claim; they are fixed
  cells of the room.
- The lookup table and the bend equalisation of ELITE are not built.
- No line of ELITE's code is taken over; the three ideas are built on
  the kernel's own planner.

---

## 8. What this note rests on that was not verified

- The room model is the probe's and coarse. Its statements "0 um on
  this net" and "far more than the need on that net" are safe in size;
  a number near the need would not be. The smallest ratio of room to
  request in M1 is 1.40.
- The explanation of why case 8 fails at its second net was arithmetic
  on code that was read. It is measured since R1 at 700 um, 16 modes
  (4.1): the kernel's room report and the planner's counters for that
  net alone agree with it. For the six other failing runs of M1 it
  still rests on the room model.
- That a changed search alone matches a fold was shown by a run at
  700 um, 16 modes, only; for the six other failing runs of M1 it rests
  on the room model.
- The claim was run on one circuit, with the nets picked by hand.
- The linear program ran on all thirteen circuits in one formulation,
  which is this note's (4.2). It did not run on a yardstick case.
- The U-turns of 4.3 were counted in memory, not in the written files.
- M7 timed a Python probe under load. The kernel's room report was
  timed in R1 (4.4) with one run per circuit on a machine that another
  check shared; no run without load was made.
- The room report's length is a lower bound where the acceptance step
  refuses the longest comb the report asks for: a comb with fewer
  U-turns at the same depth is then not asked for. On `heater_s_mod`
  and `cascade_16_diagonal` no comb was refused [measured, R1]; how
  often it happens elsewhere is not known.
- Until slice R2 the search did not find every comb the report names,
  also off the folded circuits: `tests/test_meander_room.py` holds a
  straight with 13.5 um free on both sides under a limit of 20 um, where
  the report's comb is accepted and the search answered `no_candidate`;
  since R2 it places that comb. That the changed search matches the six
  other failing runs of M1 is not measured.
- The statements marked [measured, survey] were taken as written,
  except where the case was run again (the two failures) or the code
  named here was read (`default_meander_box_depths_um`, `at_depth`,
  `plan_fill_box_multi_bump_footprint`, `routing/api.py`,
  `routing/detour_pass.py`, `routing/session.py`).
- `benchmarks/private/` was not read. No ELITE case was routed here.
