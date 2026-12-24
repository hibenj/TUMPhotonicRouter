# 0013: A rollback takes back all a commit added

Status: **built, 2026-12-24: both slices of section 7. The second
slice is record 0027 (`docs/adr/`).**
It moves five pinned lengths and the pinned count of search attempts
(section 5). Written from the logic pass of
issue 239 (`docs/reviews/2026-12-23-logic-pass.md`, step 3).

## 1. Context

A route that is committed to the obstacle map is finished by
`finish_committed_route` (`crates/router-core/src/engine/search_calls.rs`):
its centre line is recorded, its long-straight congestion marks and its
history are added (`add_post_commit_guidance_for_route`), and then its
crossings are judged on the realised geometry. When that judgement
refuses the route, `rollback_committed_route` (`engine/commit.rs`) takes
back the route, the centre line and the crossing events. It does not
take back the marks or the history: they stay on the map for a route
that no net has.

What follows from that today, on `benes_8x8` (run, `main` at
`d99fbb29`, `--set router.diagnostics.native_repair_diag=true`):

```text
net=19 kind=plain        expanded=0       outcome=failed
       error="Illegal realized crossing: net 19 intersects net 18
              at (1892.507, 442.144) (not_perpendicular)"
net=19 kind=plain_retry  expanded=510212  outcome=routed
```

The first try is a simple route (`search/astar/simple_route.rs`) that
its cells allow and the realised geometry refuses. The simple route
refuses every cell with a congestion mark, so in the second try, which
is the same call, it is blocked by the marks the first try left, and
the kernel runs. The rule of the negotiation loop "a net that has not
failed gets a second try" works through what the rollback forgets, and
the kernel then searches on a map that prices a route nobody has. The
marks and the history stay for every later net too.

## 2. Goals and non-goals

Goals (`docs/PURPOSE.md` section 4, a result that can be explained):

- A route that the judgement after its commit refuses leaves no
  congestion mark and no history on the map.
- A simple route that cannot be kept is followed by the search in the
  same call, and the code says so.

Non-goals:

- The marks and the history of a route that was kept and is ripped
  later stay, as today. History is meant to outlive a rip-up; whether
  the long-straight marks should is a question of the logic pass
  (step 3, measurement 4) and is not decided here.
- The second try of a net that has not failed, and its budget
  (`router.negotiation.budget_first`), stay in this slice. Slice 2
  removes them if the counts allow (section 7).
- The simple route keeps its own rule of what is legal.

## 3. Design

Two changes in the kernel, no new interface:

1. `finish_committed_route` adds the marks and the history after the
   crossings are judged, so only a route that stays marks the map. The
   same order in the committing endpoint correction
   (`engine/endpoint_correction.rs`), which has the same sequence.
2. `commit_simple_probe` treats a simple route that
   `finish_committed_route` refuses as "no simple route": the call goes
   on to the discover crossing search and the ordinary search, as it
   does when no candidate is legal. When those searches fail too, the
   error of the call ends with the reason of the refusal ("...; the
   simple route was refused before: Illegal realized crossing: ..."),
   so the diagnostics that read the root cause from that text
   (`records/grid_geometry.py`) still find it.

The code of the negotiation loop is unchanged. What changes in a run:
the net that had a refused simple route is routed by the kernel in its
first try, not its second, and neither it nor any later net pays for
marks along the refused line. The fall-through holds for every plain
call, not only the first try: the attempt after a rip-up
(`negotiation/attempt.rs`), the two searches of a braid pass
(`negotiation/braid.rs`, under the braid budget) and the single-net
call of the Python binding. There a refused simple route ended the call
before and is followed by a search now, so a braid pass can keep a swap
it gave up before. Section 5 does not tell the two effects apart.

Known and left: the long-straight marks are only laid for a straight of
200 um or more, so before this change a shorter refused simple route
was refused again in the second try; the ordinary search of the same
call can find the refused line again and is refused like it (the error
then is the refusal). The list of long-straight records that the run
reports is not restored when a braid pass restores its snapshot of the
map, and a committing endpoint correction adds the marks of its route a
second time; both are older than this change and belong to the
question of the non-goals above.

## 4. Alternatives considered

- **Leave it.** The results are pinned and verify. Not taken: the retry
  rule cannot be explained without the leftover, and the leftover prices
  cells for every later net.
- **Only the order (change 1).** Then the second try finds the same
  simple route, fails the same way, and the net goes to the probe and
  the rip-up, which rips the neighbour. Measured on nothing; not taken
  because it turns a refused shortcut into a rip-up.
- **Only the fall-through (change 2).** The marks would still be left
  for the kernel search of the same call and for later nets. Not taken:
  it keeps the defect and hides its only visible sign.
- **Make the simple route judge on the realised geometry.** That is the
  larger question of the logic pass (one judgement of a crossing, step
  5). Not taken here; this change does not stand in its way.

## 5. Effect on the pins

All 27 cells of the paper were run with the change (this machine,
2026-12-23, `scripts/results/reproduce_paper.sh all`) and compared with
`docs/routed_results.json`. Every cell routes with 0 verifier errors and
the crossing count of every cell is the pinned one. 22 cells have the
pinned length; five are shorter:

| cell | pinned um | with the change um | change um |
|---|---|---|---|
| `benes_16x16_flat` guided | 92106.172 | 92094.853 | -11.319 |
| `multiportmmi_8x8` discover | 25171.624 | 25163.136 | -8.488 |
| `multiportmmi_8x8` guided | 25090.058 | 25073.630 | -16.428 |
| `multiportmmi_16x16` discover | 90200.066 | 90187.056 | -13.010 |
| `multiportmmi_64x64` discover | 1305454.237 | 1305442.338 | -11.899 |

No tile cell moves: the tile router places its crossings first, so its
simple routes are not refused at a crossing. The 64 and 128 cells of
Benes are tile cells.

`multiportmmi_32x32` discover came out at 336038.581 um against the
pinned 336038.575 um. That is inside the 0.01 um of the comparison and
its pin stays; whether the 0.006 um come from this change was not
looked into.

The count of search attempts of the nine gate cells falls from 1004 to
986: a refused simple route and the try after it were two attempts and
are one now (the 18 were not counted one by one). The run time of the nine cells was
29.3 s in this run, against 29.0 s of `main` in the full check of the
same day and a pin of 34.4 s; the time pin stays.

Of the 62 generated circuits 61 end as pinned. `tangled-0`, which is
pinned as a failure (issue 243, "did not converge for net 7 within 10
rounds"), fails at the same net with 4 nets still unrouted, before 5;
its pin is moved with this change.

Why a length falls (read from the code, not measured per net): before,
the kernel searched for the net on a map that carried the long-straight
marks of the refused line, and every later net paid for them too; and a
plain call after a rip-up or in a braid pass now searches where it gave
up (section 3).

## 6. Checks

- Kernel test `a_refused_simple_route_leaves_no_long_straight_mark`
  (`engine/search_calls.rs`): a straight simple route through a diagonal
  net is refused; after the call every long-straight record on the map
  belongs to a route that is kept. It fails with the old order ("a mark
  of (30, 0) -> (30, 299) belongs to no kept route").
- The pinned count of search attempts of the paper gate (986) holds the
  fall-through: a refused simple route that came back as a failed
  attempt would raise it.
- The 27 cells against the pins (section 5), and the full check with
  the generated circuits and the private circuits.

## 7. Slices

1. The two changes of section 3, with the pins of section 5.
2. After slice 1 a second try of a net that has not failed repeats its
   first on an unchanged map, so it goes.

   Counted on the 27 cells run for slice 1: 22 second tries, in four
   ADEPT cells (`multiportmmi_32x32` guided 5, `multiportmmi_64x64`
   discover 1 and guided 13, `multiportmmi_128x128` tiles 3), and each
   of them failed; the 14 Benes cells had none. Without the second try
   (2026-12-24, this machine): the 13 ADEPT cells have the pinned
   crossing counts and lengths with 0 verifier errors, their search
   attempts fall by exactly those 5, 1, 13 and 3, and all 62 generated
   circuits end as pinned. The nine gate cells had no second try, so
   their pinned count of attempts stays.

   What goes: the second try in `route_net_this_round`, the attempt kind
   `FirstRetry`, the two rules that decided whether it ran, and the
   counter of kernel iterations they read. What stays: both settings.
   `router.negotiation.budget_first_retry` is the budget of the one
   search of a net that has not failed, as since 2026-11-09;
   `router.negotiation.budget_first` is the budget of the search after
   the rip-up in the turn a net fails first, which it also was. Their
   names are from the two-step sequence and no longer say what they do;
   a rename is a change of the settings a user writes and is not part of
   this slice.

   The second try was a decision of the owner of 2026-09-15
   (`docs/adr/EARLIER.md`); removing it needs the owner's word and a
   decision record that supersedes that row.
