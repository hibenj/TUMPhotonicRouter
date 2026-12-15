# 0021: The matching may claim room back from the routing

Date: 2026-12-14. Status: accepted.

## Context

The path-length matching runs after the routing and adds length as a
comb in the room the routing left. When no comb fits, the requirement
ends as `no_candidate` and the run fails; no net is routed again
(`ARCHITECTURE.md` 2.17). The question: may the matching have nets
routed again when the room beside a net is short?

The question is older than this record. Decision 13 of 2026-11-05
answered it with a reroute and was never built;
[`EARLIER.md`](EARLIER.md) lists it as "A reroute as feedback when no
meander candidate is found." with the state "**withdrawn** by the owner
on 2026-12-08, never built: none of the 13 pinned cells reaches the
case. Whether a reroute is the answer is looked at in the rework of the
path-length matching", with a link to
[issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40).

What the owner was shown on 2026-12-14, from design note
[0011](../design/0011-the-rework-of-the-path-length-matching.md),
sections 1.2 and 3 (measured on `main` at `b4511b92` by probes that are
not in the repository, electrical routing off):

- Two failures are known, and they have different causes.
  `cascade_16_folded_compact` at a column pitch of 700 um fails
  although the room is there: with two settings of the search changed
  (combs on the right side only, largest depth 54 um instead of 80 um)
  and nothing else, it ends `ok=yes` with 58 groups and none over
  tolerance. No net is routed again for it.
- `heater_s_mod` with its nets in the order of its netlist (the ninth
  yardstick case of record
  [0017](0017-the-yardstick-cases-have-a-table-of-their-own.md)) fails
  because there is no room: the net that needs 149.92 um has one
  straight of 120 um, and two other routed nets, its group partner and
  an unrelated net, run about 20 um beside it on either side. No fixed
  obstacle is involved. No search in the room left can place the comb.
- One trial, made by hand, on `heater_s_mod` in netlist order: after
  the routing, the net, its group partner and the one net below it were
  ripped up and routed again in one batch. The run ended `ok=yes`, 26
  groups, none over tolerance, no verifier error. The three nets were
  picked knowing who held the room; a rule that picks them was not
  tried, and no second circuit was.

## Alternatives

Put to the owner on 2026-12-14 as three, with B as the recommendation:

- **A. Report the missing room only.** The planner knows the room
  before it plans and chooses the comb from it; when the room is short
  the run says so with numbers and ends as `ok=no`. No stage but the
  matching changes. Not chosen as the end: it removes the first failure
  and leaves the second, and the question of the withdrawn decision 13,
  without an answer.
- **B. A claim with bounded rounds.** A, and when a requirement cannot
  be met on any of its candidates the matching hands the routing a
  claim: nets are ripped up and routed again, the lengths are analysed
  again, and the planner runs again, for a bounded number of rounds.
  The routing owns the room until a need is shown that cannot be met.
- **C. Reserve room before routing.** The needs are predicted from the
  port positions, and the nets with a predicted need are routed first
  with a box reserved for the comb. Not chosen: every pinned matching
  circuit is routed differently, the prediction is not measured, and in
  the one measured case a reserved box made no difference while the
  order of three nets did.

## Decision

The owner, on 2026-12-14, asked "Darf der Abgleich Netze neu routen
lassen, wenn der Platz fehlt? Ich empfehle ja, als begrenzten
Schritt.": "3. das macht sinn ja". And later that day, when this
question was put again as one of three, each with one recommendation
(this one: yes): "übrenimm die empfehlungen".

So: B, built as A first. The matching may have nets routed again when
the room beside a net is short, as a bounded step.

Reading of the record's author, not the owner's words:

- This lifts the withdrawal of decision 13 for this case only: a
  reroute asked for by the matching when a requirement has no room on
  any of its candidates. It does not bring back decision 13 as it was
  recorded, a reroute as the feedback whenever no meander candidate is
  found: where the room is there and the search misses it, the answer
  is the planner of A.
- "Built as A first" is the order of the work: the planner that knows
  the room comes before the claim, because the claim is made from what
  that planner reports.
- The bounds are directions of design note 0011 and not part of the
  decision: three rounds, which nets a claim takes (the net, the
  holders of its strip, its group partner), and the named and counted
  fallback. They may change with the measurements the note still asks
  for.
- Questions 2 to 4 of the note's section 7 are not decided by this
  record.

## Consequences

What must be true when the claim is built:

- The claim is a second way of the matching. It has a name in
  `records/fallbacks.py` and is counted
  ([`PURPOSE.md`](../PURPOSE.md) section 6, rule 3).
- On the thirteen pinned matching circuits the count of that fallback
  is 0, and a check holds it; so no pinned number of them can move by
  the claim.
- A round that does not lower the number of unmet requirements ends the
  run with a report. The run does not go on with a result that is not
  matched.

And:

- The matching becomes a caller of the one batch entry point
  (`ARCHITECTURE.md` section 10, invariant 4), and the routing session
  stays open until the matching is done.
- `EARLIER.md` keeps the entry of decision 13 as withdrawn; this record
  is where the case is decided.
- Nothing is built by this record. The slices are in note 0011,
  section 6; the claim is the sixth of them.
