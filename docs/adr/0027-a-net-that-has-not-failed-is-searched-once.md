# 0027: A net that has not failed is searched once

Date: 2026-12-24. Status: accepted. Supersedes the line of 2026-09-15 in
[`EARLIER.md`](EARLIER.md): "A net that has never failed gets one retry
before probe and rip-up run."

## Context

In the negotiation loop, a net that had not failed before was searched
with `router.negotiation.budget_first` and, when that search found no
route, a second time with `router.negotiation.budget_first_retry`,
before the probe and the rip-up ran. The line of 2026-09-15 names this
rule; its context and its alternatives were not written down.

Since 2026-11-09 the first search of such a net already runs at the
larger budget, so the second try repeated the first with the same
budget. Since slice 1 of design note
[0013](../design/0013-a-rollback-takes-back-all-a-commit-added.md) a
search that fails leaves nothing on the map, so the second try also saw
the same map.

Measured (note 0013, section 7, item 2): on the 27 cells of the paper
the second try ran 22 times, in four ADEPT cells, and failed each time;
the 14 Benes cells had none. Without it the 13 ADEPT cells have the
pinned crossing counts and lengths with 0 verifier errors, and all 62
generated circuits and the five private circuits end as before.

## Alternatives

- **Keep the second try.** Not chosen: in every measured case it spends
  a search and changes nothing.
- **Keep it with a larger budget than the first.** Not measured. The
  step that follows a failed search, the probe with a rip-up, is what
  routed these nets; a larger budget for the plain search is a change
  of its own and would start from a measurement.

## Decision

The repository owner, asked on 2026-12-24 whether the second try should
go, did not choose between the alternatives but handed the question
over: "Tatsächlich kannst du alle Router internen Sachen neu beurteilen
und selbst schauen was am besten funktioniert. Das ist ja Teil des
reworks" (you can judge all things inside the router anew and see for
yourself what works best; that is part of the rework).

On that word and the measurement above, the second try is removed: a
net that has not failed is searched once, and a failed search goes to
the probe and the rip-up.

## Consequences

- No pin moves. The count of search attempts falls on the four cells
  that had second tries; none of them is a gate cell.
- A line of [`EARLIER.md`](EARLIER.md) that names a rule inside the
  router may be superseded in the same way: by a record that names the
  line and the measurement. What a user writes or reads (the names of
  settings, the command line, the files) is not covered by the owner's
  word as it is read here.
- The settings `router.negotiation.budget_first` and
  `router.negotiation.budget_first_retry` keep what they do; their names
  no longer say it. Renaming them changes what a user writes and is
  left open.
- A circuit in which the second try would have found a route is not
  known. If one is found, it is a case for a larger budget of the one
  search, not for the second try.
