# 0015: The written GDS is checked in every run with matching

Date: 2026-12-14. Status: accepted.

## Context

The acceptance of a matched group compares lengths booked per route with
booked lengths; the drawn polygon is measured by the logic harness and
one end-to-end test, not by a normal run (finding `B5-04`,
`docs/PURPOSE.md` section 2). Design note
[0010](../design/0010-a-yardstick-for-path-length-matching.md), section
3, proposes a check that reads the written GDS back, measures the length
of every net in it and recomputes the spread of every matching group.
Its probe took 0.11 s on `cascade_8_compact` and 1.0 s on
`cascade_16_folded`, the largest matching circuit; `heater_s_mod` and
the paper cells were not measured.

## Alternatives

Put to the owner on 2026-12-14 with the first as the proposal:

- **In the gates and the logic harness only.** Not chosen. A run outside
  the gates would keep a verdict that rests on booked lengths.
- **Behind a flag that is off by default.** Not chosen. The check would
  be missing where nobody thinks of it.

## Decision

The owner chose, on 2026-12-14, from the three: "In jedem Lauf", put as
"Jeder Lauf mit Abgleich, der eine GDS schreibt, prüft sie und das
Ergebnis zählt zum Gesamturteil ok." (Every run with matching that
writes a GDS checks it, and the result counts for the verdict `ok`.)
The choice was made by selecting the option; there is no further
sentence of the owner on it.

## Consequences

- Decision [0006](0006-the-verdict-of-a-run.md) stays: a run has one
  verdict. What "the path-length matching is in order" rests on becomes
  the booked acceptance and the measured one. A group declared unmatched
  is counted and shown and does not make a run bad, as before.
- A run that writes no GDS (`--show-klayout`, a failed photonic
  verification) is not checked and says so.
- The tolerance of the measured check is not part of this record; it
  follows record
  [0018](0018-the-booked-length-is-the-length-of-the-written-centre-line.md):
  on the paths of the file it is the tolerance of the matching.
- `docs/PURPOSE.md` section 2 and `docs/ARCHITECTURE.md` 2.14, 2.16 and
  2.17 are changed with the slice that builds the check, not before.
