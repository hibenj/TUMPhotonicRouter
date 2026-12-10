# 0011: A decision is an explicit choice; the rest is a direction

Date: 2026-12-10. Status: accepted.

## Context

Since 2026-12-01 a decision of the repository owner is one file under
`docs/adr/`. In the week before this record, remarks made in passing
were written down as decisions too: record
[0009](0009-a-circuit-is-read-from-python-or-a-gds.md) turned "either
Python or GDS, that is what users normally use" into "no further input
format is added", and record
[0010](0010-the-nets-of-a-gds-are-a-spice-netlist-beside-it.md) had to
narrow that sentence a day later. The owner, 2026-12-10: the stored
choices may contradict each other, and some were "gar nicht so strikt
gemeint" (not meant that strictly).

## Alternatives

- **Go on recording every agreement as a decision.** Not chosen: a
  preference becomes a prohibition that the owner did not state, and a
  later remark needs a superseding record.
- **Record nothing outside the design notes.** Not chosen: a choice
  between alternatives that were laid out needs a place where it holds
  and can be cited.

## Decision

Proposed to the owner on 2026-12-10 as two tiers; the owner: "1 ja"
(yes).

- A **decision** is what the owner chooses when alternatives were put to
  them as a decision. It becomes a record under `docs/adr/`.
- A **direction** is everything else the owner says about how something
  should be ("passt", "würde ich sagen"). It is written into the design
  note it belongs to as the current state, with the date, and changes
  without a superseding record.

A record states what was said. It does not add a prohibition that
follows only from the writer's reading.

## Consequences

- `docs/adr/README.md` and `docs/standards/DESIGN_NOTES.md` say so.
- The records 0001 to 0010 stay as they are. Where one of them is
  stricter than what was said, a later record or the design note says
  so; 0010 did that for 0009.
