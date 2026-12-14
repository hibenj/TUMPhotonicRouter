# 0018: The booked length is the length of the centre line as written, and the file carries that line

Date: 2026-12-14. Status: accepted.

## Context

The matching closes a group on the centre line in floating point. The
file holds that line rounded to its grid of 1 nm and, drawn from it, a
polygon. Measured for note
[0010](../design/0010-a-yardstick-for-path-length-matching.md), section
3.1a: on `cascade_16_folded` a group that is matched to 0.000 nm on the
booked lengths is spread by 11.7 nm on the rounded centre line and by
25.7 nm on the polygon sides; the polygon sides of the longest net
differ from the rounded line by 38 nm. A check of the written file
(record
[0015](0015-the-written-gds-is-checked-in-every-matching-run.md)) can
therefore not be tighter than tens of nanometres as long as it reads
polygons and the router books a line the file does not hold.

The owner on the tolerance of that check, 2026-12-14: "sollte eignetlich
extrem niedrig sein. wie gesagt wir berechnen doch unsere eigene
geometrie die wir einsetzen". On the rounding: "aber wir wissen doch wie
viel gerundet wird oder nicht? also mam sinnlosesten finde ich dass wir
erst dsa gds schrieben dann messen und dann plm machen".

## Alternatives

Put to the owner on 2026-12-14 as three, with the first as the
proposal; the first is the decision below, the two not chosen:

- **Round before booking only, no layer.** Not chosen. The matching
  closes on the grid line, but the file can only be read from the
  polygon sides, whose uncertainty stays in the tolerance of the check.
- **Change nothing in the router.** Not chosen. The file is read from
  the polygon sides with a tolerance of 0.1 um.

Writing the file, measuring it and matching then was never one of them
(reading of the record's author: the owner's second sentence above
speaks against that order).

## Decision

The owner, on 2026-12-14, to the question "Soll die Mittellinie
jedes Netzes als zusätzliche, abschaltbare Lage in die Ausgabedatei
geschrieben werden?" (asked together with one other question): "ja zu
beidem, mach weiter".

So: the centre line of a net is rounded to the grid of the file before
its length is booked and before the meander is tuned, and that line is
written into the file as a `PATH` per net on a layer of its own, which
can be switched off.

## Consequences

- The length the router books is the length a reader computes from the
  file, a sum over integer points. The check of record 0015 compares
  the paths to the tolerance of the matching and each polygon with its
  path widened to the route width.
- Routed lengths move by nanometres (at most 8 nm per net from the
  rounding and 12 nm from closing a group on the grid, in the probe of
  the note). A pinned number that moves is re-pinned with its reason
  (record
  [0014](0014-a-pinned-result-may-move-when-the-verification-holds.md)).
- A file written with the layer switched off, or by another tool, has
  no paths; it is read from the polygon sides and says so.

Design of note 0010 and not part of the choice: which layer the paths
are on, what the switch is called, and where the group is closed on the
grid (in the kernel's tuning or in a pass on the planned centre line).
