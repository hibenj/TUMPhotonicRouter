# 0020: The grid length is booked now; drawing the polygons from the grid points is a later step of its own

Date: 2026-12-14. Status: accepted.

## Context

Record
[0018](0018-the-booked-length-is-the-length-of-the-written-centre-line.md)
can be built two ways. In the first the stored points of a net stay as
computed, and the line on the grid is derived from them for the length,
the closing and the written path; the polygon is drawn from the stored
points as before. In the second the stored points are the grid points
and the polygon is drawn from them.

Asked on 2026-12-14 whether the polygons are drawn from the grid line
now or later, the owner gave the second as the direction, with the
measurement first: "ich würde das neue bevorzugen. Das können wir ja
erst prüfen. Im paper ist sowieso kein Plm. Also das ist kein Problem.
Wie gesagt es dürfen sich ja jetzt auch Zahlen verschieben etc. es geht
hier um eine cleane neue Implementierung dieses routers. Wir wollen
eine saubere Implementierung."

The measurement (note
[0010](../design/0010-a-yardstick-for-path-length-matching.md),
section 6): with rounded stored points the kernel refuses every net
that leaves a port straight into an arc, because its tangent check at a
port allows 1e-6 and the rounding turns a first chord by about 1e-3
rad; every `multiportmmi` cell and `clements_8x8` turn to `ok=no`.
Where it routes, the `gds_length_um` of every Benes cell moves, because
a strip at 45 degrees gets about 1.3 nm wider. With the first way no
cell of `docs/routed_results.json` moves (all 27 routed again), and the
thirteen matching circuits close within 2 nm.

## Alternatives

Put to the owner on 2026-12-14 as three, with a recommendation for the
first:

- **A.** Book the grid length and close on it now, with the stored
  points as computed, and re-pin the thirteen matching numbers. Drawing
  the polygons from the grid points becomes a step of its own with a
  change of the kernel (the tangent check at a port for rounded lines,
  the width of strips at 45 degrees), after which all 40 pinned lengths
  are re-pinned.
- **B.** The kernel change first, then booking and closing with the
  polygons drawn from the grid points; all 40 lengths move at once.
- **C.** Stay with the stored points as computed and do not pursue the
  drawing from the grid points.

## Decision

The owner, on 2026-12-14, to this question and two others, each put
with a recommendation (here: A): "übrenimm die empfehlungen".

So: A.

## Consequences

- The length a net books is the length of its line on the grid; the
  stored points and the polygons of a net without a meander do not
  change. `with_centerline` is the one place that would store the grid
  points instead.
- A polygon follows the grid line of its net to under 2 nm, not
  exactly (note 0010, section 3.1a).
- Drawing the polygons from the grid points is put off, not given up
  (reading of the record's author: A names it as a later step, and the
  owner's direction before the measurement was for it). It needs the
  kernel change named under A and moves numbers of the paper table.
