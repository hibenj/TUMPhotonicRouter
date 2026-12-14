# 0019: A group is closed on the grid by moving the tips of a comb, and the tolerance there is 2 nm

Date: 2026-12-14. Status: accepted.

## Context

Record
[0018](0018-the-booked-length-is-the-length-of-the-written-centre-line.md)
books the length of a net on the 1 nm grid of the file. A comb planned
for a requested extra length lands some nanometres from it on the grid
(up to 8.8 nm on `cascade_16_folded`), so a group has to be closed on
the grid after the planning. A move that keeps every point on the grid,
every leg straight and every arc as it is, is the move of the tip of a
U-turn by whole nanometres: two legs change alike, and the length
changes by an even number of nanometres. A difference of one nanometre
cannot be taken out that way.

## Alternatives

Put to the owner on 2026-12-14 for the last nanometre; none of them
chosen:

- **A leg that stands 1 nm aslant over its length.** The owner: "das
  geht gegen jede Regel die wir je eingeführt haben. Das ganze muss ja
  am Ende gefertigt werden. Das macht gar keinen sinn".
- **An arc of another radius.** The owner: "Alle Bögen und Geraden
  müssen genau gleich sein. Da gibt es nicht einfach kleine
  Abweichungen. Da smacht keinen Sinn."
- **A coarser match without saying so.** The owner, before the two
  above: "Ich will die Toleranz nicht vermindern. Mmn heißt das, dass
  der Ansatz das nicht lösen kann. Das andere ist ja, wenn die Differenz
  zu niedrig ist muss man eben den andere Pfad auch ein meander
  einsetzen und die Differenz kann dadurch bereinigt werden, oder?"

## Decision

The owner, on 2026-12-14, after the second alternative: "Wenn das
Raster das nicht hergibt dann müssen wir die Toleranz eben auf genau 2
ändern oder? Dann passt alles?"

So: a group is closed on the grid with straight legs and unchanged
arcs only, and the tolerance of the matching on the grid is 2 nm.

Reading of the record's author, not the owner's words: "genau 2" is the
bound the grid gives, so a spread of exactly 2.000 nm passes, and the
comparison carries a named allowance for floating point
(`REALIZED_SPREAD_FLOAT_ALLOWANCE_UM`) so that it does.

## Consequences

- The closing pass (`plm/grid_closing.py`) has one move, the tip move.
  A net lands within 1 nm of its target and a group within 2 nm.
  Measured on the thirteen matching circuits: every group closes, the
  largest spread is 0.994 nm in a group and 1.919 nm over the outputs
  of a circuit, and no move lacks room. The private circuits are
  measured in the full check.
- A move that would leave the box the kernel checked free, or a leg
  shorter than the least straight, is an error that names the net; it
  is not replaced by another geometry.
- The tolerance was 1 nm on lengths in floating point. It is 2 nm on
  lengths the file holds.
- A second meander on the other path of a group, which the owner names
  in the third alternative, is not built here.
