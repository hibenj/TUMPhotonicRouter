# 0012: The internal delay of a component is its physical length

Date: 2026-12-10. Status: accepted.

## Context

The path-length matching adds the length of the light's path through a
component to the lengths of the waveguides (`INTERNAL_DELAYS_UM`). The
repository has two habits for it. The handwritten benchmark modules
(`benchmarks/cascade.py`, `benchmarks/heater_s_mod.py`) give a heater
its length and everything else 0, also an MMI. The extraction of the
private layouts (`python/photonic_router/gds/gds_circuit_rebuild.py`) gives an MMI its body and
two tapers, 25.5 um for the default `mmi2x2`. Design note
[0009](../design/0009-reading-a-gds.md) derives the delays of a circuit
read from a GDS and can follow only one of the two.

## Alternatives

- **0 for an MMI, as the handwritten tables say.** A circuit from a GDS
  would then be matched like its handwritten twin. Not chosen: the light
  does travel through the MMI, and paths that pass different numbers of
  MMIs are then matched to lengths that differ by the MMIs left out.

## Decision

Put to the owner on 2026-12-10 with the recommendation to take the real
length. The owner: "diese tabellen haben wir ja selbst geschrieben als
wir die benchmarks aus zeichnungen abgeleitet haben richtig? dann sind
einfach die tabellen falsch wsl. also die physikalisch richtige
entscheidung scheint dann die richtige zu sein" (we wrote these tables
ourselves when the benchmarks were derived from drawings; then the
tables are probably wrong; the physically right choice seems to be the
right one).

The internal delay of a component is the length of the light's path
through it. A derived delay follows that; an MMI gets its body and its
two tapers.

## Consequences

- The reader of note 0009 derives 25.5 um for a default `mmi2x2`.
- The handwritten tables of the cascades and of `heater_s_mod` are not
  changed by this record. Giving their MMIs the real length moves their
  pinned matching results; what moves is measured first and put to the
  owner (decision 0001).
- That the tables came from drawings is the owner's recollection and is
  not checked here; the code says of them only "auto for heaters, 0.0
  otherwise".
