# 0013: The benchmark tables take the physical MMI length; the compact fold is 800 um

Date: 2026-12-10. Status: accepted.

## Context

Decision [0012](0012-the-internal-delay-is-the-physical-length.md) says
the internal delay of a component is its physical length. The
handwritten tables of `heater_s_mod`, `heater_single` and the twelve
cascades gave an MMI 0. Measured on 2026-12-10 with 25.5 um per `mmi2x2`
([issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40#issuecomment-7582538444)):
twelve of the thirteen circuits with path-length matching route as
before with more meander (1530, 4590 and 9282 um more for 8, 12 and 16
modes); `cascade_16_folded_compact` fails, because the matching finds no
meander for two nets that need 9649.92 um each. A sweep of the column
pitch of that circuit: it fails from 700 to 750 um and routes clean at
760, 780 and 800 um. The pitch of 700 um had been chosen as the smallest
that routes clean, with 40 um to spare
(`benchmarks/cascade.py`, `FOLDED_COMPACT_COLUMN_PITCH_UM`).

## Alternatives

- **Change the tables with the rework of the path-length matching**
  (issue 40), and leave `main` as it is until then. Recommended to the
  owner at first; not chosen.
- **Change the tables and keep 700 um**, with `cascade_16_folded_compact`
  held as a circuit that does not route at present. The owner's first
  answer; replaced by the choice of the pitch below.
- **760 um**, the limit without the spare 40 um. Not chosen: a small
  change of the router can tip it again.

## Decision

The owner, 2026-12-10, asked whether to change the tables now or with
the rework: "jetzt umstellen. das compact benchmark wurde erstellt aus
dem echten welche kompakte variante wir machen können. anscheinend ist
das so gerade nicht möglich und okay" (change now; the compact benchmark
was made from the real one as the compact variant that can be made;
apparently that is not possible like this at present, and that is
fine). Asked then how the compact fold is to look, with the sweep, the
owner chose 800 um.

The tables of `heater_s_mod`, `heater_single` and the cascades give an
MMI its physical length. The column pitch of the compact fold is 800 um:
the smallest pitch of the sweep that routes clean, and 40 um.

## Consequences

- `docs/plm_baseline.json` is re-pinned for all thirteen circuits. The
  three compact folds (8, 12 and 16 modes) are wider than before.
- The 8- and 12-mode compact folds were not swept again; they take the
  pitch of the 16-mode one, as before.
- The logic harness reports two errors on `cascade_16_folded` and on
  `cascade_16_folded_compact` that it did not report before: arrivals
  measured on the polygons differ by up to 1.07 um in one group and by
  0.60 um at the outputs. The recorded lengths match to 0.001 um. The
  measure on polygons was off by up to 0.5 um per net before as well;
  whether the drawn meander is as long as recorded is not known
  ([issue 148](https://github.com/hibenj/TUMPhotonicRouter/issues/148)).
  The findings are listed as known errors.
- `clements_8x8` keeps its table, which gives its `mmi2x2` instances 0:
  its defaults do not turn the path-length matching on, and no pin holds
  a matching result of it. It is left for a change of its own.
