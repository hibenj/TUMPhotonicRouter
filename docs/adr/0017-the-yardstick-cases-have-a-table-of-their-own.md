# 0017: The yardstick cases have a table of their own, with a pinned state

Date: 2026-12-14. Status: accepted.

## Context

The thirteen pinned circuits with path-length matching
(`scripts/results/plm_baseline.sh`, `REQUIRED_CELLS` of
`scripts/logic_check.py`) are circuits that have to route and match.
The seven cases after ELITE (record
[0016](0016-the-elite-cases-are-vendored-as-they-are.md)) have not been
routed here; one of them asks for 20 um of extra length, under the
smallest meander of the cascades. `cascade_16_folded_compact` at a
column pitch of 700 um is known not to match: the planner finds no
meander for two nets (record
[0013](0013-the-benchmark-tables-take-the-physical-mmi-length.md)).
These are the cases the rework of the matching
([issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40)) is
to be measured on.

## Alternatives

Put to the owner on 2026-12-14 with the first as the proposal, for the
seven cases and for `cascade_16_folded_compact` at 700 um:

- **Into the required cells at once.** Not chosen. It would say the
  cases have to route before anyone has seen that they do, and a case
  that does not would fail the gate.
- **Routed on request, nothing pinned.** Not chosen. A case that stops
  working would not be noticed.

## Decision

The owner chose, on 2026-12-14, from the three: "Eigene
Maßstab-Tabelle" (a yardstick table of their own): a pinned state per
case and no failing gate. The choice was made by selecting the option.

Added on the same day: `heater_s_mod` with its nets in the order of its
netlist is a ninth case. The same 81 nets and tables, read from the GDS
of the circuit (whose reader gives the nets in netlist order) or from
the Python module with the nets reordered, are routed and not matched
(one edge keeps a residual of 149.92 um; comment of 2026-12-14 in issue
40). The owner, asked "Soll `heater_s_mod` in Netzlisten-Reihenfolge
als neunter Fall in die Maßstab-Tabelle?" together with one other
question: "ja zu beidem, mach weiter".

## Consequences

- A table beside `docs/plm_baseline.json` holds, per case, one of the
  states matched, routed and not matched, not routed, and the numbers
  of the run. A change of state in either direction is a re-pin with
  its reason.
- The nine cases are not added to `REQUIRED_CELLS` and
  `plm_baseline.sh`. A case that does not work is an open target of
  issue 40.

Not a consequence of the choice but of the rules for every public
benchmark module: the nine get their entries in
`tests/baselines/logic_findings.json`.
