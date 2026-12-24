# Decision records

One file per decision of the repository owner: the context, the decision
and what follows from it. A decision is what the owner chooses when
alternatives were put to them as a decision; anything else the owner says
about how something should be is a direction and is written into its
design note (record [0011](0011-a-decision-is-an-explicit-choice.md)). A record that is accepted is not rewritten; a
later record supersedes it and says so. Decisions made before 2026-12-01
are in [`CHANGELOG.md`](../../CHANGELOG.md), with their date and number
where they had one; the ones the code still cites are listed in
[`EARLIER.md`](EARLIER.md), each with where it is cited and whether the
code does it.

A record from 0006 on has four parts: **Context**, **Alternatives** (what
else was possible and why it was not chosen), **Decision** and
**Consequences**, under a line with the date and the status. The records
0001 to 0005 predate the second part and stay as they are.

| # | Decision | Date |
| --- | --- | --- |
| [0001](0001-order-of-goals.md) | The order in which the goals win a conflict | 2026-12-01 |
| [0002](0002-non-goals.md) | What the router is not for | 2026-12-01 |
| [0003](0003-final-crossing-repair.md) | The final crossing repair is a step of the pipeline | 2026-12-01 |
| [0004](0004-statistics-are-not-an-interface.md) | The statistics a run reports are not an interface | 2026-12-01 |
| [0005](0005-unused-paths-and-dead-code.md) | A path without a benchmark stays; code without a use goes | 2026-12-01 |
| [0006](0006-the-verdict-of-a-run.md) | The verdict of a run is one field | 2026-12-02 |
| [0007](0007-main-follows-code-decisions.md) | The main branch follows code decisions; the paper state is frozen beside it | 2026-12-02 |
| [0008](0008-the-meander-fallback-nothing-took.md) | The meander fallback that nothing took is removed | 2026-12-08 |
| [0009](0009-a-circuit-is-read-from-python-or-a-gds.md) | A circuit is read from Python with gdsfactory or from a GDS | 2026-12-10 |
| [0010](0010-the-nets-of-a-gds-are-a-spice-netlist-beside-it.md) | The nets of a GDS are given by a SPICE netlist beside it | 2026-12-10 |
| [0011](0011-a-decision-is-an-explicit-choice.md) | A decision is an explicit choice; the rest is a direction | 2026-12-10 |
| [0012](0012-the-internal-delay-is-the-physical-length.md) | The internal delay of a component is its physical length | 2026-12-10 |
| [0013](0013-the-benchmark-tables-take-the-physical-mmi-length.md) | The benchmark tables take the physical MMI length; the compact fold is 800 um | 2026-12-10 |
| [0014](0014-a-pinned-result-may-move-when-the-verification-holds.md) | A pinned result may move when the verification still holds (supersedes the consequences of 0001) | 2026-12-14 |
| [0015](0015-the-written-gds-is-checked-in-every-matching-run.md) | The written GDS is checked in every run with matching | 2026-12-14 |
| [0016](0016-the-elite-cases-are-vendored-as-they-are.md) | The cases of ELITE are vendored as they are and read by a builder | 2026-12-14 |
| [0017](0017-the-yardstick-cases-have-a-table-of-their-own.md) | The yardstick cases have a table of their own, with a pinned state | 2026-12-14 |
| [0018](0018-the-booked-length-is-the-length-of-the-written-centre-line.md) | The booked length is the length of the centre line as written, and the file carries that line | 2026-12-14 |
| [0019](0019-a-group-is-closed-on-the-grid-by-moving-tips-and-the-tolerance-is-2-nm.md) | A group is closed on the grid by moving the tips of a comb, and the tolerance there is 2 nm | 2026-12-14 |
| [0020](0020-the-grid-length-is-booked-now-and-the-polygons-follow-later.md) | The grid length is booked now; drawing the polygons from the grid points is a later step of its own | 2026-12-14 |
| [0021](0021-the-matching-may-claim-room-back-from-the-routing.md) | The path-length matching may have nets routed again when the room beside a net is short, as a bounded step | 2026-12-14 |
| [0022](0022-the-exit-codes-of-a-run.md) | A run ends with one of four exit codes besides 0 | 2026-12-15 |
| [0023](0023-the-circuit-is-checked-in-every-written-gds.md) | The circuit is checked in every written GDS | 2026-12-15 |
| [0024](0024-the-call-from-python-applies-the-toml-of-a-circuit.md) | The call from Python applies the `.toml` beside a circuit | 2026-12-22 |
| [0025](0025-a-tracked-map-for-agents-and-an-advisory-full-check.md) | A map for agents is tracked (`CLAUDE.md`); GitHub's full check stays advisory and "ready" is defined in text (narrows decision 21 of 2026-11-05) | 2026-12-22 |
| [0026](0026-a-circuit-placed-by-hand-is-saved-as-a-placement-file.md) | A circuit placed by hand is saved as a placement file; the GDS form follows when instances and nets are added | 2026-12-24 |
| [0027](0027-a-net-that-has-not-failed-is-searched-once.md) | A net that has not failed is searched once (supersedes the line of 2026-09-15 in `EARLIER.md`) | 2026-12-24 |
