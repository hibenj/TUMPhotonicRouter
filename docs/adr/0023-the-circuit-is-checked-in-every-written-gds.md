# 0023: The circuit is checked in every written GDS

Date: 2026-12-15. Status: accepted.

## Context

The verdict of a run rested on the router's records: the photonic
verification draws each net again from its record, the contact with a
port is checked against the port centre in the record, and the crossing
report judges what the kernel recorded (`docs/PURPOSE.md` section 2).
Of the written file a run read back the lengths, and only with
path-length matching (decision
[0015](0015-the-written-gds-is-checked-in-every-matching-run.md)).
`verify/gds_connectivity.py` reads the circuit from a written GDS:
every net connected from port to port, two nets meeting only in a
crossing, no route on a foreign instance, no route shape of no net
(issue 55). It was a command and no run called it. It needs no
matching. The question was which runs make it.

## Alternatives

Put to the project owner with the first as the proposal:

- **Every run that writes a GDS.** Chosen.
- **Runs with path-length matching only**, as decision 0015 has it for
  the lengths. Not chosen: a wrong file of an ordinary run would still
  read `ok=yes`.

Not put as a choice, and not taken by the design of issue 55: the check
in the gates only (the same objection), and KLayout's netlist
extraction in its place (it sees a crossing component as one net that
joins its four ports).

## Decision

The project owner chose, on 2026-12-15, between the two: every run that
writes a GDS checks the circuit in it.

This record holds that one choice. How the result is shown is a
direction (decision
[0011](0011-a-decision-is-an-explicit-choice.md)), listed under the
consequences.

## Consequences

- Decision [0006](0006-the-verdict-of-a-run.md) stays: a run has one
  verdict. A finding of the check is a part of its own in it ("the
  written GDS does not hold the circuit: ..."), and the run ends with
  exit code 1, the result not in order (decision
  [0022](0022-the-exit-codes-of-a-run.md)).
- A run that writes no GDS because the layout was shown
  (`--show-klayout`) or because the routing ended by an error is not
  checked and says so. A run that ends before the routing starts (a
  circuit that cannot be read) has nothing to say it about.
- Every run is longer by the check. A remark of the project owner on
  that, of 2026-12-15 and no decision: "Die Zeit für die Dateiprüfung
  ist erst mal in ordnung. das können wir wenn dann als issue dass wir
  das optimieren aufnehmen" (The time of the file check is in order for
  now; if at all, we can take up optimising it as an issue.) That issue
  is [issue 202](https://github.com/hibenj/TUMPhotonicRouter/issues/202). Measured on 2026-12-16 in runs: 0.13
  s on `benes_4x4_flat` (a fifth of the shortest run, 0.6 s), 0.5 to 0.6
  s on `benes_8x8_flat` and `multiportmmi_8x8`, 1.3 s of 5.9 s on
  `heater_s_mod`, 2.2 s of 22 s on `cascade_16_diagonal`, 12.3 s of 37.7
  s on `benes_32x32_flat` with tiles. Larger circuits were not measured.
- Directions of 2026-12-16, chosen while the check was built into the
  run and not by the project owner; each can change without a record:
  - The SUMMARY line gets no field for the check. The verdict (`ok=no`
    and its phrase with the first three findings),
    `RoutingFlowStats.gds_connectivity_failures`, the log line, a
    warning per finding and the report under `connectivity` in
    `build/verification/<benchmark>_gds_verification.json` show it. The
    design of issue 55 proposed a field `gds_errors`; the pinned lines
    it would move outweigh its use.
  - The check reads the circuit as the run was given it, never a record
    of the routing.
  - The file is read once for this check and for the check of the
    lengths, which stays tied to matching.
  - What the check holds a file to stays what `verify/gds_connectivity.py`
    held before it entered the run: every layer of a foreign instance
    counts, lost centre-line paths are a failure of the length check
    only, and an added instance that carries fewer nets than it has
    pairs of ports is a note.
  - A run stopped after one route for debugging
    (`debug_stop_after_route_index`) is not checked and says so: its
    file holds only the nets routed up to the stop and is no result. No
    other setting turns the check off.
  - In the result of a circuit read from a GDS, the instances the router
    added carry their name and their cell its port records, as in the
    router's own file (`circuits/gds_result.py`). Before, the check
    could not see a crossing there; the writer was changed and not the
    rule.
  - An instance of a user's GDS without a name stays without one in the
    result. The view of the written file names it by the function the
    reader names it by (`gds/instance_names.py`), so the checks find the
    instances of the netlist in such a file.
  - What the top cell of a given GDS draws on the route layer itself is
    read from the given file and counts as a foreign instance, not as a
    route.
- `docs/PURPOSE.md` section 2 and `docs/ARCHITECTURE.md` 2.14 and 2.16
  say what is read from the file; clearance is not.
