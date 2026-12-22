"""What a run found out about its result, as the data the page shows beside the layout.

Nothing here is computed by rules of the page: every number is read from
what the run wrote. The process of a run makes these data when its run
has ended (`child`), so the server of the page only hands them on.

**The length of a net** is measured in the written GDS by the measure of
the command `lengths` (`verify.gds_lengths.rows_of_the_file`), for the
nets of the circuit as it was given. A net that runs through a pre-placed
crossing grid has no length of its own there: it is drawn in pieces, and
the tiles between them are not measured. Such a net has `length_um` null,
the number of its pieces, and `pieces_um`, the sum of the pieces when each
was measured. `total_um` is the sum of the lengths of the nets that have
one, as `lengths` sums them; no piece is in it.

**The report of the check of the written file**,
`verification/<name>_gds_verification.json` beside the GDS, has two
parts, and each is taken only when it says that it is of this layout.

- `connectivity`: the crossings of a net (the added instances it shares
  with another net), whether the file joins its two ports, and the
  findings, each with a place (`at`) when the check names one. Without
  this part, with a part of another layout or circuit, and when the check
  was not made (`not_checked`), crossings and connection are unknown
  (null), not 0.
- `lengths`, there only when path-length matching ran: what does not
  hold (`failures`), the groups with their spread and between which nets
  it is, the tolerance, and the counts of the run (`groups` counts the
  matched groups, not the outputs). A spread is judged against the
  tolerance only when the report says its spreads were judged.

The report as a whole is taken only when it is not older than the GDS:
its name is the same for every run of a circuit, and a run that ends
before the check leaves the report of an earlier run where it was. What
could not be taken is said in `notes`; the lengths do not need the report.

    {"nets": [{"net": "n_a_to_b", "length_um": 68.222, "pieces": 0, "pieces_um": null,
               "why": "", "crossings": 2, "connected": true}],
     "total_um": 68.222,
     "circuit_checked": true,
     "findings": [{"kind": "meet_without_crossing", "text": "...", "nets": ["n_a_to_b"],
                   "at": [12.5, 40.0]}],
     "lengths": {"failures": [], "groups": 1, "over_tolerance": 0, "declared_unmatched": 0,
                 "tolerance_um": 0.002, "judged": true},
     "groups": [{"name": "combiner", "kind": "group", "spread_um": 0.0016,
                 "between": "...", "within_tolerance": true, "declared_unmatched": false}],
     "measure": "path", "notes": []}

Micrometres, in the coordinates of the layout the circuit data are in.
"""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from pathlib import Path
from typing import TypedDict, cast

from gdsfactory.schematic import Schematic

from photonic_router.circuits.gds_source import OWN_SHAPES_INSTANCE
from photonic_router.flow_gds_check import gds_check_report_file
from photonic_router.verify.gds_connectivity import is_crossing
from photonic_router.verify.gds_lengths import (
    GdsFileView,
    NetEnds,
    given_top_shapes,
    net_ends_of_schematic,
    rows_of_the_file,
)

#: digits after the point of a micrometre that are sent of a length and a place: a nanometre
_DIGITS = 3
#: a report larger than this is not read (the one of `benes_64x64_flat` has 0.6 MiB)
MAX_REPORT_BYTES = 64 * 1024 * 1024


class NetOfResult(TypedDict):
    """One net of the circuit in the result of a run."""

    net: str
    #: the measured length; None for a net in pieces and for one that could not be measured
    length_um: float | None
    #: the number of pieces of a net through a crossing grid; 0 for a net with a line of its own
    pieces: int
    #: the sum of the measured pieces; None without pieces or when one could not be measured
    pieces_um: float | None
    #: why the net has no length; empty when it has one
    why: str
    #: the added instances it shares with another net; None when the report does not say
    crossings: int | None
    #: whether the file joins its two ports; None when the report does not say
    connected: bool | None


class Group(TypedDict):
    """One matched group, or the outputs of the circuit, as the check of the lengths has it."""

    name: str
    kind: str
    #: as the report has it, not rounded: it is read against a tolerance of nanometres
    spread_um: float | None
    between: str
    #: None when the check reported the spread and did not judge it
    within_tolerance: bool | None
    declared_unmatched: bool


class LengthsCheck(TypedDict):
    """The check of the lengths of the written file, as its report counts it."""

    #: what does not hold, one text each
    failures: list[str]
    #: the matched groups, as the SUMMARY line counts them (`plm_groups`); None when not said
    groups: int | None
    over_tolerance: int | None
    declared_unmatched: int | None
    tolerance_um: float | None
    #: whether the spreads were judged against the tolerance
    judged: bool


class Finding(TypedDict):
    """One thing the written file does not hold of the circuit."""

    kind: str
    text: str
    nets: list[str]
    #: where it is, x and y; None when the check names no place
    at: list[float] | None


class ResultData(TypedDict):
    """What a run found out about its result (see the module)."""

    nets: list[NetOfResult]
    #: the sum of the lengths of the nets that have one; None when the file was not measured
    total_um: float | None
    #: whether the part of the report about the circuit belongs to the layout and was taken
    circuit_checked: bool
    findings: list[Finding]
    #: the part of the report about the lengths; None when there is none for this layout
    lengths: LengthsCheck | None
    groups: list[Group]
    #: what the lengths were read from: `path`, `sides`, or empty when the file was not measured
    measure: str
    notes: list[str]


class _GroupRow(TypedDict, total=False):
    """A group as the report holds it; read from a file, so no value is taken on trust."""

    name: object
    kind: object
    spread_um: object
    between: object
    within_tolerance: object
    declared_unmatched: object


class _FindingRow(TypedDict, total=False):
    """A finding as the report holds it."""

    kind: object
    text: object
    nets: object
    at_um: object


class _NetRow(TypedDict, total=False):
    """A net as the report holds it."""

    net: object
    connected: object


class _Summary(TypedDict, total=False):
    """The counts of a part of the report that the page reads."""

    gds_file: object
    nets: object
    groups: object
    groups_over_tolerance: object
    groups_declared_unmatched: object
    spread_tolerance_um: object
    spreads_judged: object


class _Part(TypedDict, total=False):
    """One part of a report of the file check, `connectivity` or `lengths`."""

    summary: object
    crossings: object
    nets: object
    findings: object
    failures: object
    groups: object


class _Report(TypedDict, total=False):
    """A report of the file check."""

    connectivity: object
    lengths: object


def report_file_of(gds_file: Path, name: str) -> Path:
    """The report of the check of the written file for the run `name` that wrote `gds_file`.

    A run writes its layout into its output directory and the report below it.
    """
    return gds_check_report_file(gds_file.parent, name)


def _number(value: object) -> float | None:
    """`value` as a number that can be sent; None for anything else.

    A report can hold what JSON does not know (`NaN`, `Infinity`) and
    whole numbers no float holds; neither is a number of the page.
    """
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    return number if math.isfinite(number) else None


def _count(value: object) -> int | None:
    return value if isinstance(value, int) and not isinstance(value, bool) else None


def _rounded(value: float | None) -> float | None:
    return None if value is None else round(value, _DIGITS)


def _measured(view: GdsFileView, nets: Mapping[str, NetEnds]) -> tuple[list[NetOfResult], float]:
    """Every net of `nets` as the file has it, and the sum of the lengths of the whole ones."""
    lengths, _drawings, net_of_piece = rows_of_the_file(view, nets)
    pieces: dict[str, list[float | None]] = {}
    for piece, net in net_of_piece.items():
        pieces.setdefault(net, []).append(lengths[piece].length_um)
    rows: list[NetOfResult] = []
    total = 0.0
    for name in nets:
        length = lengths[name]
        mine = pieces.get(name, [])
        whole = [one for one in mine if one is not None]
        total += length.length_um or 0.0
        rows.append(
            NetOfResult(
                net=name,
                length_um=_rounded(length.length_um),
                pieces=len(mine),
                pieces_um=_rounded(sum(whole)) if mine and len(whole) == len(mine) else None,
                why=length.reason,
                crossings=None,
                connected=None,
            )
        )
    return rows, total


def _as_group(row: _GroupRow, judged: bool) -> Group:
    within = row.get("within_tolerance")
    return Group(
        name=str(row.get("name", "")),
        kind=str(row.get("kind", "")),
        spread_um=_number(row.get("spread_um")),
        between=str(row.get("between", "")),
        # a check that did not judge writes true for every group: that is no verdict
        within_tolerance=within if judged and isinstance(within, bool) else None,
        declared_unmatched=row.get("declared_unmatched") is True,
    )


def _names(value: object) -> list[str]:
    return [str(one) for one in value] if isinstance(value, list) else []


def _as_finding(row: _FindingRow) -> Finding:
    at = row.get("at_um")
    place = [_number(one) for one in at] if isinstance(at, list) and len(at) == 2 else []
    known = [round(one, _DIGITS) for one in place if one is not None]
    return Finding(
        kind=str(row.get("kind", "")),
        text=str(row.get("text", "")),
        nets=_names(row.get("nets")),
        at=known if len(known) == 2 else None,
    )


def _tables(value: object) -> list[object]:
    """The tables in the list `value`; none when it is no list.

    The caller reads them as a record whose values are all unchecked.
    """
    return [row for row in value if isinstance(row, dict)] if isinstance(value, list) else []


def _part_of_this_layout(
    report: _Report, key: str, gds_file: Path
) -> tuple[_Part | None, _Summary, str]:
    """The part `key` of `report` when it says it is of `gds_file`, its counts, or why not.

    No part and no reason: the report has no such part.
    """
    part = report.get(key)
    if not isinstance(part, dict):
        return None, _Summary(), ""
    summary = part.get("summary")
    of = summary.get("gds_file") if isinstance(summary, dict) else None
    if not isinstance(of, str):
        return (
            None,
            _Summary(),
            f"the part `{key}` of the report does not say which layout it is of and is not shown",
        )
    try:
        this_layout = Path(of).resolve() == gds_file.resolve()
    except (OSError, ValueError):
        # what the report names is no path (a NUL in it): then it is not this layout
        this_layout = False
    if not this_layout:
        return (
            None,
            _Summary(),
            f"the part `{key}` of the report is of another layout ({of[:200]!r}) and is not shown",
        )
    return cast("_Part", part), cast("_Summary", summary), ""


def _read_report(gds_file: Path, name: str) -> tuple[_Report | None, str]:
    """The report of the run that wrote `gds_file`, or why none is taken."""
    file = report_file_of(gds_file, name)
    try:
        written = gds_file.stat().st_mtime_ns
    except OSError as error:
        return None, (
            f"the layout is not there any more ({error}): which report belongs to it is not known"
        )
    try:
        of_the_report = file.stat()
        if of_the_report.st_mtime_ns < written:
            return None, (
                f"no report of the file check belongs to this layout: the one there ({file}) "
                "is older than the layout, so it is of an earlier run and is not shown"
            )
        if of_the_report.st_size > MAX_REPORT_BYTES:
            return None, (
                f"the report of the file check ({file}) has {of_the_report.st_size} bytes, "
                f"more than the {MAX_REPORT_BYTES} that are read, and is not shown"
            )
        report = json.loads(file.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None, f"the run wrote no report of the file check ({file})"
    except (OSError, ValueError, RecursionError) as error:
        return None, (
            f"the report of the file check cannot be read ({file}): "
            f"{type(error).__name__}: {str(error)[:200]}"
        )
    if not isinstance(report, dict):
        return None, f"the report of the file check is not a table ({file})"
    return cast("_Report", report), ""


def _circuit_in(
    part: _Part, summary: _Summary, rows: list[NetOfResult]
) -> tuple[list[Finding], str]:
    """Write crossings and connection of `part` into `rows`; its findings, or why it is not taken.

    The part is of another circuit when it counts other nets than the
    circuit has. When the check was not made (`not_checked`) its findings
    are given and crossings and connection stay unknown.
    """
    findings = [
        _as_finding(row) for row in cast("list[_FindingRow]", _tables(part.get("findings")))
    ]
    if any(finding["kind"] == "not_checked" for finding in findings):
        return findings, ""
    counted = _count(summary.get("nets"))
    if counted != len(rows):
        return [], (
            f"the part `connectivity` of the report counts {counted} nets and the circuit has "
            f"{len(rows)}: it is of another circuit and is not shown"
        )
    crossings: dict[str, int] = {}
    through = part.get("crossings")
    for nets in (through if isinstance(through, dict) else {}).values():
        if isinstance(nets, list) and is_crossing(nets):
            for net in nets:
                crossings[str(net)] = crossings.get(str(net), 0) + 1
    connected = {
        # a row that does not say is not a net that is not connected
        str(row.get("net")): joined
        for row in cast("list[_NetRow]", _tables(part.get("nets")))
        if isinstance(joined := row.get("connected"), bool)
    }
    for row in rows:
        row["crossings"] = crossings.get(row["net"], 0)
        row["connected"] = connected.get(row["net"])
    return findings, ""


def _lengths_in(part: _Part, summary: _Summary) -> tuple[LengthsCheck, list[Group]]:
    judged = summary.get("spreads_judged") is True
    check = LengthsCheck(
        failures=_names(part.get("failures")),
        groups=_count(summary.get("groups")),
        over_tolerance=_count(summary.get("groups_over_tolerance")),
        declared_unmatched=_count(summary.get("groups_declared_unmatched")),
        tolerance_um=_number(summary.get("spread_tolerance_um")),
        judged=judged,
    )
    groups = [
        _as_group(row, judged) for row in cast("list[_GroupRow]", _tables(part.get("groups")))
    ]
    return check, groups


def _view_of(gds_file: Path, given_gds: Path | None, notes: list[str]) -> GdsFileView | None:
    """The written file as the check of the run reads it, or None with the reason in `notes`."""
    given_top = None
    try:
        # as the check of the run: what the top cell of a circuit from a GDS draws is no route
        given_top = None if given_gds is None else given_top_shapes(given_gds, OWN_SHAPES_INSTANCE)
    except ValueError as error:
        notes.append(
            f"what the given GDS draws itself is not known ({error}): its shapes are measured "
            "as routes"
        )
    try:
        return GdsFileView.read(gds_file, given_top=given_top)
    except (OSError, ValueError) as error:
        notes.append(f"the lengths cannot be measured: {error}")
        return None


def _unmeasured(nets: Mapping[str, NetEnds]) -> list[NetOfResult]:
    return [
        NetOfResult(
            net=net,
            length_um=None,
            pieces=0,
            pieces_um=None,
            why="",
            crossings=None,
            connected=None,
        )
        for net in nets
    ]


def result_data(
    gds_file: Path, name: str, schematic: Schematic, given_gds: Path | None = None
) -> ResultData:
    """What the run `name` found out about the layout it wrote into `gds_file`.

    `schematic` is the circuit as it was given; `given_gds` its file when
    it was read from a GDS (`circuits.is_gds_circuit`). The GDS is read
    once more, for its lengths. Whatever cannot be measured or taken is
    said in `notes`, and the rest is given: no error of a file ends this.
    """
    notes: list[str] = []
    nets: dict[str, NetEnds] = {}
    try:
        nets = net_ends_of_schematic(schematic)
    except ValueError as error:
        notes.append(
            f"the nets of the circuit cannot be named, so nothing is said per net: {error}"
        )
    view = _view_of(gds_file, given_gds, notes) if nets else None
    rows, total = (_unmeasured(nets), None) if view is None else _measured(view, nets)
    found = ResultData(
        nets=rows,
        total_um=_rounded(total),
        circuit_checked=False,
        findings=[],
        lengths=None,
        groups=[],
        measure="" if view is None else ("path" if view.has_paths else "sides"),
        notes=notes,
    )
    report, why = _read_report(gds_file, name)
    if report is None:
        notes.append(why)
        return found
    circuit, counts, why = _part_of_this_layout(report, "connectivity", gds_file)
    if circuit is not None:
        found["findings"], why = _circuit_in(circuit, counts, rows)
        found["circuit_checked"] = not why
    if why:
        notes.append(why)
    lengths, counts, why = _part_of_this_layout(report, "lengths", gds_file)
    if lengths is not None:
        found["lengths"], found["groups"] = _lengths_in(lengths, counts)
    if why:
        notes.append(why)
    return found
