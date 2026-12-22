"""What a run found out about its result, as the data the page shows beside the layout.

Nothing here is computed by the page's own rules: every number is read
from what the run wrote.

**The length of a net** is measured in the written GDS by the measure of
the command `lengths` (`verify.gds_lengths.GdsFileView`). A net that runs
through a pre-placed crossing grid has no length of its own there: it is
drawn in pieces, and the tiles between them are not measured. Such a net
has `length_um` null, the number of its pieces, and `pieces_um`, the sum
of the pieces that were measured.

**Crossings, connection and findings** are read from the report of the
check of the written file, `verification/<name>_gds_verification.json`
beside the GDS. The crossings of a net are the added instances that two
or more nets run through, as the summary of that report counts them. A
finding has a place (`at`) when the check names one.

**Matched groups** are the groups of the same report and are there only
when path-length matching ran: the spread of each and between which nets
it is. The members of a group and its target are in no report.

The report is taken only when it is not older than the GDS: its name is
the same for every run of a circuit, and a run that ends before the check
leaves the report of an earlier run where it was. What could not be taken
is said in `notes`.

    {"nets": [{"net": "n_a_to_b", "length_um": 68.222, "pieces": 0, "pieces_um": null,
               "why": "", "crossings": 2, "connected": true}],
     "groups": [{"name": "combiner", "kind": "group", "spread_um": 0.004,
                 "between": "...", "within_tolerance": true, "declared_unmatched": false}],
     "findings": [{"kind": "meet_without_crossing", "text": "...", "nets": ["n_a_to_b"],
                   "at": [12.5, 40.0]}],
     "checked": true, "measure": "path", "notes": []}

Micrometres, in the coordinates of the layout the circuit data are in.
"""

from __future__ import annotations

import json
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import TypedDict, cast

from photonic_router.flow_gds_check import gds_check_report_file
from photonic_router.ui.circuit_data import Net
from photonic_router.verify.gds_connectivity import is_crossing
from photonic_router.verify.gds_lengths import GdsFileView, NetEnds

#: digits after the point of a micrometre that are sent: a nanometre
_DIGITS = 3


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
    #: the added instances it shares with another net; None without the report of the file check
    crossings: int | None
    #: whether the file joins its two ports; None without the report
    connected: bool | None


class Group(TypedDict):
    """One matched group, or the outputs of the circuit, as the check of the lengths judged it."""

    name: str
    kind: str
    spread_um: float | None
    between: str
    within_tolerance: bool | None
    declared_unmatched: bool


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
    groups: list[Group]
    findings: list[Finding]
    #: whether a report of the file check belongs to the layout: crossings, connection,
    #: findings and groups are known only then
    checked: bool
    #: what the lengths were read from: `path`, `sides`, or empty when the file was not measured
    measure: str
    notes: list[str]


class _OfTheReport(TypedDict):
    crossings: dict[str, int]
    connected: dict[str, bool]
    groups: list[Group]
    findings: list[Finding]


def report_file_of(gds_file: Path, name: str) -> Path:
    """The report of the check of the written file for the run `name` that wrote `gds_file`.

    A run writes its layout into its output directory and the report below it.
    """
    return gds_check_report_file(gds_file.parent, name)


def ends_of(nets: Iterable[Net]) -> tuple[dict[str, NetEnds], list[str]]:
    """The two ports of every net of the circuit data, by net name, and the nets that have none.

    An end of a net is `<instance>,<port>`; a net whose end is not, and a
    second net of a name, is named in the second value and is not measured.
    """
    ends: dict[str, NetEnds] = {}
    left_out: list[str] = []
    for net in nets:
        pair = []
        for end in (net["from"], net["to"]):
            instance, comma, port = end.partition(",")
            if comma and instance and port:
                pair.append((instance, port))
        if len(pair) != 2 or net["name"] in ends or not net["name"]:
            left_out.append(net["name"])
            continue
        ends[net["name"]] = (pair[0], pair[1])
    return ends, left_out


def _rounded(value: float | None) -> float | None:
    return None if value is None else round(value, _DIGITS)


def _measured(view: GdsFileView, nets: Mapping[str, NetEnds]) -> list[NetOfResult]:
    rows: list[NetOfResult] = []
    for name, ends in nets.items():
        length = view.net_length(name, ends)
        pieces = [] if length.measured else view.grid_pieces(name, ends)
        of_pieces = [
            None if piece.ends is None else view.net_length(piece.name, piece.ends).length_um
            for piece in pieces
        ]
        whole = [one for one in of_pieces if one is not None]
        rows.append(
            NetOfResult(
                net=name,
                length_um=_rounded(length.length_um),
                pieces=len(pieces),
                pieces_um=_rounded(sum(whole)) if pieces and len(whole) == len(pieces) else None,
                why=length.reason,
                crossings=None,
                connected=None,
            )
        )
    return rows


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


class _Report(TypedDict, total=False):
    """The parts of a report of the file check the page shows."""

    connectivity: object
    lengths: object


def _as_group(row: _GroupRow) -> Group:
    spread, within = row.get("spread_um"), row.get("within_tolerance")
    return Group(
        name=str(row.get("name", "")),
        kind=str(row.get("kind", "")),
        spread_um=_rounded(float(spread)) if isinstance(spread, (int, float)) else None,
        between=str(row.get("between", "")),
        within_tolerance=within if isinstance(within, bool) else None,
        declared_unmatched=row.get("declared_unmatched") is True,
    )


def _names(value: object) -> list[str]:
    return [str(one) for one in value] if isinstance(value, list) else []


def _as_finding(row: _FindingRow) -> Finding:
    at = row.get("at_um")
    place = (
        [round(float(at[0]), _DIGITS), round(float(at[1]), _DIGITS)]
        if isinstance(at, list)
        and len(at) == 2
        and all(isinstance(one, (int, float)) for one in at)
        else None
    )
    return Finding(
        kind=str(row.get("kind", "")),
        text=str(row.get("text", "")),
        nets=_names(row.get("nets")),
        at=place,
    )


def _tables(of: object, name: str) -> list[object]:
    """The tables in the list `name` of the part `of` of a report; none when it has no such list.

    The caller reads them as a record whose values are all unchecked.
    """
    value = of.get(name) if isinstance(of, dict) else None
    return [row for row in value if isinstance(row, dict)] if isinstance(value, list) else []


def _of_the_report(report: _Report) -> _OfTheReport:
    """What the page shows of a report of the file check; a part that is not there is empty."""
    connectivity, lengths = report.get("connectivity"), report.get("lengths")
    crossings: dict[str, int] = {}
    through = connectivity.get("crossings") if isinstance(connectivity, dict) else None
    for nets in (through if isinstance(through, dict) else {}).values():
        if isinstance(nets, list) and is_crossing(nets):
            for net in nets:
                crossings[str(net)] = crossings.get(str(net), 0) + 1
    return _OfTheReport(
        crossings=crossings,
        connected={
            # a row that does not say is not a net that is not connected
            str(row.get("net")): connected
            for row in cast("list[_NetRow]", _tables(connectivity, "nets"))
            if isinstance(connected := row.get("connected"), bool)
        },
        groups=[_as_group(row) for row in cast("list[_GroupRow]", _tables(lengths, "groups"))],
        findings=[
            _as_finding(row) for row in cast("list[_FindingRow]", _tables(connectivity, "findings"))
        ],
    )


def _read_report(gds_file: Path, name: str) -> tuple[_OfTheReport | None, str]:
    """The report of the run that wrote `gds_file`, or why none is taken."""
    file = report_file_of(gds_file, name)
    try:
        if file.stat().st_mtime_ns < gds_file.stat().st_mtime_ns:
            return None, (
                f"no report of the file check belongs to this layout: the one there ({file}) "
                "is older than the layout, so it is of an earlier run and is not shown"
            )
        report = json.loads(file.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None, f"the run wrote no report of the file check ({file})"
    except (OSError, ValueError) as error:
        return None, f"the report of the file check cannot be read ({file}): {error}"
    if not isinstance(report, dict):
        return None, f"the report of the file check is not a table ({file})"
    return _of_the_report(cast("_Report", report)), ""


def result_data(gds_file: Path, name: str, nets: Iterable[Net]) -> ResultData:
    """What the run `name` found out about the layout it wrote into `gds_file`.

    `nets` are the nets of the circuit data (`name`, `from`, `to`). The GDS
    is read once more, for its lengths. A file that cannot be measured and
    a report that cannot be taken are said in `notes`; the rest is given.
    """
    ends, left_out = ends_of(nets)
    notes = (
        [f"{len(left_out)} net(s) have no two ports of their own name and are not measured"]
        if left_out
        else []
    )
    rows: list[NetOfResult] = []
    measure = ""
    try:
        view = GdsFileView.read(gds_file)
    except (OSError, ValueError) as error:
        notes.append(f"the lengths cannot be measured: {error}")
    else:
        rows = _measured(view, ends)
        measure = "path" if view.has_paths else "sides"
    report, why = _read_report(gds_file, name)
    if report is None:
        notes.append(why)
        return ResultData(
            nets=rows, groups=[], findings=[], checked=False, measure=measure, notes=notes
        )
    if not rows:
        rows = [
            NetOfResult(
                net=net,
                length_um=None,
                pieces=0,
                pieces_um=None,
                why="",
                crossings=None,
                connected=None,
            )
            for net in ends
        ]
    for row in rows:
        row["crossings"] = report["crossings"].get(row["net"], 0)
        row["connected"] = report["connected"].get(row["net"])
    return ResultData(
        nets=rows,
        groups=report["groups"],
        findings=report["findings"],
        checked=True,
        measure=measure,
        notes=notes,
    )
