"""The yardstick table for path-length matching (design note 0010, 4.3; note 0011, 1.4).

Usage: plm_yardstick_report.py <results_root>

Prints, from the archives of scripts/results/plm_yardstick.sh under
<results_root>, three Markdown tables and one number. Nothing here is
compared with a pin and nothing is a verdict: the state of a case and
its compared quantities are those of scripts/results/plm_yardstick_table.py
(`docs/plm_yardstick.json`); every other column is shown, not judged.

The cases. Per case its state, and for a matched case, each from the
archive of its run:

- the arrival every output is matched to, and the longest net before the
  matching: `path_length_analysis.output_matching.target_output_arrival_um`
  of the GDS meta information; the length of each net read from the
  written file (`<case>_gds_verification.json`, decision 0015) less the
  meander drawn on it (`meander_insertion_report`);
- the meander length (`meander_inserted_um`) and the total length measured
  in the file, the sum of the nets of that report;
- the bends per net, least to most over the nets: the absolute turning of
  the centre-line path of a net in the file (layer 201/0), in quarter
  turns. The path is the polygon's centre line to under 2 nm (the check of
  the file holds that), so this is the turning of a side of the polygon;
- the U-turns of all combs, the most in one comb, the nets that carry a
  comb and the summed area of the comb boxes: the line `drawn combs:` of
  the log (scripts/results/run_counting_combs.py), from the plans of the
  drawn combs;
- the largest spread measured in the file over the groups and over the
  outputs, in nm, the failures of the check of the file, and the times.

A case that is not matched has no written file with matching and no drawn
comb; its cells are empty.

Beside ELITE. For the seven cases after ELITE, the reference line of note
0010, section 4.3, computed here from the vendored `final_paths.txt`
(`benchmarks/elite.py`): ELITE's committed paths drawn with arcs of 5 um,
the largest radius every one of them admits. It favours ELITE by the
smaller radius (the cases route with 10 um). Comparable are: matched or
not, each in its own measure; the bends per net; the total length against
that line. ELITE's own lengths and targets count a corner as sharp and
are not comparable with a length here; its run time is not known.

Why a case is not matched. The state of each case is read, never
assumed: whichever case is `routed and not matched` in this root has the
rows, whichever is `not routed` the line of its log.

- For a case that is routed and not matched, from the report of its
  matching (`<case>_failed_matching.json` in the archive, written by
  `flow_plm.report_failed_path_length_matching`), one row per net that
  keeps a residual over the tolerance
  (`path_length_analysis.path_length_acceptance.failed_groups[].failures[]`):
  its group, the length it needs (`requested_extra_length_um`), the
  planner's status (`meander_status`), and from the room report
  (`meander_insertion_report.room`, the entry of the net) what one comb
  adds to the net at least (`one_comb_extra_um`), the same read without
  the height limit (`one_comb_extra_without_height_limit_um`), and who
  holds the room: per strip (one side of one straight; the two with the
  longest comb, then the deepest) the comb and `comb_holders`, or the
  free depth and `free_depth_holders` where no comb was accepted. The
  last column has the ways on other nets that the planner tried for the
  net (`candidate_requests`), per net what was asked of it and what one
  comb adds to it at least. A group whose realized arrivals differ and
  that has no such net (`realized_failed_groups`) has a row with its
  spread.
- The room report has a lower bound and no upper bound: one comb adds at
  least the number, several combs add more, and that sum is not read
  (`MeanderNetRoom`). The table has no "at most".
- For a case that is not routed: the last line of its log, as it is. It
  is shown and nothing is read from its words.

The one number: the smallest column pitch at which
`cascade_16_folded_compact` matches, read from
<results_root>/compact_fold_pitch_sweep.json when
scripts/results/compact_fold_pitch_sweep.py wrote it there.
"""

from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import itertools

import plm_yardstick_table as yardstick
from plm_table import fmt
from table import latest_runs

REFERENCE_ARC_RADIUS_UM = 5.0
SWEEP_NAME = "compact_fold_pitch_sweep.json"


def comb_cells(log_path: Path) -> dict:
    """The line `drawn combs:` of a log, as `scripts/results/run_counting_combs.py` prints it."""
    if not log_path.exists():
        return {}
    lines = re.findall(r"drawn combs: (.*)$", log_path.read_text(errors="replace"), re.MULTILINE)
    if not lines:
        return {}
    fields = dict(part.split("=", 1) for part in lines[-1].split() if "=" in part)
    return {
        "comb_nets": int(fields["nets"]),
        "u_turns": int(fields["u_turns"]),
        "most_u_turns": int(fields["most_u_turns"]),
        "comb_box_area_um2": float(fields["box_area_um2"]),
    }


def quarter_turns(points: list[tuple[float, float]]) -> float:
    """The absolute turning of a line through `points`, in quarter turns."""
    turning = 0.0
    headings = [
        math.atan2(y1 - y0, x1 - x0)
        for (x0, y0), (x1, y1) in itertools.pairwise(points)
        if (x0, y0) != (x1, y1)
    ]
    for before, after in itertools.pairwise(headings):
        turning += abs(math.remainder(after - before, 2 * math.pi))
    return turning / (math.pi / 2)


def _info_of(gds: Path) -> dict:
    """The meta information `kfactory:info` of the top cell of a written file."""
    import klayout.db as kdb

    layout = kdb.Layout()
    layout.read(str(gds))
    top = next(cell for cell in layout.each_cell() if cell.is_top())
    info = next((meta.value for meta in top.each_meta_info() if meta.name == "kfactory:info"), {})
    return info if isinstance(info, dict) else {}


def bends_per_net(gds: Path) -> dict[str, int]:
    """Quarter turns of each net of a written file, from its centre-line paths.

    The paths are read by the reader of the length check
    (`photonic_router.verify.gds_lengths.GdsFileView`), which joins the
    pieces of a line in the order of their numbers, so the turn at a cut
    counts. A name whose pieces are no one line has no cell.
    """
    if str(REPO_ROOT / "python") not in sys.path:
        sys.path.insert(0, str(REPO_ROOT / "python"))
    from photonic_router.verify.gds_lengths import GdsFileView

    return {
        name: round(quarter_turns([(float(x), float(y)) for x, y in path.points]))
        for name, path in GdsFileView.read(gds).paths.items()
        if not path.reason
    }


def file_cells(run: Path) -> dict:
    """What the written file of a matched run says: arrivals, lengths, bends."""
    gds = next(run.glob("routed_*.gds"), None)
    report = next(run.glob("*_gds_verification.json"), None)
    if gds is None or report is None:
        return {}
    info = _info_of(gds)
    lengths = {
        net["net"]: net["length_um"]
        for net in json.loads(report.read_text())["lengths"]["nets"]
        if net.get("length_um") is not None
    }
    drawn = {
        entry["edge"]["net_name"]: float(entry["extra_length_um"])
        for entry in (info.get("meander_insertion_report") or {}).get(
            "realized_extra_length_um_by_edge", []
        )
    }
    outputs = (info.get("path_length_analysis") or {}).get("output_matching") or {}
    bends = bends_per_net(gds)
    return {
        "target_output_arrival_um": outputs.get("target_output_arrival_um"),
        "longest_net_before_um": max(
            (length - drawn.get(net, 0.0) for net, length in lengths.items()), default=None
        ),
        "file_length_um": sum(lengths.values()) if lengths else None,
        "bends_least": min(bends.values(), default=None),
        "bends_most": max(bends.values(), default=None),
    }


#: how many strips of one net a row shows, as the message of a failed matching does
STRIPS_PER_NET = 2
#: how much of the last line of a log is shown
LAST_LINE_CHARS = 300


def _net_name(edge: object) -> str:
    return str(edge.get("net_name", "?")) if isinstance(edge, dict) else "?"


def _strip_text(strip: dict) -> str:
    """One side of one straight: the comb read there and what bounds it, or the free depth."""
    where = f"{strip.get('side', '?')} of the straight of {fmt(strip.get('run_length_um'), 2)} um"
    comb = strip.get("comb")
    if isinstance(comb, dict):
        holders = ", ".join(str(holder) for holder in strip.get("comb_holders") or []) or "--"
        return (
            f"{where}: one comb of {fmt(comb.get('extra_um'), 2)} um "
            f"({comb.get('u_turns')} U-turns of {fmt(comb.get('amplitude_um'), 2)} um), "
            f"bounded by {holders}"
        )
    holders = ", ".join(str(holder) for holder in strip.get("free_depth_holders") or []) or "--"
    return (
        f"{where}: no comb, {fmt(strip.get('free_depth_um'), 2)} um deep is free, held by {holders}"
    )


def _room_text(net_room: dict | None, room: dict) -> str:
    """Who holds the room of one net, from its entry of the room report."""
    if net_room is None:
        return "the room report has no entry for the net"
    strips = [strip for strip in net_room.get("strips") or [] if isinstance(strip, dict)]
    if not strips:
        return (
            f"no straight is long enough for a comb (the longest is "
            f"{fmt(net_room.get('longest_straight_um'), 2)} um, the smallest comb replaces "
            f"{fmt(room.get('narrowest_comb_um'), 2)} um)"
        )

    def order(strip: dict) -> tuple[float, float]:
        comb = strip.get("comb")
        extra_um = float(comb.get("extra_um", 0.0)) if isinstance(comb, dict) else 0.0
        return (-extra_um, -float(strip.get("free_depth_um", 0.0)))

    strips.sort(key=order)
    shown = "; ".join(_strip_text(strip) for strip in strips[:STRIPS_PER_NET])
    more = len(strips) - STRIPS_PER_NET
    return shown + (f"; {more} more strip(s)" if more > 0 else "")


def _other_ways(net: str, requests: list, room_of: dict[str, dict]) -> list[str]:
    """The ways on other nets the planner tried for `net`, each once, in its order."""
    ways: list[str] = []
    for entry in requests:
        if not isinstance(entry, dict) or _net_name(entry.get("edge")) != net:
            continue
        for candidate in entry.get("candidates") or []:
            names = [_net_name(edge) for edge in candidate.get("edges") or []]
            if all(name == net for name in names):
                continue
            asked = candidate.get("requested_total_um") or []
            parts = []
            for index, name in enumerate(names):
                one_comb = room_of.get(name, {}).get("one_comb_extra_um")
                asked_um = asked[index] if index < len(asked) else None
                parts.append(f"{name} (asked {fmt(asked_um, 2)}, one comb {fmt(one_comb, 2)})")
            way = " and ".join(parts)
            if way not in ways:
                ways.append(way)
    return ways


def failed_matching_cells(run: Path) -> dict:
    """What the report of a failed matching in an archive says, for the table of the reasons.

    `{}` when the archive has no `*_failed_matching.json`. Else `comb`,
    the four lengths the room was read under, and `nets`, one entry per
    net over the tolerance and per group that only differs in its
    realized arrivals. Keys the file does not hold give empty cells.
    """
    file = next(run.glob("*_failed_matching.json"), None)
    if file is None:
        return {}
    report = json.loads(file.read_text())
    insertion = report.get("meander_insertion_report") or {}
    room = insertion.get("room") or {}
    room_of = {_net_name(net.get("edge")): net for net in room.get("nets") or []}
    acceptance = (report.get("path_length_analysis") or {}).get("path_length_acceptance") or {}
    requests = report.get("candidate_requests") or []
    nets: list[dict] = []
    groups_with_a_net = set()
    for group in acceptance.get("failed_groups") or []:
        for failure in group.get("failures") or []:
            name = _net_name(failure.get("edge"))
            net_room = room_of.get(name)
            groups_with_a_net.add(group.get("node_name"))
            nets.append(
                {
                    "group": group.get("node_name"),
                    "net": name,
                    "need_um": failure.get("requested_extra_length_um"),
                    "status": failure.get("meander_status"),
                    "one_comb_um": (net_room or {}).get("one_comb_extra_um"),
                    "one_comb_without_limit_um": (net_room or {}).get(
                        "one_comb_extra_without_height_limit_um"
                    ),
                    "room": _room_text(net_room, room),
                    "other_ways": _other_ways(name, requests, room_of),
                }
            )
    for group in acceptance.get("realized_failed_groups") or []:
        if group.get("node_name") not in groups_with_a_net:
            nets.append(
                {
                    "group": group.get("node_name"),
                    "net": None,
                    "realized_spread_um": group.get("realized_arrival_spread_um"),
                }
            )
    return {
        "comb": {
            key: room.get(key)
            for key in (
                "smallest_comb_extra_um",
                "narrowest_comb_um",
                "shallowest_comb_depth_um",
                "max_meander_height_um",
            )
        },
        "nets": nets,
    }


def last_line(log_path: Path) -> str | None:
    """The last line of a log that is not empty, shortened; None without one."""
    if not log_path.exists():
        return None
    lines = [line.strip() for line in log_path.read_text(errors="replace").splitlines()]
    lines = [line for line in lines if line]
    if not lines:
        return None
    line = lines[-1]
    return line if len(line) <= LAST_LINE_CHARS else line[:LAST_LINE_CHARS] + " ..."


def rows_of(root: Path) -> dict[str, dict]:
    """Per case the row of `plm_yardstick_table` with the shown cells of its run added.

    What is added follows the state that was read: the cells of the
    written file for a matched case, `why` (`failed_matching_cells`) for
    one that is routed and not matched, `last_line` of the log for one
    that is not routed.
    """
    runs = {(case, config): run for case, config, run in latest_runs(root)}
    rows = yardstick.rows_of(root)
    for case, row in rows.items():
        run = runs[(case, yardstick.CASE_CONFIG)]
        row.update(comb_cells(run / "run.log"))
        if row["state"] == yardstick.MATCHED:
            row.update(file_cells(run))
        elif row["state"] == yardstick.ROUTED_NOT_MATCHED:
            row["why"] = failed_matching_cells(run)
        elif row["state"] == yardstick.NOT_ROUTED:
            row["last_line"] = last_line(run / "run.log")
    return rows


def _nm(value_um: float | None) -> str:
    return "--" if value_um is None else f"{value_um * 1000.0:.3f}"


def _range(least: object, most: object) -> str:
    if least is None:
        return "--"
    return str(least) if least == most else f"{least} to {most}"


def print_cases(rows: dict[str, dict]) -> None:
    """The table of the cases."""
    print(
        "| case | state | nets | arrival of the outputs um | longest net before matching um | "
        "meander um | total length in the file um | bends per net | U-turns: all combs / most in "
        "one / nets with a comb | comb boxes um2 | measured spread nm: groups / outputs | "
        "file errors | t_loop s | t_plm s | wall s |"
    )
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for case, c in rows.items():
        combs = (
            f"{c['u_turns']} / {c['most_u_turns']} / {c['comb_nets']}" if "u_turns" in c else "--"
        )
        print(
            f"| {case} | {fmt(c['state'])} | {fmt(c['nets'])} | "
            f"{fmt(c.get('target_output_arrival_um'), 3)} | "
            f"{fmt(c.get('longest_net_before_um'), 3)} | {fmt(c['meander_inserted_um'], 3)} | "
            f"{fmt(c.get('file_length_um'), 3)} | "
            f"{_range(c.get('bends_least'), c.get('bends_most'))} | {combs} | "
            f"{fmt(c.get('comb_box_area_um2'), 0)} | "
            f"{_nm(c.get('measured_group_spread_um'))} / {_nm(c.get('measured_output_spread_um'))} | "
            f"{fmt(c.get('gds_length_errors'))} | {fmt(c['routing_loop_s'], 1)} | "
            f"{fmt(c['plm_phase_s'], 1)} | {fmt(c['wall_s'])} |"
        )


def _cell(text: object) -> str:
    """A text as the cell of a Markdown table."""
    return str(text).replace("|", "\\|")


def _print_combs(not_matched: dict[str, dict]) -> None:
    """The comb the room was read under, once per distinct set of its four lengths."""
    cases_of: dict[tuple, list[str]] = {}
    for case, row in not_matched.items():
        comb = row["why"].get("comb")
        if comb:
            cases_of.setdefault(tuple(comb.values()), []).append(case)
    for (extra_um, narrowest_um, depth_um, limit_um), cases in cases_of.items():
        print(
            f"The smallest comb adds {fmt(extra_um, 2)} um, replaces {fmt(narrowest_um, 2)} um "
            f"of straight and needs a strip {fmt(depth_um, 2)} um deep; the height limit is "
            f"{fmt(limit_um, 2)} um ({', '.join(cases)}).\n"
        )


def print_why(rows: dict[str, dict]) -> None:
    """Why a case is not matched: the room of the nets over the tolerance, the end of a log."""
    not_matched = {
        case: row for case, row in rows.items() if row["state"] == yardstick.ROUTED_NOT_MATCHED
    }
    not_routed = {case: row for case, row in rows.items() if row["state"] == yardstick.NOT_ROUTED}
    without_state = [case for case, row in rows.items() if row["state"] is None]
    if not not_matched:
        print("No case of this root is routed and not matched.")
    else:
        print(
            "Routed and not matched: per net that keeps a residual over the tolerance, from the "
            "report of the matching in the archive. The room is what the room report measured "
            "before the first meander was planned, per net for ONE comb beside one straight. "
            "It is not all a net can take: several combs on a net add more, and a meander "
            "planned earlier in the run can have taken the room. The planner tries the endpoint "
            "insets largest first; within one inset it takes the comb with the fewest U-turns at "
            "the exact height the length asked needs, and that can be a comb of another height "
            "than the one read here. The report has no upper bound.\n"
        )
        _print_combs(not_matched)
        print(
            "| case | group | net | needs um | planner's status | one comb adds at least um | "
            "the same without the height limit um | who holds the room (per side of a straight) | "
            "ways on other nets the planner tried: asked um, one comb at least um |"
        )
        print("|---|---|---|---|---|---|---|---|---|")
        for case, row in not_matched.items():
            nets = row["why"].get("nets")
            if nets is None:
                print(f"| {case} | -- | no report of the matching in the archive |" + " -- |" * 6)
                continue
            if not nets:
                print(f"| {case} | -- | the report names no net or group |" + " -- |" * 6)
            said: dict[tuple, str] = {}
            for net in nets:
                if net["net"] is None:
                    print(
                        f"| {case} | {_cell(net['group'])} | no net over the tolerance; realized "
                        f"arrivals differ by {fmt(net.get('realized_spread_um'), 6)} um |"
                        + " -- |"
                        * 6
                    )
                    continue
                ways = tuple(net["other_ways"])
                if not ways:
                    ways_text = "none"
                elif ways in said:
                    ways_text = f"as for {said[ways]}"
                else:
                    said[ways] = net["net"]
                    ways_text = "; ".join(ways)
                print(
                    f"| {case} | {_cell(net['group'])} | {_cell(net['net'])} | "
                    f"{fmt(net['need_um'], 2)} | {_cell(fmt(net['status']))} | "
                    f"{fmt(net['one_comb_um'], 2)} | {fmt(net['one_comb_without_limit_um'], 2)} | "
                    f"{_cell(net['room'])} | {_cell(ways_text)} |"
                )
    print()
    if not not_routed:
        print("No case of this root is not routed.")
    else:
        print(
            "Not routed: the last line of the log of the run, as it is (nothing is read from it).\n"
        )
        print("| case | nets | last line of the log |")
        print("|---|---|---|")
        for case, row in not_routed.items():
            print(f"| {case} | {fmt(row['nets'])} | {_cell(fmt(row.get('last_line')))} |")
    if without_state:
        print(f"\nWithout a state in this root (no row above): {', '.join(without_state)}.")


def reference_line() -> dict[str, dict]:
    """The reference line of the seven cases after ELITE, from the vendored files."""
    sys.path.insert(0, str(REPO_ROOT))
    from benchmarks import elite

    line = {}
    for module, case in elite.CASES.items():
        read = elite.read_case(case)
        external = [grid * read.pitch_um for grid in read.external_length_grid]
        sharp = elite.reference_lengths_um(case, 0.0)
        arcs = elite.reference_lengths_um(case, REFERENCE_ARC_RADIUS_UM)
        arrivals = [length + delay for length, delay in zip(arcs, external, strict=True)]
        counts = [elite.corners(path) for path in elite.read_final_paths(case)]
        line[module] = {
            "elite_case": case,
            "nets": len(sharp),
            "bends_least": min(counts),
            "bends_most": max(counts),
            "sum_sharp_um": sum(sharp),
            "sum_arcs_um": sum(arcs),
            "spread_sharp_um": max(s + e for s, e in zip(sharp, external, strict=True))
            - min(s + e for s, e in zip(sharp, external, strict=True)),
            "spread_arcs_um": max(arrivals) - min(arrivals),
        }
    return line


def print_beside_elite(rows: dict[str, dict]) -> None:
    """The seven cases after ELITE beside the reference line."""
    print(
        "| case | after | nets | state here | ELITE's paths: spread um, corners sharp / with arcs "
        f"of {REFERENCE_ARC_RADIUS_UM:g} um | bends per net: here / ELITE | total length um: here, "
        f"in the file / ELITE's paths with arcs of {REFERENCE_ARC_RADIUS_UM:g} um (corners sharp) |"
    )
    print("|---|---|---|---|---|---|---|")
    for case, ref in reference_line().items():
        c = rows.get(case, {})
        print(
            f"| {case} | {ref['elite_case']} | {ref['nets']} | {fmt(c.get('state'))} | "
            f"{ref['spread_sharp_um']:.2f} / {ref['spread_arcs_um']:.2f} | "
            f"{_range(c.get('bends_least'), c.get('bends_most'))} / "
            f"{_range(ref['bends_least'], ref['bends_most'])} | "
            f"{fmt(c.get('file_length_um'), 1)} / {ref['sum_arcs_um']:.1f} "
            f"({ref['sum_sharp_um']:.0f}) |"
        )


def print_smallest_pitch(root: Path) -> None:
    """The one number of note 0011, section 1.4, when the sweep wrote it into the root."""
    sweep = root / SWEEP_NAME
    if not sweep.exists():
        print(
            "Smallest column pitch at which `cascade_16_folded_compact` matches: not swept "
            f"into this root (`scripts/results/compact_fold_pitch_sweep.py {root}`)."
        )
        return
    result = json.loads(sweep.read_text())
    swept = ", ".join(
        f"{pitch} {'yes' if run['matches'] else 'no'}" for pitch, run in result["runs"].items()
    )
    print(
        "Smallest column pitch at which `cascade_16_folded_compact` matches: "
        f"{fmt(result['smallest_matching_pitch_um'])} um; every swept pitch matches from "
        f"{fmt(result['matches_from_um'])} um (swept, um and whether it matches: {swept})."
    )


def main(argv: list[str]) -> int:
    """Print the three tables and the number for a results root."""
    if len(argv) != 1 or argv[0].startswith("--"):
        print(__doc__)
        return 2
    root = Path(argv[0])
    rows = rows_of(root)
    print("The cases (shown, not judged; the state and its pin: plm_yardstick_table.py):\n")
    print_cases(rows)
    print("\nWhy a case is not matched (shown, not judged; read from the run of each case):\n")
    print_why(rows)
    print("\nBeside ELITE (the reference line of design note 0010, section 4.3):\n")
    print_beside_elite(rows)
    print()
    print_smallest_pitch(root)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
