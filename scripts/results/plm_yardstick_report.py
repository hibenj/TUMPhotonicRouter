"""The yardstick table for path-length matching (design note 0010, 4.3; note 0011, 1.4).

Usage: plm_yardstick_report.py <results_root>

Prints, from the archives of scripts/results/plm_yardstick.sh under
<results_root>, two Markdown tables and one number. Nothing here is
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
comb; its cells are empty. Its room report is no column here.

Beside ELITE. For the seven cases after ELITE, the reference line of note
0010, section 4.3, computed here from the vendored `final_paths.txt`
(`benchmarks/elite.py`): ELITE's committed paths drawn with arcs of 5 um,
the largest radius every one of them admits. It favours ELITE by the
smaller radius (the cases route with 10 um). Comparable are: matched or
not, each in its own measure; the bends per net; the total length against
that line. ELITE's own lengths and targets count a corner as sharp and
are not comparable with a length here; its run time is not known.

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

CENTERLINE_LAYER = (201, 0)  # `photonic_router.routing_layers.CENTERLINE_LAYER`
NET_NAME_PROPERTY = 0  # `records/centerline_paths.py`
PIECE_NUMBER_PROPERTY = 1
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


def _top_cell_and_info(gds: Path) -> tuple[object, object, dict]:
    import klayout.db as kdb

    layout = kdb.Layout()
    layout.read(str(gds))
    top = next(cell for cell in layout.each_cell() if cell.is_top())
    info = next((meta.value for meta in top.each_meta_info() if meta.name == "kfactory:info"), {})
    return layout, top, info if isinstance(info, dict) else {}


def bends_per_net(gds: Path) -> dict[str, int]:
    """Quarter turns of each net of a written file, from its centre-line paths.

    A line cut into pieces (4000 points a piece) is joined in the order of
    the piece numbers before it is measured, so the turn at a cut counts.
    """
    layout, top, _info = _top_cell_and_info(gds)
    layer = layout.find_layer(*CENTERLINE_LAYER)  # type: ignore[attr-defined]
    if layer is None:
        return {}
    pieces: dict[str, list[tuple[int, list[tuple[float, float]]]]] = {}
    for shape in top.shapes(layer).each():  # type: ignore[attr-defined]
        if not shape.is_path():
            continue
        name = shape.property(NET_NAME_PROPERTY)
        number = int(shape.property(PIECE_NUMBER_PROPERTY) or 0)
        points = [(float(point.x), float(point.y)) for point in shape.path.each_point()]
        pieces.setdefault(str(name), []).append((number, points))
    bends = {}
    for name, numbered in pieces.items():
        line: list[tuple[float, float]] = []
        for _number, points in sorted(numbered):
            line += points[1:] if line and line[-1] == points[0] else points
        bends[name] = round(quarter_turns(line))
    return bends


def file_cells(run: Path) -> dict:
    """What the written file of a matched run says: arrivals, lengths, bends."""
    gds = next(run.glob("routed_*.gds"), None)
    report = next(run.glob("*_gds_verification.json"), None)
    if gds is None or report is None:
        return {}
    _layout, _top, info = _top_cell_and_info(gds)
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
        "nets_measured": len(lengths),
        "bends_least": min(bends.values(), default=None),
        "bends_most": max(bends.values(), default=None),
        "bends_sum": sum(bends.values()) if bends else None,
    }


def rows_of(root: Path) -> dict[str, dict]:
    """Per case the row of `plm_yardstick_table` with the shown cells of its run added."""
    runs = {(case, config): run for case, config, run in latest_runs(root)}
    rows = yardstick.rows_of(root)
    for case, row in rows.items():
        run = runs[(case, yardstick.CASE_CONFIG)]
        row.update(comb_cells(run / "run.log"))
        if row["state"] == yardstick.MATCHED:
            row.update(file_cells(run))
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
    """Print the two tables and the number for a results root."""
    if len(argv) != 1 or argv[0].startswith("--"):
        print(__doc__)
        return 2
    root = Path(argv[0])
    rows = rows_of(root)
    print("The cases (shown, not judged; the state and its pin: plm_yardstick_table.py):\n")
    print_cases(rows)
    print("\nBeside ELITE (the reference line of design note 0010, section 4.3):\n")
    print_beside_elite(rows)
    print()
    print_smallest_pitch(root)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
