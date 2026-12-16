"""Insertion loss of every row of the paper's results table.

Usage:
    insertion_loss_table.py <EXPERIMENTS_TABLE_SOURCES.json> <rerun results root[,root...]>
        <paper results root> <LiDAR benchmarks dir> <Benes spec dir> <output dir>

Rows of ours are evaluated on the rerun archives (they carry
``net_loss_terms.json``); a rerun counts only if its crossing count and GDS
length equal the paper's source values (length to 0.001 um), its run ended
with rc=0 and its verifier found no error. LiDAR rows are evaluated on the
paper's own archives. Netlists: LiDAR's YAML for the ADEPT benchmarks, the
bridge's spec JSON (scripts/lidar_bridge/export_benes_spec.py) for Benes.
Writes insertion_loss_table.md and insertion_loss_table.json.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from insertion_loss import evaluate_archive, load_netlist  # noqa: E402

CONFIGS = (
    ("lidar", None),
    ("baseline", "lidar-pure"),
    ("contribution1", "contribution1"),
    ("contribution2", "contribution2"),
)
LENGTH_TOLERANCE_UM = 0.001


def _latest(directory: Path) -> Path | None:
    stamps = sorted(d for d in directory.iterdir() if d.is_dir()) if directory.is_dir() else []
    return stamps[-1] if stamps else None


def main() -> int:
    sources = json.loads(Path(sys.argv[1]).read_text())["sources"]
    paper_root, lidar_benchmarks, spec_dir, out_dir = (Path(a) for a in sys.argv[3:7])
    # several rerun roots (one per machine), separated by commas: the first
    # finished run of a cell is evaluated, the others must agree with it
    rerun_roots = [Path(a) for a in sys.argv[2].split(",")]
    out_dir.mkdir(parents=True, exist_ok=True)
    rows: list[dict] = []
    for bench, cells in sources.items():
        if bench.startswith("benes"):
            netlist_path = spec_dir / f"{bench}.spec.json"
        else:
            netlist_path = lidar_benchmarks / bench / f"{bench}.yml"
        netlist = load_netlist(netlist_path) if netlist_path.exists() else None
        ours_bench = cells.get("ours_benchmark", bench)
        for key, config in CONFIGS:
            cell = cells.get(key) or {}
            if cell.get("archive") is None:
                continue
            row: dict = {
                "benchmark": bench,
                "configuration": key,
                "paper_archive": cell["archive"],
                "paper_crossings": cell.get("crossing_count"),
                "paper_length_um": cell.get("gds_length_um"),
                "length_kind": "gds_length_um",
                "status": "ok",
                "notes": [],
            }
            rows.append(row)
            if netlist is None:
                row["status"] = f"no value: netlist {netlist_path} missing"
                continue
            if config is None:
                archive = paper_root.parent / cell["archive"]
                run_txt = (archive / "run.txt").read_text()
                wl = re.search(r"WL_um=([0-9.]+)", run_txt)
                row["paper_length_um"] = float(wl.group(1)) if wl else None
                row["length_kind"] = "LiDAR WL_um of run.txt (the sources hold no length for LiDAR)"
                if cell.get("drv_nets"):
                    row["notes"].append(f"{cell['drv_nets']} net(s) with design rule violations")
            else:
                finished = [
                    a
                    for a in (_latest(root / ours_bench / config) for root in rerun_roots)
                    if a is not None
                    and (a / "metrics.json").exists()
                    and "rc=" in (a / "run.txt").read_text()
                ]
                archive = finished[0] if finished else None
                if len(finished) > 1:
                    values = [
                        (m.get("crossing_count"), m.get("gds_length_um"))
                        for m in (json.loads((a / "metrics.json").read_text()) for a in finished)
                    ]
                    row["machines_finished"] = len(finished)
                    row["machines_agree"] = len(set(values)) == 1
                    if not row["machines_agree"]:
                        row["notes"].append(f"the machines differ: {values}")
                if archive is None or not (archive / "metrics.json").exists():
                    row["status"] = "no value: no finished rerun"
                    continue
                metrics = json.loads((archive / "metrics.json").read_text())
                run_txt = (archive / "run.txt").read_text()
                rc = re.search(r"rc=(\d+)", run_txt)
                row["rerun_crossings"] = metrics.get("crossing_count")
                row["rerun_length_um"] = metrics.get("gds_length_um")
                problems = []
                if rc is None or rc.group(1) != "0":
                    problems.append(f"rc={rc.group(1) if rc else '?'}")
                if metrics.get("photonic_error_count") != 0:
                    problems.append(f"verifier errors={metrics.get('photonic_error_count')}")
                if metrics.get("crossing_count") != cell.get("crossing_count"):
                    problems.append("crossings differ")
                if metrics.get("gds_length_um") is None or abs(
                    float(metrics["gds_length_um"]) - float(cell["gds_length_um"])
                ) > LENGTH_TOLERANCE_UM:
                    problems.append("GDS length differs")
                if problems:
                    row["status"] = "rerun differs from the paper: " + ", ".join(problems)
                if not (archive / "net_loss_terms.json").exists():
                    row["status"] = "no value: rerun has no net_loss_terms.json"
                    continue
            row["evaluated_archive"] = str(archive)
            result = evaluate_archive(archive, netlist)
            (out_dir / "per_archive").mkdir(exist_ok=True)
            (out_dir / "per_archive" / f"{bench}__{key}.json").write_text(json.dumps(result, indent=1) + "\n")
            checks = result["checks"]
            if checks.get("problems"):
                row["status"] = "evaluation problems: " + "; ".join(checks["problems"][:3])
            if checks.get("nets_without_line"):
                row["status"] = f"incomplete: {len(checks['nets_without_line'])} net(s) without terms"
            row["checks"] = {k: v for k, v in checks.items() if k != "our_net_names"}
            row["totals"] = result["totals"]
            row["default"] = _slim(result["default"])
            row["variants"] = [_slim(v) for v in result["variants"]]
            row["light_paths"] = result["default"]["input_to_output_paths"]
            if config is not None:
                # second bend measure of ours: the turning of the realized
                # centre line (it includes the fan-out stubs and endpoint jogs
                # that the primitives of the searched route do not hold)
                other = evaluate_archive(archive, netlist, bend_source="centerline")
                row["centerline_bends"] = {
                    "total_bend_degrees": other["totals"]["bend_degrees"],
                    "default": _slim(other["default"]),
                }
                row["tiles_structure_check"] = tiles_structure_check(archive, netlist)

    # the tiles configuration must see the same light paths as the others
    by_bench: dict[str, set[int]] = {}
    for row in rows:
        if "light_paths" in row:
            by_bench.setdefault(row["benchmark"], set()).add(row["light_paths"])
    path_check = {bench: sorted(counts) for bench, counts in by_bench.items()}

    (out_dir / "insertion_loss_table.json").write_text(
        json.dumps({"rows": rows, "light_paths_per_benchmark": path_check}, indent=1) + "\n"
    )
    lines = [
        "# Insertion loss of the paper's table rows",
        "",
        "Net loss = length_um * 1e-4 * A + (bend_degrees / 90) * B + crossings * C; a path adds the",
        "device loss of every instance on it. Default: A = 1.5 dB/cm, B = 0.01 dB per 90 degrees,",
        "C = 0.52 dB per crossing. (a) sum over nets, (b) worst net, (c) worst light path from a",
        "circuit input to a circuit output, with its crossings, length and bend degrees.",
        "",
        "| benchmark | configuration | crossings | length um | (a) sum dB | (b) worst net dB | (c) worst path dB | path crossings | path length um | path bends deg | status |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for row in rows:
        d = row.get("default")
        if d is None:
            lines.append(
                f"| {row['benchmark']} | {row['configuration']} | {row['paper_crossings']} | "
                f"{row['paper_length_um']} | -- | -- | -- | -- | -- | -- | {row['status']} |"
            )
            continue
        lines.append(
            f"| {row['benchmark']} | {row['configuration']} | {row['paper_crossings']} | {row['paper_length_um']} | "
            f"{d['sum_over_nets_db']:.2f} | {d['worst_net_db']:.3f} | {d['worst_path_db']:.2f} | "
            f"{d['worst_path_crossings']} | {d['worst_path_length_um']:.0f} | {d['worst_path_bend_degrees']:.0f} | "
            f"{row['status']}{'; ' + '; '.join(row['notes']) if row['notes'] else ''} |"
        )
    lines += [
        "",
        "LiDAR rows: the length is LiDAR's own wirelength (`WL_um`), not a GDS length.",
        "",
        "## Variants (A = 1.5 dB/cm)",
        "",
        "Each cell: (a) / (b) / (c) in dB.",
        "",
        "| benchmark | configuration | C=0.52, B=0.01 | C=0.52, B=0.005 | C=0.1, B=0.01 | C=0.1, B=0.005 |",
        "|---|---|---|---|---|---|",
    ]
    for row in rows:
        if "variants" not in row:
            continue
        cells_text = " | ".join(
            f"{v['sum_over_nets_db']:.2f} / {v['worst_net_db']:.3f} / {v['worst_path_db']:.2f}"
            for v in row["variants"]
        )
        lines.append(f"| {row['benchmark']} | {row['configuration']} | {cells_text} |")
    lines += [
        "",
        "## Ours with the bend degrees of the realized centre line (default parameters)",
        "",
        "The main table counts the turns of the searched route (as LiDAR's log does: its accumulated",
        "bend is that of the search path, without its access waveguides). The realized centre line",
        "also holds the fan-out stubs and endpoint jogs.",
        "",
        "| benchmark | configuration | bends deg, route | bends deg, centre line | (a) | (b) | (c) |",
        "|---|---|---|---|---|---|---|",
    ]
    for row in rows:
        c = row.get("centerline_bends")
        if c is None:
            continue
        lines.append(
            f"| {row['benchmark']} | {row['configuration']} | {row['totals']['bend_degrees']:.0f} | "
            f"{c['total_bend_degrees']:.0f} | {c['default']['sum_over_nets_db']:.2f} | "
            f"{c['default']['worst_net_db']:.3f} | {c['default']['worst_path_db']:.2f} |"
        )
    lines += ["", "## Pre-placed tiles: route pieces and tiles joined give the netlist's nets", ""]
    for row in rows:
        t = row.get("tiles_structure_check")
        if t is not None:
            lines.append(
                f"- {row['benchmark']}: {t['joined_groups']} joined groups, {t['netlist_nets']} netlist nets, "
                f"equal: {t['groups_equal_the_netlist_nets']}; chain walk: {row['checks'].get('nets_chained')} nets, "
                f"{row['checks'].get('element_crossing_passes')} crossing passes for {row['checks'].get('report_crossing_count')} crossings"
            )
    lines += ["", "## Light paths from an input to an output, per benchmark", ""]
    for bench, counts in path_check.items():
        lines.append(f"- {bench}: {counts}" + ("" if len(counts) == 1 else "  DIFFERENT BETWEEN CONFIGURATIONS"))
    (out_dir / "insertion_loss_table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


def tiles_structure_check(archive: Path, netlist) -> dict | None:
    """Independent of the chain walk in insertion_loss.py: join route pieces
    and element light paths with a union-find and read off which two
    instance ports every joined group connects. The groups must be exactly
    the netlist's nets; then the light paths of the run are the netlist's."""
    raw = json.loads((archive / "net_loss_terms.json").read_text())
    elements = raw.get("preplaced_elements") or []
    if not elements:
        return None
    parent: dict[str, str] = {}

    def find(x: str) -> str:
        parent.setdefault(x, x)
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a: str, b: str) -> None:
        parent[find(a)] = find(b)

    element_names = {e["instance"] for e in elements}
    positions: dict[tuple[int, int], list[str]] = {}
    for element in elements:
        name = element["instance"]
        ports = element["ports"]
        pairs = [p["ports"] for p in element["through_paths"] if p["resolved"]]
        if not pairs and len(ports) == 2:
            pairs = [list(ports)]
        for a, b in pairs:
            union(f"{name},{a}", f"{name},{b}")
        for port, info in ports.items():
            key = (round(info["center_um"][0] / 0.01), round(info["center_um"][1] / 0.01))
            positions.setdefault(key, []).append(f"{name},{port}")
    for (kx, ky), here in positions.items():
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for other in positions.get((kx + dx, ky + dy), ()):
                    for port in here:
                        if other.split(",")[0] != port.split(",")[0]:
                            union(port, other)
    for piece in raw["nets"]:
        union(
            f"{piece['source']['instance']},{piece['source']['port']}",
            f"{piece['target']['instance']},{piece['target']['port']}",
        )
    groups: dict[str, list[str]] = {}
    for key in list(parent):
        if key.split(",")[0] not in element_names:
            groups.setdefault(find(key), []).append(key)
    found = sorted(tuple(sorted(ends)) for ends in groups.values())
    wanted = sorted(tuple(sorted(ends)) for ends in netlist.nets.values())
    return {
        "joined_groups": len(found),
        "netlist_nets": len(wanted),
        "groups_equal_the_netlist_nets": found == wanted,
    }


def _slim(e: dict) -> dict:
    return {
        "A_db_per_cm": e["A_db_per_cm"],
        "B_db_per_90deg": e["B_db_per_90deg"],
        "C_db_per_crossing": e["C_db_per_crossing"],
        "sum_over_nets_db": e["sum_over_nets_db"],
        "worst_net": e["worst_net"]["net"],
        "worst_net_db": e["worst_net"]["loss_db"],
        "worst_path_db": e["worst_path"]["loss_db"],
        "worst_path_net_loss_db": e["worst_path"]["net_loss_db"],
        "worst_path_device_loss_db": e["worst_path"]["device_loss_db"],
        "worst_path_crossings": e["worst_path"]["crossings"],
        "worst_path_length_um": e["worst_path"]["length_um"],
        "worst_path_bend_degrees": e["worst_path"]["bend_degrees"],
        "worst_path_nets": e["worst_path"]["nets"],
    }


if __name__ == "__main__":
    raise SystemExit(main())
