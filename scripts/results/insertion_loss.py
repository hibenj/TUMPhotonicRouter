"""Insertion loss of one archived run, ours or the reference router's (LiDAR),
with one formula for both.

    net loss  = length_um * 1e-4 * A + (bend_degrees / 90) * B + crossings * C
    path loss = sum of the net losses on the path
                + the device loss of every instance on the path

Defaults: A = 1.5 dB/cm, B = 0.01 dB per 90 degrees, C = 0.52 dB per crossing.

Usage:
    insertion_loss.py <archive dir> --netlist <file> [--a 1.5] [--b 0.01] [--c 0.52]
                      [--bend-source primitives|centerline] [--json out.json]

The archive kind is recognised from its files:

* ours: ``net_loss_terms.json`` (translation/net_loss_terms.py). A record is
  matched to a netlist net by the instance and port at its two ends. With
  pre-placed crossing tiles a net is a chain of route pieces; the chain is
  followed from the net's first port through every tile to the net's second
  port, a tile always being passed between its two opposite ports.
* LiDAR: the ``Net:`` lines of ``run.log`` (length, accumulated bend,
  crossings). Its printed ``insertion loss`` is not used for the result; it is
  used once as a check: with LiDAR's own crossing loss (``il_cross`` of the
  log) this script must reproduce the ``Max Insertion loss`` LiDAR printed.

The netlist (``--netlist``) is the same description for both sides: LiDAR's
benchmark YAML (``instances`` with ``settings.macro_type``, ``library`` with
``iloss`` per macro, ``nets`` as ``n_<i>: [inst,port, inst,port]``), the spec
JSON of scripts/lidar_bridge/export_benes_spec.py (the file LiDAR's Benes YAML
is built from), or ``{"instances": {name: iloss}, "nets": {name: [p1, p2]}}``. LiDAR's net
names are the names of that file; ours are found by their endpoints.

Path rule (LiDAR's ``DrGridRoute.evaluation``, eval ``comp``): the netlist is
a directed graph with one node per instance and one edge per net, directed
from the net's first to its second port. LiDAR weights an edge with the net
loss plus the device loss of the instance the net leaves, and adds the device
loss of the instance the net enters when that instance has no outgoing net;
it then takes the longest path of the graph. So every instance on a path
counts once, the first and the last included. This script takes the maximum
over all paths from an instance without incoming net to an instance without
outgoing net, which is the same maximum because no weight is negative.

Outputs: (a) the sum of the net losses, (b) the worst net, (c) the worst
light path with its crossings, length and bend degrees; all three also for
C in {0.52, 0.1} x B in {0.01, 0.005}.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

DEFAULT_A_DB_PER_CM = 1.5
DEFAULT_B_DB_PER_90 = 0.01
DEFAULT_C_DB_PER_CROSSING = 0.52
VARIANT_C = (0.52, 0.1)
VARIANT_B = (0.01, 0.005)
_POSITION_TOLERANCE_UM = 0.02


@dataclass
class Netlist:
    device_loss: dict[str, float]
    nets: dict[str, tuple[str, str]]  # name -> ("inst,port", "inst,port"), directed
    source: str
    device_loss_by_kind: dict[str, list[float]] = field(default_factory=dict)


@dataclass
class NetTerms:
    length_um: float
    bend_degrees: float
    crossings: int
    pieces: int = 1


def load_netlist(path: Path) -> Netlist:
    if path.suffix == ".json":
        raw = json.loads(path.read_text())
        if isinstance(raw.get("instances"), list):
            # the spec of scripts/lidar_bridge/export_benes_spec.py: the file
            # LiDAR's Benes YAML is built from; net i of the list is n_<i>
            by_kind: dict[str, set[float]] = defaultdict(set)
            for instance in raw["instances"]:
                by_kind[str(instance["component"])].add(float(instance["iloss"]))
            return Netlist(
                device_loss={str(i["name"]): float(i["iloss"]) for i in raw["instances"]},
                nets={
                    f"n_{index}": (",".join(net[0]), ",".join(net[1]))
                    for index, net in enumerate(raw["nets"])
                },
                source=str(path),
                device_loss_by_kind={k: sorted(v) for k, v in sorted(by_kind.items())},
            )
        return Netlist(
            device_loss={str(k): float(v) for k, v in raw["instances"].items()},
            nets={str(k): (str(v[0]), str(v[1])) for k, v in raw["nets"].items()},
            source=str(path),
            device_loss_by_kind={
                str(k): [float(x) for x in v] for k, v in raw.get("device_loss_by_kind", {}).items()
            },
        )
    import yaml

    # LiDAR's files carry !!python/tuple tags in component settings
    raw = yaml.load(path.read_text(encoding="utf-8-sig"), Loader=yaml.FullLoader)
    library = raw["library"]
    device_loss: dict[str, float] = {}
    by_kind: dict[str, set[float]] = defaultdict(set)
    for name, instance in raw["instances"].items():
        loss = float(library[instance["settings"]["macro_type"]]["iloss"])
        device_loss[str(name)] = loss
        by_kind[str(instance["component"])].add(loss)
    return Netlist(
        device_loss=device_loss,
        nets={str(k): (str(v[0]), str(v[1])) for k, v in raw["nets"].items()},
        source=str(path),
        device_loss_by_kind={k: sorted(v) for k, v in sorted(by_kind.items())},
    )


# ---------------------------------------------------------------------------
# terms of LiDAR's archive
# ---------------------------------------------------------------------------

_LIDAR_NET = re.compile(
    r"^Net: (\S+), WL: ([0-9.]+) um, Accumulated bend: ([0-9.]+),\s*Crossing: (\d+), "
    r"insertion loss: ([0-9.eE+-]+), DRV: (\d+)",
    re.M,
)


def lidar_terms(archive: Path, netlist: Netlist) -> tuple[dict[str, NetTerms], dict]:
    text = (archive / "run.log").read_text(errors="replace")
    terms: dict[str, NetTerms] = {}
    printed: dict[str, float] = {}
    drv_nets = 0
    for name, wl, bend, crossing, loss, drv in _LIDAR_NET.findall(text):
        terms[name] = NetTerms(float(wl), float(bend), int(crossing))
        printed[name] = float(loss)
        drv_nets += int(int(drv) > 0)
    checks: dict = {
        "kind": "lidar",
        "net_lines": len(terms),
        "netlist_nets": len(netlist.nets),
        "nets_without_line": sorted(set(netlist.nets) - set(terms)),
        "lines_without_net": sorted(set(terms) - set(netlist.nets)),
        "drv_nets": drv_nets,
    }
    # the mapping of the net names: the log's euler_distance of a net must be
    # the distance of the netlist's two ports; the netlist carries no port
    # positions, so this is checked outside (see the table script's report).
    il_cross = re.search(r"^il_cross: ([0-9.]+)", text, re.M)
    prop = re.search(r"^\s*loss_propagation: ([0-9.]+)", text, re.M)
    critical = re.search(r"criticalPath: \[(.*?)\], WL: ([0-9.]+), crossing: (\d+), Max Insertion loss: ([0-9.]+)", text)
    if il_cross and prop and critical and not checks["nets_without_line"]:
        own = evaluate(netlist, terms, float(prop.group(1)), 0.01, float(il_cross.group(1)))
        # LiDAR's per-net print includes the device loss of the instance the
        # net leaves (and of the last instance): compare net by net as well
        graph_out = defaultdict(int)
        for p1, _p2 in netlist.nets.values():
            graph_out[p1.split(",")[0]] += 1
        worst_net_gap = 0.0
        for name, (p1, p2) in netlist.nets.items():
            t = terms[name]
            expect = net_loss(t, float(prop.group(1)), 0.01, float(il_cross.group(1)))
            expect += netlist.device_loss[p1.split(",")[0]]
            if graph_out[p2.split(",")[0]] == 0:
                expect += netlist.device_loss[p2.split(",")[0]]
            worst_net_gap = max(worst_net_gap, abs(expect - printed[name]))
        checks["lidar_own_parameters"] = {
            "A": float(prop.group(1)),
            "B": 0.01,
            "C_il_cross": float(il_cross.group(1)),
            "printed_max_insertion_loss": float(critical.group(4)),
            "recomputed_max_insertion_loss": round(own["worst_path"]["loss_db"], 3),
            "printed_path_wl_um": float(critical.group(2)),
            "recomputed_path_wl_um": round(own["worst_path"]["length_um"], 2),
            "printed_path_crossings": int(critical.group(3)),
            "recomputed_path_crossings": own["worst_path"]["crossings"],
            "largest_per_net_gap_to_printed_db": worst_net_gap,
        }
    return terms, checks


# ---------------------------------------------------------------------------
# terms of our archive
# ---------------------------------------------------------------------------


def our_terms(archive: Path, netlist: Netlist, bend_source: str) -> tuple[dict[str, NetTerms], dict]:
    raw = json.loads((archive / "net_loss_terms.json").read_text())
    pieces = raw["nets"]
    elements = {e["instance"]: e for e in raw.get("preplaced_elements", [])}
    checks: dict = {
        "kind": "ours",
        "records": len(pieces),
        "preplaced_elements": len(elements),
        "netlist_nets": len(netlist.nets),
        "bend_source": bend_source,
        "problems": [],
    }

    def bend_of(piece: dict) -> float:
        if bend_source == "centerline" and piece.get("centerline_turning_degrees") is not None:
            return float(piece["centerline_turning_degrees"])
        return float(piece["bend_degrees"])

    by_end: dict[str, list[int]] = defaultdict(list)
    for index, piece in enumerate(pieces):
        for end in ("source", "target"):
            by_end[f"{piece[end]['instance']},{piece[end]['port']}"].append(index)

    through: dict[str, tuple[str, dict]] = {}
    unresolved_elements = []
    straight_links = 0
    for name, element in elements.items():
        paths = element["through_paths"]
        if len(element["ports"]) == 2 and not all(path["resolved"] for path in paths):
            # a static link is a bare PDK straight (a cell without references,
            # which the counter does not follow): two ports facing opposite
            # ways, the light path is the straight between them
            (port_a, info_a), (port_b, info_b) = element["ports"].items()
            facing = abs((info_a["orientation_deg"] - info_b["orientation_deg"]) % 360.0 - 180.0)
            if facing < 1.0:
                straight_links += 1
                paths = [
                    {
                        "ports": [port_a, port_b],
                        "length_um": math.dist(info_a["center_um"], info_b["center_um"]),
                        "bend_degrees": 0.0,
                        "crossing_count": 0,
                        "resolved": True,
                    }
                ]
        for path in paths:
            if not path["resolved"]:
                unresolved_elements.append(name)
                continue
            a, b = path["ports"]
            through[f"{name},{a}"] = (f"{name},{b}", path)
            through[f"{name},{b}"] = (f"{name},{a}", path)
    checks["static_straight_links"] = straight_links
    if unresolved_elements:
        checks["problems"].append(f"{len(set(unresolved_elements))} element(s) with an unresolved light path")
    element_ports = [
        (f"{name},{port}", tuple(info["center_um"]))
        for name, element in elements.items()
        for port, info in element["ports"].items()
    ]
    abutting: dict[str, str] = {}
    if element_ports:
        buckets: dict[tuple[int, int], list[tuple[str, tuple[float, float]]]] = defaultdict(list)
        for key, xy in element_ports:
            buckets[(round(xy[0] / 0.1), round(xy[1] / 0.1))].append((key, xy))
        for key, xy in element_ports:
            bx, by = round(xy[0] / 0.1), round(xy[1] / 0.1)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for other, oxy in buckets.get((bx + dx, by + dy), ()):
                        if other.split(",")[0] != key.split(",")[0] and (
                            abs(oxy[0] - xy[0]) <= _POSITION_TOLERANCE_UM
                            and abs(oxy[1] - xy[1]) <= _POSITION_TOLERANCE_UM
                        ):
                            abutting[key] = other

    used_pieces: set[int] = set()
    crossing_passes = 0
    terms: dict[str, NetTerms] = {}
    chain_names: dict[str, list[str]] = {}
    recorded_crossings_missing = False
    for net_name, (p1, p2) in netlist.nets.items():
        position = p1
        length = bend = 0.0
        crossings = 0
        count = 0
        names: list[str] = []
        ok = False
        for _guard in range(100000):
            candidates = [i for i in by_end.get(position, ()) if i not in used_pieces]
            if len(candidates) == 1:
                index = candidates[0]
                piece = pieces[index]
                used_pieces.add(index)
                source = f"{piece['source']['instance']},{piece['source']['port']}"
                target = f"{piece['target']['instance']},{piece['target']['port']}"
                arrive = target if source == position else source
                length += float(piece["length_um"])
                bend += bend_of(piece)
                if piece.get("crossing_count") is not None:
                    crossings += int(piece["crossing_count"])
                elif not elements:
                    recorded_crossings_missing = True
                count += 1
                names.append(piece["net_name"])
            elif not candidates and position in abutting:
                arrive = abutting[position]  # two elements port on port, no piece between
            else:
                break
            if arrive == p2:
                ok = True
                break
            if arrive not in through:
                break
            leave, path = through[arrive]
            length += float(path["length_um"])
            bend += float(path["bend_degrees"])
            crossings += int(path["crossing_count"])
            crossing_passes += int(path["crossing_count"])
            position = leave
        if not ok:
            checks["problems"].append(f"net {net_name} ({p1} -> {p2}): chain broke at {position}")
            continue
        bases = {re.split(r"__(?:to_grid|from_grid|via\d*)$", n)[0] for n in names}
        if len(bases) != 1:
            checks["problems"].append(f"net {net_name}: pieces of several nets in one chain: {sorted(bases)}")
        terms[net_name] = NetTerms(length, bend, crossings, count)
        chain_names[net_name] = names
    if len(used_pieces) != len(pieces):
        checks["problems"].append(f"{len(pieces) - len(used_pieces)} record(s) belong to no netlist net")
    if recorded_crossings_missing:
        checks["problems"].append("records without a crossing count and no pre-placed elements")
    checks["nets_chained"] = len(terms)
    checks["nets_of_several_pieces"] = sum(1 for t in terms.values() if t.pieces > 1)
    checks["element_crossing_passes"] = crossing_passes
    checks["our_net_names"] = {k: v for k, v in chain_names.items()}
    checks["sum_record_length_um"] = round(sum(float(p["length_um"]) for p in pieces), 3)
    checks["sum_chained_length_um"] = round(sum(t.length_um for t in terms.values()), 3)

    # the crossings of the archive's own reports
    crossing_report = next(archive.glob("*_crossing_verification.json"), None)
    photonic_report = next(archive.glob("*_photonic_verification.json"), None)
    total = sum(t.crossings for t in terms.values())
    checks["sum_crossings_over_nets"] = total
    if crossing_report is not None:
        report = json.loads(crossing_report.read_text())
        per_net: dict[str, int] = defaultdict(int)
        for crossing in report.get("crossings") or []:
            for key in ("net_name_a", "net_name_b"):
                if crossing.get(key) is not None:
                    per_net[crossing[key]] += 1
        checks["report_crossing_count"] = report.get("metrics", {}).get("crossing_count")
        differing = [
            name
            for name, names in chain_names.items()
            if sum(per_net.get(n, 0) for n in names) != terms[name].crossings
        ]
        checks["nets_whose_crossings_differ_from_the_report"] = len(differing)
        if differing:
            checks["problems"].append(f"{len(differing)} net(s) differ from the crossing report's list")
    elif photonic_report is not None:
        grids = (json.loads(photonic_report.read_text()).get("metrics") or {}).get("preplaced_crossing_grids") or {}
        checks["report_crossing_count"] = grids.get("crossing_component_count")
    if checks.get("report_crossing_count") is not None and total != 2 * int(checks["report_crossing_count"]):
        checks["problems"].append(
            f"sum of crossings over nets {total} is not twice the report's {checks['report_crossing_count']}"
        )
    return terms, checks


# ---------------------------------------------------------------------------
# the evaluation, the same for both
# ---------------------------------------------------------------------------


def net_loss(t: NetTerms, a: float, b: float, c: float) -> float:
    return t.length_um * 1e-4 * a + (t.bend_degrees / 90.0) * b + t.crossings * c


def evaluate(netlist: Netlist, terms: dict[str, NetTerms], a: float, b: float, c: float) -> dict:
    losses = {name: net_loss(terms[name], a, b, c) for name in netlist.nets if name in terms}
    missing = [name for name in netlist.nets if name not in terms]
    worst_net = max(losses, key=lambda n: losses[n]) if losses else None

    out_edges: dict[str, list[tuple[str, str]]] = defaultdict(list)
    in_degree: dict[str, int] = defaultdict(int)
    nodes: set[str] = set()
    for name, (p1, p2) in netlist.nets.items():
        u, v = p1.split(",")[0], p2.split(",")[0]
        nodes.update((u, v))
        out_edges[u].append((v, name))
        in_degree[v] += 1
    order: list[str] = []
    remaining = {n: in_degree[n] for n in nodes}
    ready = sorted(n for n in nodes if remaining[n] == 0)
    sources = list(ready)
    while ready:
        u = ready.pop()
        order.append(u)
        for v, _name in out_edges[u]:
            remaining[v] -= 1
            if remaining[v] == 0:
                ready.append(v)
    if len(order) != len(nodes):
        raise ValueError("the netlist graph has a cycle")
    best: dict[str, float] = {n: (0.0 if in_degree[n] == 0 else -math.inf) for n in nodes}
    back: dict[str, tuple[str, str] | None] = {n: None for n in nodes}
    path_count: dict[str, int] = {n: (1 if in_degree[n] == 0 else 0) for n in nodes}
    incomplete = bool(missing)
    for u in order:
        for v, name in out_edges[u]:
            path_count[v] += path_count[u]
            if name not in losses or best[u] == -math.inf:
                continue
            value = best[u] + losses[name] + netlist.device_loss[u]
            if value > best[v]:
                best[v] = value
                back[v] = (u, name)
    sinks = [n for n in nodes if not out_edges[n]]
    end = max(sinks, key=lambda n: best[n] + netlist.device_loss[n])
    path_nets: list[str] = []
    path_nodes = [end]
    node = end
    while back[node] is not None:
        u, name = back[node]  # type: ignore[misc]
        path_nets.append(name)
        path_nodes.append(u)
        node = u
    path_nets.reverse()
    path_nodes.reverse()
    return {
        "A_db_per_cm": a,
        "B_db_per_90deg": b,
        "C_db_per_crossing": c,
        "sum_over_nets_db": sum(losses.values()),
        "worst_net": (
            {
                "net": worst_net,
                "loss_db": losses[worst_net],
                "length_um": terms[worst_net].length_um,
                "bend_degrees": terms[worst_net].bend_degrees,
                "crossings": terms[worst_net].crossings,
            }
            if worst_net is not None
            else None
        ),
        "worst_path": {
            "loss_db": best[end] + netlist.device_loss[end],
            "net_loss_db": sum(losses[n] for n in path_nets),
            "device_loss_db": sum(netlist.device_loss[n] for n in path_nodes),
            "crossings": sum(terms[n].crossings for n in path_nets),
            "length_um": sum(terms[n].length_um for n in path_nets),
            "bend_degrees": sum(terms[n].bend_degrees for n in path_nets),
            "nets": path_nets,
            "instances": path_nodes,
        },
        "input_to_output_paths": sum(path_count[n] for n in sinks),
        "inputs": len(sources),
        "outputs": len(sinks),
        "nets_without_terms": missing,
        "incomplete": incomplete,
    }


def evaluate_archive(
    archive: Path,
    netlist: Netlist,
    *,
    a: float = DEFAULT_A_DB_PER_CM,
    b: float = DEFAULT_B_DB_PER_90,
    c: float = DEFAULT_C_DB_PER_CROSSING,
    bend_source: str = "primitives",
) -> dict:
    if (archive / "net_loss_terms.json").exists():
        terms, checks = our_terms(archive, netlist, bend_source)
    elif (archive / "run.log").exists() and _LIDAR_NET.search((archive / "run.log").read_text(errors="replace")):
        terms, checks = lidar_terms(archive, netlist)
    else:
        raise SystemExit(f"{archive}: neither net_loss_terms.json nor Net: lines in run.log")
    result = {
        "archive": str(archive),
        "netlist": netlist.source,
        "device_loss_by_kind": netlist.device_loss_by_kind,
        "checks": checks,
        "totals": {
            "nets": len(terms),
            "length_um": sum(t.length_um for t in terms.values()),
            "bend_degrees": sum(t.bend_degrees for t in terms.values()),
            "crossings_summed_over_nets": sum(t.crossings for t in terms.values()),
        },
        "default": evaluate(netlist, terms, a, b, c),
        "variants": [evaluate(netlist, terms, a, vb, vc) for vc in VARIANT_C for vb in VARIANT_B],
        "net_terms": {
            name: {"length_um": t.length_um, "bend_degrees": t.bend_degrees, "crossings": t.crossings, "pieces": t.pieces}
            for name, t in terms.items()
        },
    }
    return result


def _print(result: dict) -> None:
    d = result["default"]
    print(f"archive: {result['archive']}")
    print(f"netlist: {result['netlist']}  device losses by kind: {result['device_loss_by_kind']}")
    checks = {k: v for k, v in result["checks"].items() if k != "our_net_names"}
    print(f"checks: {json.dumps(checks)}")
    t = result["totals"]
    print(
        f"nets {t['nets']}, length {t['length_um']:.3f} um, bends {t['bend_degrees']:.1f} deg, "
        f"crossings summed over nets {t['crossings_summed_over_nets']}; "
        f"{d['input_to_output_paths']} light paths from {d['inputs']} input(s) to {d['outputs']} output(s)"
    )
    print("   A     B      C   | (a) sum nets | (b) worst net            | (c) worst path: dB, crossings, um, deg")
    for e in [d, *result["variants"]]:
        wn, wp = e["worst_net"], e["worst_path"]
        print(
            f"  {e['A_db_per_cm']:<5g} {e['B_db_per_90deg']:<6g} {e['C_db_per_crossing']:<4g}| "
            f"{e['sum_over_nets_db']:12.3f} | {wn['loss_db']:8.3f} {wn['net']:<15} | "
            f"{wp['loss_db']:8.3f}, {wp['crossings']}, {wp['length_um']:.1f}, {wp['bend_degrees']:.0f}"
        )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("archive", type=Path)
    parser.add_argument("--netlist", type=Path, required=True)
    parser.add_argument("--a", type=float, default=DEFAULT_A_DB_PER_CM, help="dB/cm")
    parser.add_argument("--b", type=float, default=DEFAULT_B_DB_PER_90, help="dB per 90 degrees")
    parser.add_argument("--c", type=float, default=DEFAULT_C_DB_PER_CROSSING, help="dB per crossing")
    parser.add_argument("--bend-source", choices=("primitives", "centerline"), default="primitives")
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    result = evaluate_archive(
        args.archive, load_netlist(args.netlist), a=args.a, b=args.b, c=args.c, bend_source=args.bend_source
    )
    _print(result)
    if args.json:
        args.json.write_text(json.dumps(result, indent=1) + "\n")
    return 1 if result["checks"].get("problems") else 0


if __name__ == "__main__":
    sys.exit(main())
