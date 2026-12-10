"""Placement crossing demand vs the realized crossings of the last run of a benchmark
(reads build/verification/<bench>_crossing_verification.json). Usage:
.venv/bin/python scripts/path_investigation/plan_vs_realized_crossings.py benes_32x32
(the guided router design measurement, 2026-09-04)."""

from __future__ import annotations

import json
import sys
from collections import Counter

sys.path.insert(0, ".")
from photonic_router.circuits import read_circuit
from photonic_router.crossings.crossing_demand import build_crossing_demand
from photonic_router.records.layout_from_schematic import layout_from_schematic

b = sys.argv[1]
sch = read_circuit(b).schematic
plan = build_crossing_demand(sch, layout_from_schematic(sch)).plan
plan_pairs = Counter(frozenset((e.edge_a.net_name, e.edge_b.net_name)) for e in plan.events)
d = json.load(open(f"build/verification/{b}_crossing_verification.json"))
real_pairs = Counter(frozenset((c["net_name_a"], c["net_name_b"])) for c in d["crossings"])
hit = sum(min(n, real_pairs[p]) for p, n in plan_pairs.items())
print(
    f"{b}: plan events={sum(plan_pairs.values())} stages={len(plan.stages)} | realized={sum(real_pairs.values())} | realized pairs also in plan={hit} | realized NOT in plan={sum(real_pairs.values()) - hit} | plan pairs never realized={sum(plan_pairs.values()) - hit}"
)
miss = [tuple(sorted(p)) for p in real_pairs if p not in plan_pairs][:8]
print("  unplanned examples:", miss)
