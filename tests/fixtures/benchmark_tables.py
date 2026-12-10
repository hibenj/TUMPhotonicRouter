"""The tables of a benchmark module as tests read them.

The router reads three tables of a module
(`photonic_router.benchmark_metadata.declared_tables`). The 13 Benes
modules declare four more constants (`TOPOLOGY_METADATA`, `NODE_DEPTHS`,
`NODE_RANKS`, `EDGE_RANKS`) that only tests read; they are read here.
"""

from __future__ import annotations

import importlib
from typing import Any

from photonic_router.benchmark_metadata import (
    declared_tables,
    resolve_internal_delays_for_instances,
)


def load_benchmark_metadata(benchmark_name: str, schematic: Any = None) -> dict[str, Any]:
    """The tables of `benchmarks/<benchmark_name>.py`, the internal delays resolved.

    Without `schematic` the benchmark's own `build_schematic()` gives it.
    """
    benchmark_module = importlib.import_module(f"benchmarks.{benchmark_name}")
    tables = declared_tables(benchmark_module)
    if schematic is None:
        schematic = benchmark_module.build_schematic()
    internal_delays_um = resolve_internal_delays_for_instances(
        schematic, dict(tables.internal_delays_um)
    )

    return {
        "node_types": tables.node_types,
        "internal_delays_um": internal_delays_um,
        "input_ports_by_component": tables.input_ports_by_component,
        "topology_metadata": getattr(benchmark_module, "TOPOLOGY_METADATA", {}),
        "node_depths": getattr(benchmark_module, "NODE_DEPTHS", {}),
        "node_ranks": getattr(benchmark_module, "NODE_RANKS", {}),
        "edge_ranks": getattr(benchmark_module, "EDGE_RANKS", {}),
    }
