"""A circuit made in a test, in place of one read from `benchmarks/`."""

from __future__ import annotations

from typing import Any

from photonic_router.benchmark_metadata import DeclaredTables
from photonic_router.circuits import Circuit


def circuit_of(schematic: Any, name: str = "test", **tables: Any) -> Circuit:
    """The circuit of `schematic`; `tables` are fields of `DeclaredTables`."""
    return Circuit(name=name, schematic=schematic, tables=DeclaredTables(**tables))
