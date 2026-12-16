"""Reading a circuit: the one place that knows where a circuit comes from."""

from __future__ import annotations

from photonic_router.circuit_error import CircuitError
from photonic_router.circuits.description import describe
from photonic_router.circuits.reader import (
    Circuit,
    CircuitSource,
    find_circuit,
    is_gds_circuit,
    read_circuit,
)

__all__ = [
    "Circuit",
    "CircuitError",
    "CircuitSource",
    "describe",
    "find_circuit",
    "is_gds_circuit",
    "read_circuit",
]
