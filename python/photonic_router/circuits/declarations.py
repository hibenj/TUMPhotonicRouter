"""What the `.toml` beside a GDS says about the kinds and the instances of the circuit.

A GDS says which function built a cell (its kind) and where its ports
are. It does not say by which ports the light enters a component, how
long the light travels inside it, or which instance is an end of the
circuit. The built-in table (`port_roles.py`) knows that for the kinds of
the generic PDK. For every other kind the user writes it down, once per
kind and not per instance (design note 0009, section 5):

```toml
[kinds.my_phase_shifter]
input_ports = ["o1"]
internal_delay_um = 200.0

[instances.gc_spare]
node_type = "sink"
internal_delay_um = 0.0
```

This module reads the two tables and checks their shape: which keys
there are and what a value may be. Whether a kind, an instance or a
port exists is known only with the GDS, and `gds_source` checks that.
Every error names the file, the place in it and what may stand there.
"""

from __future__ import annotations

import json
import math
import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path

from photonic_router.circuit_error import CircuitError
from photonic_router.plm.path_length_graph import NodeType

KINDS = "kinds"
INSTANCES = "instances"
NETS = "nets"

#: a name TOML takes without quotes
_BARE_KEY = re.compile(r"[A-Za-z0-9_-]+")

_INPUT_PORTS = "input_ports"
_INTERNAL_DELAY_UM = "internal_delay_um"
_NODE_TYPE = "node_type"
_KIND_KEYS = (_INPUT_PORTS, _INTERNAL_DELAY_UM)
_INSTANCE_KEYS = (_NODE_TYPE, _INTERNAL_DELAY_UM)
_ORDER = "order"


@dataclass(frozen=True)
class KindDeclaration:
    """What the `.toml` says about every component of one kind; None: it says nothing."""

    #: the ports the light enters by; every other optical port is an
    #: output. No ports: an end of the circuit (a coupler).
    input_ports: tuple[str, ...] | None = None
    #: the length the light travels inside the component, in micrometres
    internal_delay_um: float | None = None


@dataclass(frozen=True)
class InstanceDeclaration:
    """What the `.toml` says about one instance; it wins over the entry of its kind."""

    node_type: str | None = None
    internal_delay_um: float | None = None


@dataclass(frozen=True)
class Declarations:
    """The tables `[kinds.<kind>]` and `[instances.<name>]` of one `.toml`."""

    #: the file they were read from, for the messages of the checks against the GDS
    file: Path | None = None
    kinds: Mapping[str, KindDeclaration] = field(default_factory=dict)
    instances: Mapping[str, InstanceDeclaration] = field(default_factory=dict)
    #: `order` of `[nets]`: the names of the nets in the order they are declared in, as
    #: written; None: the file does not say, and the order is that of the netlist
    net_order: tuple[str, ...] | None = None


def declarations_of_toml(
    file: Path, kinds: object, instances: object, nets: object = None
) -> Declarations:
    """The tables of a parsed `.toml` (`kinds`, `instances` and `nets` as TOML gave them), checked.

    `nets` is None when the file has no `[nets]`.

    Raises:
        CircuitError: `kinds` or `instances` is no table of tables, an
            entry holds a key that is not known, or a value is not what
            the key takes; `nets` is no table with the one key `order`,
            or `order` is no list of names or names a net twice.
    """
    of_kinds = {}
    for kind, (ports, length) in _entries(file, KINDS, kinds, _KIND_KEYS).items():
        where = header(KINDS, kind)
        of_kinds[kind] = KindDeclaration(
            input_ports=_port_names(file, where, ports),
            internal_delay_um=_length(file, where, length),
        )
    of_instances = {}
    for name, (node_type, length) in _entries(file, INSTANCES, instances, _INSTANCE_KEYS).items():
        where = header(INSTANCES, name)
        of_instances[name] = InstanceDeclaration(
            node_type=_node_type(file, where, node_type),
            internal_delay_um=_length(file, where, length),
        )
    return Declarations(
        file=file, kinds=of_kinds, instances=of_instances, net_order=_net_order(file, nets)
    )


def _net_order(file: Path, nets: object) -> tuple[str, ...] | None:
    """`order` of the table `[nets]`; None when the file has no such table."""
    if nets is None:
        return None
    takes = f"[{NETS}] takes {_ORDER}, the names of the nets in the order they are declared in"
    if not isinstance(nets, dict):
        raise CircuitError(f"{file}: '{NETS}' must be a table; {takes}")
    for key in nets:
        if key != _ORDER:
            raise CircuitError(f"{file}: [{NETS}] has the key '{key}', which is not known; {takes}")
    order = nets.get(_ORDER)
    if not isinstance(order, list) or not all(isinstance(name, str) for name in order):
        raise CircuitError(
            f'{file}: [{NETS}] {_ORDER} must be a list of net names such as ["n0", "n1"], '
            f"it is {order!r}"
        )
    seen: set[str] = set()
    for name in order:
        # a netlist does not tell upper case from lower case
        if name.upper() in seen:
            raise CircuitError(f"{file}: [{NETS}] {_ORDER} names the net '{name}' twice")
        seen.add(name.upper())
    return tuple(order)


def _entries(
    file: Path, table: str, entries: object, keys: tuple[str, str]
) -> dict[str, tuple[object, object]]:
    """The entries of `[kinds]` or `[instances]`: name -> the values of its two keys.

    A key the entry does not hold has the value None. Every key an entry
    holds is one of `keys`.
    """
    if not isinstance(entries, dict):
        raise CircuitError(
            f"{file}: '{table}' must hold one table per name ([{table}.<name>]), "
            f"it is {type(entries).__name__}"
        )
    values: dict[str, tuple[object, object]] = {}
    for name, entry in entries.items():
        if not isinstance(entry, dict):
            raise CircuitError(
                f"{file}: [{table}] holds '{name}' as a value; write a table "
                f"{header(table, name)} with {_listed(keys)}"
            )
        for key, value in entry.items():
            if key not in keys:
                # TOML reads `[instances.a.b]` as the key `b` of the entry `a`
                dotted = (
                    f"; a name with a dot in it is written in quotes: "
                    f"{header(table, f'{name}.{key}')}"
                    if isinstance(value, dict)
                    else ""
                )
                raise CircuitError(
                    f"{file}: {header(table, name)} has the key '{key}', which is not known; "
                    f"an entry of [{table}] takes {_listed(keys)}{dotted}"
                )
        values[str(name)] = (entry.get(keys[0]), entry.get(keys[1]))
    return values


def _port_names(file: Path, where: str, ports: object) -> tuple[str, ...] | None:
    if ports is None:
        return None
    if not isinstance(ports, list) or not all(isinstance(port, str) for port in ports):
        raise CircuitError(
            f"{file}: {where} {_INPUT_PORTS} must be a list of port names such as "
            f'["o1", "o2"] (an empty list for an end of the circuit), it is {ports!r}'
        )
    if len(set(ports)) != len(ports):
        raise CircuitError(f"{file}: {where} {_INPUT_PORTS} names a port twice: {ports!r}")
    return tuple(ports)


def _length(file: Path, where: str, length: object) -> float | None:
    if length is None:
        return None
    # `true` is a number to Python and no length; `nan` and `inf` are numbers to TOML
    if not isinstance(length, bool) and isinstance(length, (int, float)):
        try:
            um = float(length)
        except OverflowError:
            um = math.inf
        if math.isfinite(um) and um >= 0:
            return um
    raise CircuitError(
        f"{file}: {where} {_INTERNAL_DELAY_UM} must be a length in micrometres, "
        f"0 or more, it is {str(length)[:40]}"
    )


def _node_type(file: Path, where: str, node_type: object) -> str | None:
    if node_type is None:
        return None
    known = [member.value for member in NodeType]
    if node_type not in known:
        raise CircuitError(
            f"{file}: {where} {_NODE_TYPE} must be one of {_listed(known)}, it is {node_type!r}"
        )
    return str(node_type)


def header(table: str, name: str) -> str:
    """The line that opens the entry `name` of `table`, as it is written in the file."""
    key = name if _BARE_KEY.fullmatch(name) else json.dumps(name)
    return f"[{table}.{key}]"


def _listed(names: tuple[str, ...] | list[str]) -> str:
    return ", ".join(f"'{name}'" for name in names)
