"""Rebuild an extracted circuit with generic-PDK components and write it as a benchmark.

Private-circuits plan, 2026-10-05. ``generic_schematic`` replaces every
extracted component by a generic gdsfactory component parameterized to
reproduce the original port geometry (``GenericMapping``), rotated and moved so
that its ports coincide with the original ones; ``write_benchmark_module``
writes the result as a benchmark module with ``build_schematic``. The
extraction itself is ``gds_circuit_extraction``.
"""

from __future__ import annotations

import functools
import json
import math
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from photonic_router.gds.gds_circuit_components import (
    arm_pair_path_length_um,
    directional_coupler_path_length_um,
    register_generic_components,
)
from photonic_router.gds.gds_circuit_extraction import (
    ExtractedCircuit,
    ExtractedComponent,
    ExtractedPort,
)
from photonic_router.port_roles import INPUT, component_port_role


@dataclass(frozen=True)
class GenericMapping:
    """How a kind becomes a generic component.

    ``port_names_by_side`` maps the original port's side in the component
    frame (``left``/``right``/``top``/``bottom``, with ``_lower``/``_upper``
    suffixes when two ports share a side) to the generic port name;
    ``settings`` derives the component settings from the extracted
    component (its ports and measured geometry; ``None``: none);
    ``generic_ports`` gives the generic component's port
    positions and orientations for those settings (name -> (x, y, angle)).
    """

    #: the generic component's name, or a callable of the extracted ports
    #: choosing it (a ring with one bus or two)
    component: Any
    port_names_by_side: dict[str, str]
    settings: Any = None
    generic_ports: Any = None

    def component_name(self, ports: tuple[ExtractedPort, ...]) -> str:
        """The generic component's name for an extracted component with these ``ports``.

        ``component`` itself when it is a name, otherwise what it returns for
        ``ports``.
        """
        return self.component(ports) if callable(self.component) else self.component


def side_labels(
    ports: tuple[ExtractedPort, ...], light_direction: tuple[float, float] | None = None
) -> list[str]:
    """``left``, ``right_lower``, ``right_upper``, ...: the side of each port, disambiguated.

    By default the side is the port's side in the component's own frame.
    With ``light_direction`` (a unit vector in the chip frame, where the
    circuit's light flows) the side is taken relative to the flow instead:
    a port facing against the flow is ``left``, the input side of every
    generic mapping, one facing along it ``right``; a port facing across
    the flow keeps its local side. The generic 2x2 is symmetric, so the
    extractor's local frame cannot tell a design's input side from its
    output side; the owner names the direction per circuit
    (`benchmarks/private/configs`), chosen as the one under which the
    original's path lengths balance (private-circuits plan, 2026-10-07).
    """

    by_side: dict[str, list[int]] = {}
    for index, port in enumerate(ports):
        by_side.setdefault(_port_side(port, light_direction), []).append(index)
    labels = [""] * len(ports)
    for side, indexes in by_side.items():
        if len(indexes) == 1:
            labels[indexes[0]] = side
            continue
        if light_direction is not None and side in ("left", "right"):
            # lower and upper across the flow, in the frame the generic
            # component ends up in (a half turn swaps them with the flow)
            across = (-light_direction[1], light_direction[0])
            ordered = sorted(
                indexes,
                key=lambda i: ports[i].position[0] * across[0] + ports[i].position[1] * across[1],
            )
        else:
            axis = 1 if side in ("left", "right") else 0
            ordered = sorted(indexes, key=lambda i: ports[i].local_position[axis])
        for rank, index in enumerate(ordered):
            suffix = "lower" if rank == 0 else "upper" if rank == len(ordered) - 1 else f"mid{rank}"
            labels[index] = f"{side}_{suffix}"
    return labels


#: a net shorter than this joins two abutting components and is not emitted
ABUT_UM = 0.5

#: how ``generic_schematic`` orders the nets: by increasing port distance
#: (``chord``), decreasing (``chord_desc``), or as extracted (``extraction``)
NetOrder = str


def _port_side(port: ExtractedPort, light_direction: tuple[float, float] | None) -> str:
    if light_direction is None:
        return port.local_side
    along = port.normal[0] * light_direction[0] + port.normal[1] * light_direction[1]
    if along < -0.5:
        return "left"  # faces against the flow: the light enters here
    if along > 0.5:
        return "right"
    return port.local_side


def _nets_in_order(circuit: ExtractedCircuit, net_order: NetOrder) -> list[Any]:
    """The circuit's two-ported nets that need a route, in ``net_order``.

    ``chord`` sorts by the straight distance between the two ports, shortest
    first, ``chord_desc`` longest first, both with the net name as the
    tie-break; ``extraction`` keeps the circuit's order. A net shorter than
    ``ABUT_UM`` joins two abutting components and is left out. Raises
    ``ValueError`` for another order.
    """

    ports_by_name = {component.name: component.ports for component in circuit.components}

    def chord_um(net: Any) -> float:
        (a_name, a_index), (b_name, b_index) = net.endpoints
        ax, ay = ports_by_name[a_name][a_index].position
        bx, by = ports_by_name[b_name][b_index].position
        return math.hypot(bx - ax, by - ay)

    two_ported = [net for net in circuit.nets if len(net.endpoints) == 2]
    if net_order == "chord":
        two_ported.sort(key=lambda net: (chord_um(net), net.name))
    elif net_order == "chord_desc":
        two_ported.sort(key=lambda net: (-chord_um(net), net.name))
    elif net_order != "extraction":
        raise ValueError(f"unknown net order {net_order!r}")
    return [net for net in two_ported if chord_um(net) >= ABUT_UM]


def generic_schematic(
    circuit: ExtractedCircuit,
    mappings: dict[str, GenericMapping],
    net_order: NetOrder = "chord",
    light_direction: tuple[float, float] | None = None,
) -> Any:
    """Rebuild the circuit as a gdsfactory Schematic of generic components placed by their ports.

    The flow routes nets in declaration order within their topological
    layers and is sensitive to it on these circuits (a short connection
    routed after a long one across its corridor may find its port walled
    in, a long one routed after many short ones may find no corridor), so
    the order is a parameter; ``chord`` (shortest first) is the default.
    """

    from gdsfactory.gpdk import get_generic_pdk
    from gdsfactory.schematic import Instance, Net, Placement, Schematic

    get_generic_pdk().activate()  # the Instance validation resolves the component names
    register_generic_components()
    schematic = Schematic()
    port_name_of: dict[tuple[str, int], str] = {}
    for component in circuit.components:
        mapping = mappings.get(component.kind)
        if mapping is None:
            raise ValueError(f"no generic mapping for kind {component.kind!r} ({component.name})")
        labels = side_labels(component.ports, light_direction)
        settings = mapping.settings(component) if mapping.settings else {}
        component_name = mapping.component_name(component.ports)
        generic_ports = _generic_component_ports(component_name, settings)
        if mapping.generic_ports is not None:
            generic_ports = {**generic_ports, **mapping.generic_ports(settings)}
        # rotation: the first port's generic orientation must point along the original normal
        first_label = labels[0]
        first_name = mapping.port_names_by_side.get(
            first_label, mapping.port_names_by_side.get(first_label.split("_")[0])
        )
        if first_name is None:
            raise ValueError(f"{component.name}: no generic port for side {first_label!r}")
        gx, gy, g_angle = generic_ports.get(first_name, (0.0, 0.0, 180.0))
        # a generic port with orientation a faces direction a (its normal into
        # the waveguide); the rotation turns that onto the original normal
        original_angle = math.degrees(
            math.atan2(component.ports[0].normal[1], component.ports[0].normal[0])
        )
        rotation = float(round(((original_angle - g_angle) % 360.0) / 90.0) * 90 % 360)
        rad = math.radians(rotation)
        rx = gx * math.cos(rad) - gy * math.sin(rad)
        ry = gx * math.sin(rad) + gy * math.cos(rad)
        px, py = component.ports[0].position
        placement = Placement(x=px - rx, y=py - ry, rotation=rotation, mirror=False)
        schematic.add_instance(
            component.name, Instance(component=component_name, settings=settings), placement
        )
        for index, label in enumerate(labels):
            name = mapping.port_names_by_side.get(
                label, mapping.port_names_by_side.get(label.split("_")[0])
            )
            if name is None:
                raise ValueError(f"{component.name}: no generic port for side {label!r}")
            port_name_of[(component.name, index)] = name
    for net in _nets_in_order(circuit, net_order):
        (a_name, a_index), (b_name, b_index) = net.endpoints
        p1 = f"{a_name},{port_name_of[(a_name, a_index)]}"
        p2 = f"{b_name},{port_name_of[(b_name, b_index)]}"
        schematic.add_net(
            Net(
                p1=p1,
                p2=p2,
                name=f"{a_name}_{port_name_of[(a_name, a_index)]}"
                f"_to_{b_name}_{port_name_of[(b_name, b_index)]}",
            )
        )
    return schematic


_GENERIC_PORT_CACHE: dict[
    tuple[str, tuple[tuple[str, Any], ...]], dict[str, tuple[float, float, float]]
] = {}


def overlapping_instances(layout: Any, tolerance_um: float = 0.01) -> list[tuple[str, str]]:
    """The pairs of instances whose bounding boxes overlap (elements must never overlap).

    The owner's rule (2026-10-06, the second Clements mesh): a rebuilt circuit
    may not place two elements over each other, even where moving them apart
    departs from the original layout. Bounding boxes over all layers; a
    shared edge within ``tolerance_um`` does not count.
    """

    boxes = []
    for instance in layout.insts:
        box = instance.dbbox()
        boxes.append((str(instance.name), box.left, box.bottom, box.right, box.top))
    pairs: list[tuple[str, str]] = []
    for index, (name_a, left_a, bottom_a, right_a, top_a) in enumerate(boxes):
        for name_b, left_b, bottom_b, right_b, top_b in boxes[index + 1 :]:
            overlap_x = min(right_a, right_b) - max(left_a, left_b)
            overlap_y = min(top_a, top_b) - max(bottom_a, bottom_b)
            if overlap_x > tolerance_um and overlap_y > tolerance_um:
                pairs.append((name_a, name_b))
    return pairs


def _generic_component_ports(
    component: str, settings: dict[str, Any]
) -> dict[str, tuple[float, float, float]]:
    """The generic component's optical ports (name -> (x, y, orientation)), read from gdsfactory."""

    key = (component, tuple(sorted(settings.items())))
    cached = _GENERIC_PORT_CACHE.get(key)
    if cached is not None:
        return cached
    import gdsfactory as gf

    built = gf.get_component(component, **settings)
    ports = {
        port.name: (float(port.center[0]), float(port.center[1]), float(port.orientation))
        for port in built.ports
        # a port without a name cannot be looked up by one
        if port.port_type == "optical" and port.name is not None
    }
    _GENERIC_PORT_CACHE[key] = ports
    return ports


#: the extracted kinds that are a circuit's couplers (one optical port each):
#: an open end stands for an I/O cell missing from the file (an edge coupler
#: the foundry did not ship) and counts as one too
COUPLER_KINDS = frozenset({"gc", "edge_coupler", "open_end"})
#: the extracted kinds whose instance is a dead end: a sink of the circuit,
#: labelled ``sink`` (light only goes into it, like an output, but it is not
#: one of the circuit's outputs and takes no part in output matching)
STUB_NODE_KINDS = frozenset({"endcap"})


def _coupler_node_types(
    schematic: Any, kind_of: dict[str, str], component_of: dict[str, str]
) -> dict[str, str]:
    """``input`` or ``output`` for every coupler whose net ends on a port with a role."""
    node_types: dict[str, str] = {}
    for bundle in schematic.netlist.routes.values():
        for p1, p2 in bundle.links.items():
            for coupler_spec, other_spec in ((p1, p2), (p2, p1)):
                coupler, _ = coupler_spec.split(",")
                other, other_port = other_spec.split(",")
                if kind_of.get(coupler) not in COUPLER_KINDS or kind_of.get(other) in COUPLER_KINDS:
                    continue
                role = component_port_role(component_of.get(other, ""), other_port)
                if role is not None:
                    node_types[coupler] = "input" if role == INPUT else "output"
    return node_types


def _internal_delay_um(instance: Any) -> float:
    """The optical length through one instance, in um; 0 for a component without one."""
    settings = dict(instance.settings)
    if instance.component == "mmi2x2":
        return float(settings["length_mmi"]) + 2 * float(settings["length_taper"])
    if instance.component == "arm_pair":
        return float(arm_pair_path_length_um(**settings))
    if instance.component == "directional_coupler":
        return float(directional_coupler_path_length_um(**settings))
    if "length" in settings:
        return float(settings["length"])
    return 0.0


def benchmark_metadata(
    schematic: Any,
    circuit: ExtractedCircuit,
    node_type_overrides: dict[str, str] | None = None,
) -> tuple[dict[str, str], dict[str, float]]:
    """``NODE_TYPES`` and ``INTERNAL_DELAYS_UM`` of the generated module, for the path-length
    analysis (`photonic_router.benchmark_metadata.load_benchmark_metadata`).

    A coupler whose net ends on the input side of the component it feeds
    (`port_roles.INPUT_PORTS_BY_COMPONENT`, the components' fan-in) is an
    ``input`` of the circuit, one on an output side an ``output``; an open
    end (an I/O cell missing from the file) is labelled like a coupler; an
    end cap is a ``sink`` (its stub hangs on an unused input port, where
    fan-in alone cannot tell the two ends apart, and it is no output of the
    circuit); ``node_type_overrides`` (the private configuration) has the
    last word.
    The internal delays are the optical lengths through the components the
    light passes: the MMI's body
    and tapers, every straight's and heater's length, the arm pair's arm;
    couplers and rings carry 0 (a ring circuit is not matched).
    """

    kind_of = {component.name: component.kind for component in circuit.components}
    component_of = {name: inst.component for name, inst in schematic.netlist.instances.items()}
    node_types: dict[str, str] = {
        name: "sink" for name, kind in kind_of.items() if kind in STUB_NODE_KINDS
    }
    node_types.update(_coupler_node_types(schematic, kind_of, component_of))
    node_types.update(node_type_overrides or {})
    delays = {
        str(name): round(_internal_delay_um(instance), 3)
        for name, instance in schematic.netlist.instances.items()
    }
    return node_types, delays


def write_benchmark_module(
    schematic: Any,
    path: str | Path,
    *,
    title: str,
    flags: tuple[str, ...],
    config: Mapping[str, str] | None = None,
    node_types: dict[str, str] | None = None,
    internal_delays_um: dict[str, float] | None = None,
) -> None:
    """Write a benchmark module (``build_schematic`` and the path-length metadata
    ``NODE_TYPES`` and ``INTERNAL_DELAYS_UM`` when given) and, next to it, its
    default flags and configuration overlay as ``<module>.toml``
    (``benchmarks/<name>.toml`` format)."""

    lines = [
        f'"""{title}',
        "",
        "Generated by python/photonic_router/gds/gds_circuit_extraction.py from a confidential tape-out",
        "GDS (private-circuits plan, 2026-10-05); never versioned.",
        '"""',
        "",
        "from __future__ import annotations",
        "",
        "from gdsfactory.gpdk import get_generic_pdk",
        "from gdsfactory.schematic import Instance, Net, Placement, Schematic",
        "",
        "from photonic_router.gds.gds_circuit_components import register_generic_components",
        "",
        "INSTANCES = (",
    ]
    for name, instance in schematic.netlist.instances.items():
        placement = schematic.placements[name]
        lines.append(
            f"    ({name!r}, {instance.component!r}, {dict(instance.settings)!r}, "
            f"{placement.x!r}, {placement.y!r}, {placement.rotation!r}),"
        )
    lines += [")", "", "NETS = ("]
    for net_name, bundle in schematic.netlist.routes.items():
        for p1, p2 in bundle.links.items():
            lines.append(f"    ({net_name!r}, {p1!r}, {p2!r}),")
    lines.append(")")
    if node_types is not None:
        lines += ["", "NODE_TYPES: dict[str, str] = {"]
        lines += [f"    {name!r}: {kind!r}," for name, kind in node_types.items()]
        lines.append("}")
    if internal_delays_um is not None:
        lines += ["", "INTERNAL_DELAYS_UM: dict[str, float] = {"]
        lines += [f"    {name!r}: {delay!r}," for name, delay in internal_delays_um.items()]
        lines.append("}")
    lines += [
        "",
        "",
        "def build_schematic() -> Schematic:",
        "    get_generic_pdk().activate()",
        "    register_generic_components()",
        "    schematic = Schematic()",
        "    for name, component, settings, x, y, rotation in INSTANCES:",
        "        schematic.add_instance(",
        "            name,",
        "            Instance(component=component, settings=dict(settings)),",
        "            Placement(x=x, y=y, rotation=rotation, mirror=False),",
        "        )",
        "    for net_name, p1, p2 in NETS:",
        "        schematic.add_net(Net(p1=p1, p2=p2, name=net_name))",
        "    return schematic",
        "",
    ]
    Path(path).write_text("\n".join(lines), encoding="utf-8")
    Path(path).with_suffix(".toml").write_text(
        defaults_toml(title, flags, config), encoding="utf-8"
    )


def _toml_scalar(token: str) -> str:
    """A command-line value token as a TOML value (bool, int, float or string)."""
    if token in ("true", "false"):
        return token
    for convert in (int, float):
        try:
            value = convert(token)
        except ValueError:
            continue
        if repr(value) == token:
            return token
    return json.dumps(token)


def defaults_toml(
    title: str, flags: tuple[str, ...], config: Mapping[str, str] | None = None
) -> str:
    """The text of a ``benchmarks/<name>.toml``.

    ``[flags]`` holds the flag tokens ``--name value ...``; a flag given twice
    keeps its last value (argparse's rule). ``[config]`` holds the
    configuration overlay, name without the ``PHOTONIC_ROUTER_`` prefix to
    value, when one is given.
    """
    pairs: dict[str, str] = {}
    for index in range(0, len(flags), 2):
        pairs[flags[index].removeprefix("--")] = flags[index + 1]
    lines = [f"# {title}; CLI flags override.", ""]
    if pairs:
        lines.append("[flags]")
        lines += [f"{key} = {_toml_scalar(value)}" for key, value in pairs.items()]
    if config:
        lines += ["", "[config]"]
        lines += [f"{key} = {json.dumps(value)}" for key, value in config.items()]
    return "\n".join(lines) + "\n"


def _port_span_and_separation(ports: tuple[ExtractedPort, ...]) -> tuple[float, float]:
    xs = [port.local_position[0] for port in ports]
    span = max(xs) - min(xs)
    left = sorted(port.local_position[1] for port in ports if port.local_side == "left")
    separation = (left[-1] - left[0]) if len(left) >= 2 else 0.0
    return span, separation


def _mmi_settings(component: ExtractedComponent) -> dict[str, float]:
    span, separation = _port_span_and_separation(component.ports)
    length_taper = 10.0
    width_taper = 1.0
    gap = max(separation - width_taper, 0.25)
    return {
        "length_taper": length_taper,
        "length_mmi": max(span - 2 * length_taper, 1.0),
        "gap_mmi": gap,
        "width_taper": width_taper,
        "width_mmi": max(2.5, gap + 2 * width_taper + 1.0),
    }


def _heater_settings(component: ExtractedComponent) -> dict[str, Any]:
    """The heater's length from its port span, without the generic via stacks.

    The generic heater's contact via stacks stick out 16 um past both
    waveguide ends and are obstacles; the foundry heaters of the owner's
    circuits keep their metal along the waveguide, and an MMI output often
    sits 20 um before a heater input. Without the stacks the heater has no
    electrical ports, which these photonic-only benchmarks do not need.
    """

    span, _ = _port_span_and_separation(component.ports)
    return {"length": round(span, 3), "via_stack": None}


def _ring_settings(component: ExtractedComponent) -> dict[str, float]:
    """A one-bus ring's coupling length so that its bus ports span the original ones.

    ``ring_single`` puts ``o2`` at x = radius + 3 and ``o1`` at
    -(radius + 3) - length_x for the default radius of 10 um (measured on
    the generic PDK: o1 at -13 - length_x, o2 at 13); a two-bus ring keeps
    the generic defaults.
    """

    if len(component.ports) != 2:
        return {}
    span, _separation = _port_span_and_separation(component.ports)
    return {"length_x": max(span - 26.0, 0.0)}


def _waveguide_settings(component: ExtractedComponent) -> dict[str, float]:
    span, _separation = _port_span_and_separation(component.ports)
    return {"length": round(span, 3)}


def _measured_um(component: ExtractedComponent, key: str) -> float:
    """The length the extractor measured for ``component`` under ``key`` of its geometry."""

    value = component.geometry[key]
    if not isinstance(value, (int, float)):
        raise TypeError(f"{component.name}: geometry[{key!r}] is {value!r}, not a length")
    return value


def _arm_pair_settings(component: ExtractedComponent, bend_radius_um: float) -> dict[str, float]:
    """An arm pair's arms from the extractor's geometry, its pitches from the ports."""

    by_side: dict[str, list[float]] = {}
    for port in component.ports:
        by_side.setdefault(port.local_side, []).append(port.local_position[1])
    left, right = by_side.get("left", [0.0]), by_side.get("right", [0.0])
    return {
        "arm_length": _measured_um(component, "arm_length_um"),
        "arm_separation": _measured_um(component, "arm_separation_um"),
        "extension": _measured_um(component, "extension_um"),
        "pitch_in": round(max(left) - min(left), 3) if len(left) == 2 else 2.0,
        "pitch_out": round(max(right) - min(right), 3) if len(right) == 2 else 2.0,
        "bend_radius": bend_radius_um,
    }


def _stub_settings(_component: ExtractedComponent) -> dict[str, float]:
    return {"length": STUB_LENGTH_UM}


def _directional_coupler_settings(
    component: ExtractedComponent, bend_radius_um: float
) -> dict[str, float]:
    """A directional coupler's section lengths from the extractor's geometry, its pitches
    from the ports."""

    by_side: dict[str, list[float]] = {}
    for port in component.ports:
        by_side.setdefault(port.local_side, []).append(port.local_position[1])
    left, right = by_side.get("left", [0.0]), by_side.get("right", [0.0])
    geometry = component.geometry
    # the extractor measures from the arms outward; the generic component
    # runs left to right, so with the arms on its right the arms' extension
    # is the component's right-hand one
    extension_in = _measured_um(component, "extension_um")
    extension_out = _measured_um(component, "extension_out_um")
    if geometry.get("arms_side") == "right":
        extension_in, extension_out = extension_out, extension_in
    pitch_in = (
        round(max(left) - min(left), 3) if len(left) == 2 else _measured_um(component, "pitch_um")
    )
    pitch_out = (
        round(max(right) - min(right), 3)
        if len(right) == 2
        else _measured_um(component, "pitch_um")
    )
    # the generic coupler spreads with two 90-degree bends per side: a side the
    # original spreads less (its waveguides turn away right after the coupling
    # section) is spread to the least the bends need, and its ports move out
    gap = _measured_um(component, "gap_pitch_um")
    least_pitch = gap + 4 * bend_radius_um + 1.0
    least_extension = 2 * bend_radius_um
    return {
        "coupling_length": _measured_um(component, "coupling_length_um"),
        "gap_pitch": gap,
        "extension": max(extension_in, least_extension),
        "extension_out": max(extension_out, least_extension),
        "pitch_in": max(pitch_in, least_pitch),
        "pitch_out": max(pitch_out, least_pitch),
        "bend_radius": bend_radius_um,
    }


#: an end cap or an open end is rebuilt as a straight of this length whose
#: ``o1`` sits at the waveguide's end; its ``o2`` stays unconnected
STUB_LENGTH_UM = 10.0


def default_generic_mappings(bend_radius_um: float = 5.0) -> dict[str, GenericMapping]:
    """The generic replacements: MMI2x2, heater, bare arm, arm pair, couplers, ring, stubs.

    ``bend_radius_um`` is the routing bend radius of the benchmark; the arm
    pair is drawn with the same 90-degree bends the router uses.
    """

    any_side_o1 = dict.fromkeys(("left", "right", "top", "bottom"), "o1")
    stub = GenericMapping(
        component="straight", port_names_by_side=any_side_o1, settings=_stub_settings
    )
    return {
        "endcap": stub,
        "open_end": stub,
        # a bare waveguide arm kept as a fixed component (a heater cell
        # without metal, a delay arm): a straight of its span
        "waveguide": GenericMapping(
            component="straight",
            port_names_by_side={"left": "o1", "right": "o2"},
            settings=_waveguide_settings,
        ),
        # an MZI arm pair with its S-bends (python/photonic_router/gds/gds_circuit_components.py)
        "arm_pair": GenericMapping(
            component="arm_pair",
            port_names_by_side={
                "left_lower": "o1",
                "left_upper": "o2",
                "right_upper": "o3",
                "right_lower": "o4",
            },
            settings=functools.partial(_arm_pair_settings, bend_radius_um=bend_radius_um),
        ),
        "mmi2x2": GenericMapping(
            component="mmi2x2",
            port_names_by_side={
                "left_lower": "o1",
                "left_upper": "o2",
                "right_upper": "o3",
                "right_lower": "o4",
            },
            settings=_mmi_settings,
        ),
        "heater": GenericMapping(
            component="straight_heater_metal",
            port_names_by_side={"left": "o1", "right": "o2"},
            settings=_heater_settings,
        ),
        "gc": GenericMapping(
            component="grating_coupler_te",
            port_names_by_side=any_side_o1,
        ),
        "edge_coupler": GenericMapping(
            component="edge_coupler_silicon",
            port_names_by_side=any_side_o1,
        ),
        "directional_coupler": GenericMapping(
            component="directional_coupler",
            port_names_by_side={
                "left_lower": "o1",
                "left_upper": "o2",
                "right_upper": "o3",
                "right_lower": "o4",
            },
            settings=lambda component: _directional_coupler_settings(component, bend_radius_um),
        ),
        "ring": GenericMapping(
            component=lambda ports: "ring_single" if len(ports) == 2 else "ring_double",
            port_names_by_side={
                "left": "o1",
                "right": "o2",
                "left_lower": "o1",
                "right_lower": "o2",
                "left_upper": "o3",
                "right_upper": "o4",
            },
            settings=_ring_settings,
        ),
    }
