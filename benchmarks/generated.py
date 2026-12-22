"""Circuits made from a seed: placements and nets outside the benchmark families.

Every pinned benchmark belongs to one of five families, and a router can be
right on all of them and wrong beside them (issue 51). `generated_circuit`
builds a circuit of generic PDK components from a kind, a seed and `Limits`;
the same three always give the same circuit. This module is no benchmark of
its own: `scripts/generated_circuits_check.py` routes what it makes.

The kinds:

- `random`: grating couplers left and right, components between them, nets
  drawn at random between ports that `joinable` accepts: each has the other
  far enough ahead for a bend, and two that face each other are in line or
  far enough beside each other for two bends;
- `tangled`: the same placements, nets between any two ports that are
  `Limits.ahead_radii` bend radii apart, also two that look away from each
  other; whether such a net has a route in its limits is not established;
- `pair`: two couplers into the two inputs of an `mmi2x2`, which lie closer
  together than a grid cell;
- `edge`: a net whose first port faces the chip edge a few bend radii away;
- `obstacle`: two couplers that face each other and an unconnected
  waveguide across the line between them;
- `offset`: two ports that face each other with a sideways offset of up to
  three bend radii.

What every circuit keeps: right-angle placements, bounding boxes at least
`Limits.spacing_um` apart, a port in at most one net, no net within one
instance, optical ports 0.5 um wide only. In `random` and `tangled`, of the
ports of one instance that lie closer together than a grid cell at most one
carries a net unless `Limits.close_ports` is set; the kind `pair` is the
case where two do.
"""

from __future__ import annotations

import math
import random
from collections.abc import Callable
from dataclasses import dataclass
from functools import cache

import gdsfactory as gf
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic

COUPLER = "grating_coupler_te"

#: what the kind `random` places between the couplers
COMPONENTS = (
    "mmi1x2",
    "mmi2x2",
    "straight",
    "mzi",
    "ring_single",
    "bend_euler",
    "bend_circular",
    "coupler",
    "crossing",
)

_PORT_WIDTH_UM = 0.5
_TRIES_PER_AREA = 200
_AREA_GROWTH = 1.1


@dataclass(frozen=True)
class Limits:
    """What a generated circuit stays within; the defaults are those of the regular run.

    `grid_um` and `bend_radius_um` are the routing grid and the bend radius
    the circuit is meant to be routed with: `run_flags` hands them to the
    run, and the distances of the kinds `edge` and `offset` are drawn in bend
    radii. `density` is the share of the area between the coupler columns that
    the components fill, each with its spacing around it. `rotations` are the
    right angles a component may be turned by, and so the directions its
    ports face. `ahead_radii` and `beside_radii` are the distances of
    `joinable`, in bend radii. `close_ports` lets two ports of one instance
    that are closer together than a grid cell both carry a net.
    """

    grid_um: float = 2.0
    bend_radius_um: float = 5.0
    placement_step_um: float = 0.5
    spacing_um: float = 20.0
    density: float = 0.25
    rotations: tuple[int, ...] = (0, 90, 180, 270)
    mirrored_share: float = 0.25
    max_components: int = 6
    max_couplers_per_side: int = 4
    max_nets: int = 12
    chip_room_um: float = 60.0
    ahead_radii: float = 2.0
    beside_radii: float = 2.0
    close_ports: bool = False

    def __post_init__(self) -> None:
        """Refuse limits no circuit can keep, naming the field."""
        for name in ("grid_um", "bend_radius_um", "placement_step_um"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive, not {getattr(self, name)}")
        if not 0 < self.density <= 1:
            raise ValueError(f"density must be above 0 and at most 1, not {self.density}")
        if not self.rotations or any(angle not in (0, 90, 180, 270) for angle in self.rotations):
            raise ValueError(f"rotations must be right angles, not {self.rotations}")
        if self.ahead_radii < 0 or self.beside_radii < 0:
            raise ValueError("ahead_radii and beside_radii must not be negative")
        if min(self.max_components, self.max_couplers_per_side, self.max_nets) < 1:
            raise ValueError("a circuit needs a component, a coupler per side and a net")


@dataclass(frozen=True)
class GeneratedCircuit:
    """A circuit and the room around it that belongs to it (`--chip-add-x-um`, `-y-um`)."""

    schematic: Schematic
    chip_room_um: float


@dataclass(frozen=True)
class PlacedPort:
    """An optical port of a placed instance, in micrometers and degrees."""

    name: str
    x: float
    y: float
    orientation: float


@dataclass(frozen=True)
class PlacedInstance:
    """An instance where it stands: its box (left, bottom, right, top) and its ports."""

    name: str
    component: str
    placement: Placement
    box: tuple[float, float, float, float]
    ports: tuple[PlacedPort, ...]


@cache
def _cell(
    component: str, length_um: float | None
) -> tuple[tuple[float, float, float, float], tuple[PlacedPort, ...]]:
    """Box and optical ports of a component as the PDK draws it, unplaced."""
    settings = {} if length_um is None else {"length": length_um}
    cell = gf.get_component(component, **settings)
    box = cell.dbbox()
    ports = tuple(
        PlacedPort(str(port.name), *port.dcenter, float(port.orientation))
        for port in cell.ports
        if port.port_type == "optical" and abs(port.dwidth - _PORT_WIDTH_UM) < 1e-6
    )
    return (box.left, box.bottom, box.right, box.top), ports


def _turned(x: float, y: float, rotation: int, mirror: bool) -> tuple[float, float]:
    """A point mirrored at the y axis if asked and then turned about the origin."""
    if mirror:
        x = -x
    for _ in range(rotation // 90):
        x, y = -y, x
    return x, y


def place(
    name: str,
    component: str,
    at: tuple[float, float],
    *,
    rotation: int = 0,
    mirror: bool = False,
    length_um: float | None = None,
) -> PlacedInstance:
    """The instance mirrored at its origin, turned about it and moved to `at`.

    The placement names the middle of the box (anchor `cc`): without an
    anchor the mirror of `layout_from_schematic` also moves the component
    sideways (measured on `mmi1x2`: its box lies at 4.5 to 30 um, where a
    mirror at the origin gives -15.5 to 10).
    """
    (left, bottom, right, top), ports = _cell(component, length_um)
    corners = [_turned(x, y, rotation, mirror) for x, y in ((left, bottom), (right, top))]
    xs, ys = zip(*corners, strict=True)
    placed_ports = []
    for port in ports:
        x, y = _turned(port.x, port.y, rotation, mirror)
        facing = (180 - port.orientation if mirror else port.orientation) + rotation
        placed_ports.append(PlacedPort(port.name, x + at[0], y + at[1], facing % 360))
    box = (min(xs) + at[0], min(ys) + at[1], max(xs) + at[0], max(ys) + at[1])
    middle = (round((box[0] + box[2]) / 2, 4), round((box[1] + box[3]) / 2, 4))
    return PlacedInstance(
        name=name,
        component=component,
        placement=Placement(x=middle[0], y=middle[1], port="cc", rotation=rotation, mirror=mirror),
        box=box,
        ports=tuple(placed_ports),
    )


def _apart(one: PlacedInstance, other: PlacedInstance, spacing_um: float) -> bool:
    return (
        one.box[2] + spacing_um <= other.box[0]
        or other.box[2] + spacing_um <= one.box[0]
        or one.box[3] + spacing_um <= other.box[1]
        or other.box[3] + spacing_um <= one.box[1]
    )


def _on_step(value: float, limits: Limits) -> float:
    """`value` on the raster the placements lie on."""
    return round(round(value / limits.placement_step_um) * limits.placement_step_um, 6)


def _schematic(
    placed: list[PlacedInstance],
    nets: list[tuple[str, str]],
    settings: dict[str, dict[str, float]] | None = None,
) -> Schematic:
    schematic = Schematic()
    for item in placed:
        instance = Instance(component=item.component, settings=(settings or {}).get(item.name, {}))
        schematic.add_instance(item.name, instance, item.placement)
    for index, (one, other) in enumerate(nets):
        schematic.add_net(Net(p1=one, p2=other, name=f"n{index}"))
    return schematic


def _scatter(rng: random.Random, limits: Limits) -> tuple[list[PlacedInstance], float]:
    """Components at random places that keep the spacing, and the side of their square."""
    chosen = [rng.choice(COMPONENTS) for _ in range(rng.randint(1, limits.max_components))]
    area = 0.0
    longest = 0.0
    for component in chosen:
        left, bottom, right, top = _cell(component, None)[0]
        width, height = right - left + limits.spacing_um, top - bottom + limits.spacing_um
        area += width * height
        longest = max(longest, width, height)
    side = max((area / limits.density) ** 0.5, longest)
    while True:
        placed: list[PlacedInstance] = []
        for _ in range(_TRIES_PER_AREA):
            if len(placed) == len(chosen):
                return placed, side
            candidate = place(
                f"c{len(placed)}",
                chosen[len(placed)],
                (_on_step(rng.uniform(0, side), limits), _on_step(rng.uniform(0, side), limits)),
                rotation=rng.choice(limits.rotations),
                mirror=rng.random() < limits.mirrored_share,
            )
            if all(_apart(candidate, other, limits.spacing_um) for other in placed):
                placed.append(candidate)
        side *= _AREA_GROWTH


def _coupler_column(
    rng: random.Random, limits: Limits, *, left: bool, edge_x: float, height: float
) -> list[PlacedInstance]:
    """Couplers one above the other beside the components, their ports towards them."""
    _, bottom, _, top = _cell(COUPLER, None)[0]
    # a whole number of steps, rounded up: each coupler is put on the raster by itself
    pitch = math.ceil((top - bottom + limits.spacing_um) / limits.placement_step_um)
    pitch *= limits.placement_step_um
    count = rng.randint(1, limits.max_couplers_per_side)
    start = height / 2 - pitch * (count - 1) / 2 + rng.uniform(-pitch / 2, pitch / 2)
    prefix = "l" if left else "r"
    return [
        place(
            f"{prefix}{index}",
            COUPLER,
            (_on_step(edge_x, limits), _on_step(start + pitch * index, limits)),
            mirror=left,
        )
        for index in range(count)
    ]


def _seen_from(one: PlacedPort, other: PlacedPort) -> tuple[float, float]:
    """How far `other` lies ahead of `one` and beside it, in micrometers."""
    ahead_x, ahead_y = _turned(1.0, 0.0, int(one.orientation), False)
    dx, dy = other.x - one.x, other.y - one.y
    return dx * ahead_x + dy * ahead_y, abs(dx * ahead_y - dy * ahead_x)


def joinable(one: PlacedPort, other: PlacedPort, limits: Limits) -> bool:
    """Whether a net between the two ports is one the kind `random` makes.

    Each port has the other at least `ahead_radii` bend radii ahead, the
    room of a bend with a piece of straight. Two ports that face each other
    are in line or at least `beside_radii` bend radii beside each other:
    less is the sideways offset two bends cannot make (the kind `offset`
    and issue 236). The rule looks at the two ports only: what stands
    between them and what the other nets take is the router's to solve.
    """
    ahead_um = limits.ahead_radii * limits.bend_radius_um
    ahead, beside = _seen_from(one, other)
    if ahead < ahead_um or _seen_from(other, one)[0] < ahead_um:
        return False
    facing = abs(one.orientation - other.orientation) == 180
    return not facing or beside < 1e-6 or beside >= limits.beside_radii * limits.bend_radius_um


def _ports_apart(one: PlacedPort, other: PlacedPort, limits: Limits) -> bool:
    """Whether the two ports are `ahead_radii` bend radii apart along an axis."""
    return max(abs(one.x - other.x), abs(one.y - other.y)) >= (
        limits.ahead_radii * limits.bend_radius_um
    )


def _close(one: PlacedPort, other: PlacedPort, limits: Limits) -> bool:
    """Whether two ports of one instance lie closer together than a grid cell."""
    return abs(one.x - other.x) + abs(one.y - other.y) < limits.grid_um


def _nets(
    rng: random.Random, limits: Limits, placed: list[PlacedInstance], *, facing: bool
) -> list[tuple[str, str]]:
    """Up to `max_nets` pairs of ports of two instances, each port used once."""
    free = [(item.name, port) for item in placed for port in item.ports]
    rng.shuffle(free)
    nets: list[tuple[str, str]] = []
    wanted = rng.randint(1, limits.max_nets)
    accepted = joinable if facing else _ports_apart
    while free and len(nets) < wanted:
        owner, port = free.pop()
        partner = next(
            (entry for entry in free if entry[0] != owner and accepted(port, entry[1], limits)),
            None,
        )
        if partner is None:
            continue
        free.remove(partner)
        nets.append((f"{owner},{port.name}", f"{partner[0]},{partner[1].name}"))
        if not limits.close_ports:
            used = (owner, port), partner
            free = [
                entry
                for entry in free
                if not any(entry[0] == name and _close(entry[1], end, limits) for name, end in used)
            ]
    return nets


def _between_couplers(rng: random.Random, limits: Limits, *, facing: bool) -> GeneratedCircuit:
    """Scattered components between two coupler columns, drawn again until a net exists."""
    while True:
        components, height = _scatter(rng, limits)
        left_edge = min(item.box[0] for item in components)
        right_edge = max(item.box[2] for item in components)
        gap = 2 * limits.spacing_um
        placed = [
            *_coupler_column(rng, limits, left=True, edge_x=left_edge - gap, height=height),
            *components,
            *_coupler_column(rng, limits, left=False, edge_x=right_edge + gap, height=height),
        ]
        nets = _nets(rng, limits, placed, facing=facing)
        if nets:
            return GeneratedCircuit(_schematic(placed, nets), limits.chip_room_um)


def _random(rng: random.Random, limits: Limits) -> GeneratedCircuit:
    return _between_couplers(rng, limits, facing=True)


def _tangled(rng: random.Random, limits: Limits) -> GeneratedCircuit:
    return _between_couplers(rng, limits, facing=False)


def _pair(rng: random.Random, limits: Limits) -> GeneratedCircuit:
    """The upper coupler into the upper input, so that the two nets do not cross."""
    distance = _on_step(rng.uniform(10, 40) * limits.bend_radius_um, limits)
    _, bottom, _, top = _cell(COUPLER, None)[0]
    pitch = top - bottom + limits.spacing_um + _on_step(rng.uniform(0, 60), limits)
    middle = _on_step(rng.uniform(-pitch, pitch), limits)
    placed = [
        place("upper", COUPLER, (0.0, middle + pitch / 2), mirror=True),
        place("lower", COUPLER, (0.0, middle - pitch / 2), mirror=True),
        place("mmi", "mmi2x2", (distance + 10.0, 0.0)),
    ]
    nets = [("upper,o1", "mmi,o2"), ("lower,o1", "mmi,o1")]
    return GeneratedCircuit(_schematic(placed, nets), limits.chip_room_um)


def _edge(rng: random.Random, limits: Limits) -> GeneratedCircuit:
    """The chip is the box of the components plus the room, so the room is the
    distance from the port `a,o1`, which lies on that box, to the edge."""
    room = _on_step(rng.uniform(4, 10) * limits.bend_radius_um, limits)
    turned = rng.choice(limits.rotations)
    far = _on_step(rng.uniform(100, 250), limits)
    beside = _on_step(rng.uniform(40, 100) * rng.choice((-1, 1)), limits)
    target_at = _turned(far, beside, turned, False)
    placed = [
        place("a", "mmi1x2", (0.0, 0.0), rotation=turned),
        place("b", "mmi1x2", target_at, rotation=turned),
    ]
    return GeneratedCircuit(_schematic(placed, [("a,o1", "b,o1")]), room)


def _obstacle(rng: random.Random, limits: Limits) -> GeneratedCircuit:
    distance = _on_step(rng.uniform(150, 400), limits)
    length = _on_step(rng.uniform(20, 200), limits)
    x = _on_step(rng.uniform(0.25, 0.75) * distance, limits)
    # the waveguide starts at `y` and runs upwards, across the line at y = 0
    y = _on_step(-rng.uniform(0.1, 0.9) * length, limits)
    placed = [
        place("a", COUPLER, (0.0, 0.0), mirror=True),
        place("b", COUPLER, (distance, 0.0)),
        place("wall", "straight", (x, y), rotation=90, length_um=length),
    ]
    schematic = _schematic(placed, [("a,o1", "b,o1")], {"wall": {"length": length}})
    return GeneratedCircuit(schematic, limits.chip_room_um)


def _offset(rng: random.Random, limits: Limits) -> GeneratedCircuit:
    distance = _on_step(rng.uniform(5, 40) * limits.bend_radius_um, limits)
    offset = _on_step(rng.uniform(0, 3) * limits.bend_radius_um, limits)
    placed = [
        place("a", COUPLER, (0.0, 0.0), mirror=True),
        place("b", COUPLER, (distance, offset)),
    ]
    return GeneratedCircuit(_schematic(placed, [("a,o1", "b,o1")]), limits.chip_room_um)


KINDS: dict[str, Callable[[random.Random, Limits], GeneratedCircuit]] = {
    "random": _random,
    "tangled": _tangled,
    "pair": _pair,
    "edge": _edge,
    "obstacle": _obstacle,
    "offset": _offset,
}


def generated_circuit(kind: str, seed: int, limits: Limits | None = None) -> GeneratedCircuit:
    """The circuit of `kind` and `seed` within `limits`; the same three give the same circuit.

    The sizes of the components come from the installed PDK, so a gdsfactory
    that draws one differently moves the placements. Activates the generic PDK.

    Raises:
        ValueError: `kind` is none of `KINDS`.
    """
    if kind not in KINDS:
        raise ValueError(f"no kind of generated circuit is named {kind!r}: {', '.join(KINDS)}")
    get_generic_pdk().activate()
    # `random` hashes a string seed itself (SHA-512), so PYTHONHASHSEED does not move the circuit
    return KINDS[kind](random.Random(f"{kind}-{seed}"), limits or Limits())


def run_flags(circuit: GeneratedCircuit, limits: Limits) -> list[str]:
    """The flags of `python -m photonic_router route` the circuit is meant to be routed with."""
    return [
        f"--grid-size-um={limits.grid_um:g}",
        f"--bend-radius-um={limits.bend_radius_um:g}",
        f"--chip-add-x-um={circuit.chip_room_um:g}",
        f"--chip-add-y-um={circuit.chip_room_um:g}",
    ]
