"""Builder of the circuits after ELITE's cases (design note 0010, section 4; decision 0016).

`benchmarks/data/elite/` holds seven cases of ELITE
(<https://github.com/O-EDA/ELITE>, commit `85183b6`) as that repository
has them, under its licence (BSD 3-Clause, `benchmarks/data/elite/LICENSE`):
per case the `path.yml` that states it and the `final_paths.txt` ELITE
committed as its result. This module reads a `path.yml` and builds the
circuit a benchmark module `elite_<case>.py` hands to the router. No line
of ELITE's code is here, and `path.yml` is no input format of the router
(decision 0009).

The circuits are cases *after* ELITE, not ELITE's cases. Taken over: the
pins with their directions, the box, the obstacles, the bend radius, the
width, the one matching group, and the delays of ODL6. Not taken over:
ELITE's absolute target length (here the target is the latest arrival,
as for every circuit), its grid (the router has its own) and its length
measure, which counts a corner as sharp. So a length of this router on a
case is not comparable with a length ELITE reports; section 4.3 of the
note says what is.

How a case becomes a circuit (section 4.1 of the note):

- A pin is an instance of the cell `elite_pin`, a stub as wide as the
  waveguide with one optical port on its face, at the pin's grid point
  times the pitch. The port looks the way the wire leaves the pin, at a
  source and at a target: ELITE's directions 0, 1, 2, 3 are 90, 0, 270
  and 180 degrees. A source is an `input`, a target an `output`.
- The routable box is ELITE's `bbox` times the pitch, grown by half a
  pitch, because ELITE's own paths run on the lines of the box. The
  router takes the box of the geometry it reads, so two corner markers
  span it (`CORNER_MARKER_UM`).
- An obstacle, in ELITE an inclusive range of blocked grid points, is a
  rectangle on the waveguide layer: the points grown by half a pitch less
  the clearance and half the width, so that a centre line is refused
  exactly within half a pitch of a blocked point. Where the range holds a
  pin, the rectangle begins at the pin's face and is drawn as a shape of
  that pin's instance: the pin sits on the edge of the blocked body, so
  the body is the pin's own and no foreign shape in front of its port
  (the router keeps its clearance to foreign shapes also at a port, and
  would refuse a port with a foreign shape at its face).
- All nets are one group: the modules route with path-length matching of
  the outputs, and no combiner is placed.
- `metric.external_length_grid` (ODL6) becomes the internal delay of the
  source pins.

Not read: `target_length`, `metric.exclude_terminal_access_grid`, `loss`,
`lut`, `astar`, `detour`, `general`, `final`, `note`.
"""

from __future__ import annotations

import ast
import itertools
import math
from dataclasses import dataclass
from pathlib import Path

import yaml
from gdsfactory.component import Component
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic

DATA = Path(__file__).with_name("data") / "elite"

#: ELITE's name of each case, by the name of its benchmark module
CASES = {
    "elite_opa4": "OPA4",
    "elite_opa9": "OPA9",
    "elite_opa16": "OPA16",
    "elite_odl6": "ODL6",
    "elite_bba8a": "BBA8A",
    "elite_bba8b": "BBA8B",
    "elite_bba14": "BBA14",
}

WAVEGUIDE_LAYER = (1, 0)
#: the clearance the cases route with (`waveguide-clearance-um` of their
#: `.toml`; a default of design note 0010, section 9). An obstacle is
#: sized with it, so a case routed with another clearance no longer
#: refuses a centre line exactly within half a pitch of a blocked point.
CLEARANCE_UM = 3.0
#: length of the stub of a pin, behind its face. Half a pitch of the
#: cases: the stub of a pin on a line of ELITE's box ends on the routable
#: box, and no grid point but the pin's own is within the clearance of it.
PIN_STUB_UM = 5.0
#: side of the square that marks a corner of the routable box. It lies
#: on the waveguide layer because the router takes its box from the
#: obstacle layers and the ports; at this size it keeps a centre line
#: 3.75 um from the corner, off every line of ELITE's box.
CORNER_MARKER_UM = 0.5

#: degrees of the port of a pin by ELITE's direction: the way the wire leaves the pin
_ORIENTATION_OF_DIRECTION = {0: 90.0, 1: 0.0, 2: 270.0, 3: 180.0}
#: unit step of a direction, in grid points
_STEP_OF_DIRECTION = {0: (0, 1), 1: (1, 0), 2: (0, -1), 3: (-1, 0)}

GridPoint = tuple[int, int]
#: a corner of a committed path, in grid units; half a grid off in places
PathPoint = tuple[float, float]


@dataclass(frozen=True)
class ElitePin:
    """One end of a net: its grid point and ELITE's direction (0 to 3) of the wire there."""

    point: GridPoint
    direction: int


@dataclass(frozen=True)
class EliteCase:
    """What this builder reads of one `path.yml`; grid values as the file has them."""

    name: str
    pitch_um: float
    width_um: float
    bend_radius_um: float
    #: (xmin, xmax, ymin, ymax) in grid points, the order of the file
    bbox: tuple[int, int, int, int]
    #: per net its source and its target, in the order of the file
    nets: tuple[tuple[ElitePin, ElitePin], ...]
    #: per obstacle (xmin, xmax, ymin, ymax) in grid points, both ends blocked
    obstacles: tuple[tuple[int, int, int, int], ...]
    #: delay before the source of a net in grid units, per net in the
    #: order of the file; zeros when the file gives none
    external_length_grid: tuple[int, ...]

    @property
    def routable_box_um(self) -> tuple[float, float, float, float]:
        """The box routes may use, (xmin, ymin, xmax, ymax) in um: the bbox grown by half a pitch."""
        xmin, xmax, ymin, ymax = self.bbox
        half = self.pitch_um / 2
        return (
            xmin * self.pitch_um - half,
            ymin * self.pitch_um - half,
            xmax * self.pitch_um + half,
            ymax * self.pitch_um + half,
        )

    @property
    def node_types(self) -> dict[str, str]:
        """`NODE_TYPES` of the circuit: every source an input, every target an output."""
        types: dict[str, str] = {}
        for index in range(len(self.nets)):
            types[source_name(index)] = "input"
            types[target_name(index)] = "output"
        return types

    @property
    def internal_delays_um(self) -> dict[str, float]:
        """`INTERNAL_DELAYS_UM` of the circuit: the external length of a source, 0 for a target."""
        delays: dict[str, float] = {}
        for index, grid in enumerate(self.external_length_grid):
            delays[source_name(index)] = grid * self.pitch_um
            delays[target_name(index)] = 0.0
        return delays


def source_name(index: int) -> str:
    """Instance name of the source pin of net `index` (the order of the file)."""
    return f"src_{index}"


def target_name(index: int) -> str:
    """Instance name of the target pin of net `index` (the order of the file)."""
    return f"tgt_{index}"


def case_directory(case: str) -> Path:
    """The directory of the vendored files of ELITE's case `case` (`OPA4`, ...)."""
    return DATA / case


def _external_lengths(data: dict, sources: list[GridPoint], path: Path) -> tuple[int, ...]:
    """`metric.external_length_grid` per net of the file; zeros without the key.

    ELITE lists the values in the order of its `metrics.csv`, which is
    not the order of the endpoints in the file: there the nets are sorted
    by the place of the source, lowest first (ODL6, the one case with the
    key: 10, 8, 8, 4, 4, 0 for the sources at y = 0, 2, ..., 10).
    """
    lengths = (data.get("metric") or {}).get("external_length_grid")
    if lengths is None:
        return tuple(0 for _ in sources)
    if len(lengths) != len(sources):
        raise ValueError(
            f"{path}: metric.external_length_grid has {len(lengths)} value(s) "
            f"for {len(sources)} net(s)"
        )
    lowest_first = sorted(
        range(len(sources)), key=lambda index: (sources[index][1], sources[index][0])
    )
    of_net = dict(zip(lowest_first, lengths, strict=True))
    return tuple(int(of_net[index]) for index in range(len(sources)))


def read_case(case: str) -> EliteCase:
    """Read `benchmarks/data/elite/<case>/path.yml`.

    Raises:
        FileNotFoundError: the file is not there.
        ValueError: the file states something this builder has no circuit
            for: more than one matching group, a net outside the matching
            group (`general_groups`), a direction that is not 0 to 3, or a
            value per net that does not count as many as the nets.
    """
    path = case_directory(case) / "path.yml"
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    groups = data["matching_groups"]
    if len(groups) != 1 or data.get("general_groups"):
        raise ValueError(
            f"{path}: a case is one matching group that holds every net; the file has "
            f"{len(groups)} matching group(s) and {len(data.get('general_groups') or [])} "
            "general group(s)"
        )
    nets = []
    for endpoint in groups[0]["endpoints"]:
        for key in ("source_direction", "target_direction"):
            if endpoint[key] not in _ORIENTATION_OF_DIRECTION:
                raise ValueError(
                    f"{path}: {key} {endpoint[key]!r} of the net from {endpoint['source']} "
                    "is not one of 0, 1, 2, 3"
                )
        nets.append(
            (
                ElitePin(
                    (int(endpoint["source"][0]), int(endpoint["source"][1])),
                    endpoint["source_direction"],
                ),
                ElitePin(
                    (int(endpoint["target"][0]), int(endpoint["target"][1])),
                    endpoint["target_direction"],
                ),
            )
        )
    xmin, xmax, ymin, ymax = (int(value) for value in data["bbox"])
    return EliteCase(
        name=str(data["case"]),
        pitch_um=float(data["pitch_um"]),
        width_um=float(data["waveguide_width_um"]),
        bend_radius_um=float(data["loss"]["min_bend_radius_um"]),
        bbox=(xmin, xmax, ymin, ymax),
        nets=tuple(nets),
        obstacles=tuple(
            (int(x0), int(x1), int(y0), int(y1)) for x0, x1, y0, y1 in data.get("obstacles") or []
        ),
        external_length_grid=_external_lengths(data, [source.point for source, _ in nets], path),
    )


def read_final_paths(case: str) -> tuple[tuple[PathPoint, ...], ...]:
    """The paths ELITE committed for `case`: per net of `path.yml`, in its order, the corner points.

    `final_paths.txt` is one Python literal: a list of groups, each a list
    of paths, each a list of points in grid units, from the source of a
    net to its target. A point may lie half a grid off (BBA8B). The file
    has its paths in an order of its own; a path belongs to the net whose
    two pins it joins.

    Raises:
        ValueError: the file does not hold exactly one group, or its
            paths are not one per net of `path.yml`.
    """
    path = case_directory(case) / "final_paths.txt"
    groups = ast.literal_eval(path.read_text(encoding="utf-8"))
    if len(groups) != 1:
        raise ValueError(f"{path}: expected the paths of one group, the file has {len(groups)}")
    by_ends = {
        (
            (float(points[0][0]), float(points[0][1])),
            (float(points[-1][0]), float(points[-1][1])),
        ): tuple((float(x), float(y)) for x, y in points)
        for points in groups[0]
    }
    nets = read_case(case).nets
    ends = [
        (
            (float(source.point[0]), float(source.point[1])),
            (float(target.point[0]), float(target.point[1])),
        )
        for source, target in nets
    ]
    if len(groups[0]) != len(nets) or set(by_ends) != set(ends):
        raise ValueError(
            f"{path}: its {len(groups[0])} path(s) are not one per net of path.yml "
            f"({len(nets)} net(s)), each from the source of a net to its target"
        )
    return tuple(by_ends[end] for end in ends)


def _pin_cell(width_um: float) -> str:
    """Register the cell of a pin with the generic PDK and return its name.

    The stub lies behind the face: the port is at the origin and looks
    along +x, the stub runs from `-PIN_STUB_UM` to 0.
    """
    pdk = get_generic_pdk()
    pdk.activate()
    name = "elite_pin"
    if name not in pdk.cells:
        cell = Component(name=name)
        cell.add_polygon(
            [
                (-PIN_STUB_UM, -width_um / 2),
                (0.0, -width_um / 2),
                (0.0, width_um / 2),
                (-PIN_STUB_UM, width_um / 2),
            ],
            layer=WAVEGUIDE_LAYER,
        )
        cell.add_port(
            name="o1", center=(0.0, 0.0), width=width_um, orientation=0.0, layer=WAVEGUIDE_LAYER
        )
        pdk.register_cells(**{name: (lambda made=cell: made)})
    return name


def _pin_cell_with_body(width_um: float, body: tuple[float, float, float, float]) -> str:
    """Register the cell of a pin that sits on a blocked body and return its name.

    `body` is the rectangle of the body in the frame of the pin (port at
    the origin, looking along +x), (xmin, ymin, xmax, ymax) in um.
    """
    pdk = get_generic_pdk()
    pdk.activate()
    # `+ 0.0` turns a negative zero, which a turn of the frame leaves, into zero
    xmin, ymin, xmax, ymax = (round(value, 6) + 0.0 for value in body)
    name = f"elite_pin_{width_um:g}_on_body_{xmin}_{ymin}_{xmax}_{ymax}".replace("-", "m").replace(
        ".", "p"
    )
    if name not in pdk.cells:
        cell = Component(name=name)
        cell.add_polygon(
            [
                (-PIN_STUB_UM, -width_um / 2),
                (0.0, -width_um / 2),
                (0.0, width_um / 2),
                (-PIN_STUB_UM, width_um / 2),
            ],
            layer=WAVEGUIDE_LAYER,
        )
        cell.add_polygon(
            [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)], layer=WAVEGUIDE_LAYER
        )
        cell.add_port(
            name="o1", center=(0.0, 0.0), width=width_um, orientation=0.0, layer=WAVEGUIDE_LAYER
        )
        pdk.register_cells(**{name: (lambda made=cell: made)})
    return name


def _in_the_frame_of_a_pin(
    box: tuple[float, float, float, float], pin_um: tuple[float, float], orientation: float
) -> tuple[float, float, float, float]:
    """The rectangle `box` of the circuit in the frame of a pin at `pin_um` that looks along `orientation`."""
    turn = math.radians(-orientation)
    cos, sin = round(math.cos(turn)), round(math.sin(turn))
    corners = [
        (
            (x - pin_um[0]) * cos - (y - pin_um[1]) * sin,
            (x - pin_um[0]) * sin + (y - pin_um[1]) * cos,
        )
        for x, y in ((box[0], box[1]), (box[2], box[3]))
    ]
    xs, ys = [x for x, _ in corners], [y for _, y in corners]
    return (min(xs), min(ys), max(xs), max(ys))


def pin_of_obstacle(case: EliteCase) -> dict[int, tuple[int, int]]:
    """For each obstacle of `case` that holds a pin: (net, end) of that pin, end 0 the source.

    An obstacle that holds a pin becomes a shape of the pin's instance, so
    the two have to pair off: one pin in an obstacle, and one obstacle
    around a pin. No vendored case has it otherwise.

    Raises:
        ValueError: an obstacle holds two pins, or a pin lies in two obstacles.
    """
    found: dict[int, tuple[int, int]] = {}
    obstacles_of_pin: dict[tuple[int, int], list[int]] = {}
    for obstacle, (x0, x1, y0, y1) in enumerate(case.obstacles):
        held = [
            (net, end)
            for net, pins in enumerate(case.nets)
            for end, pin in enumerate(pins)
            if x0 <= pin.point[0] <= x1 and y0 <= pin.point[1] <= y1
        ]
        if len(held) > 1:
            raise ValueError(
                f"ELITE case {case.name}: obstacle {obstacle} holds {len(held)} pins "
                f"({', '.join(_pin_name(net, end) for net, end in held)}); an obstacle that "
                "holds a pin becomes a shape of that pin's instance, so it can hold one only"
            )
        for pin_key in held:
            found[obstacle] = pin_key
            obstacles_of_pin.setdefault(pin_key, []).append(obstacle)
    for (net, end), obstacles in obstacles_of_pin.items():
        if len(obstacles) > 1:
            raise ValueError(
                f"ELITE case {case.name}: pin {_pin_name(net, end)} lies in "
                f"{len(obstacles)} obstacles ({', '.join(str(index) for index in obstacles)}); "
                "the cell of a pin holds one body"
            )
    return found


def _pin_name(net: int, end: int) -> str:
    return source_name(net) if end == 0 else target_name(net)


def _rectangle(width_um: float, height_um: float) -> Instance:
    """A rectangle of the generic PDK on the waveguide layer, without ports, centred on its origin."""
    return Instance(
        component="rectangle",
        settings={
            "size": (width_um, height_um),
            "layer": WAVEGUIDE_LAYER,
            "centered": True,
            "port_type": None,
        },
    )


def obstacle_boxes_um(case: EliteCase) -> list[tuple[float, float, float, float]]:
    """The rectangle of each obstacle of `case`, (xmin, ymin, xmax, ymax) in um.

    The blocked points grown by half a pitch less the clearance and half
    the width. A pin among the blocked points cuts the rectangle at its
    face, on the side the pin looks to: the wire leaves it there.
    """
    grow = case.pitch_um / 2 - CLEARANCE_UM - case.width_um / 2
    pins = [pin for net in case.nets for pin in net]
    boxes = []
    for x0, x1, y0, y1 in case.obstacles:
        box = [
            x0 * case.pitch_um - grow,
            y0 * case.pitch_um - grow,
            x1 * case.pitch_um + grow,
            y1 * case.pitch_um + grow,
        ]
        for pin in pins:
            x, y = pin.point
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                continue
            step_x, step_y = _STEP_OF_DIRECTION[pin.direction]
            if step_x < 0:
                box[0] = max(box[0], x * case.pitch_um)
            elif step_x > 0:
                box[2] = min(box[2], x * case.pitch_um)
            elif step_y < 0:
                box[1] = max(box[1], y * case.pitch_um)
            else:
                box[3] = min(box[3], y * case.pitch_um)
        boxes.append((box[0], box[1], box[2], box[3]))
    return boxes


def build_schematic_after_elite(case: EliteCase) -> Schematic:
    """Build the unrouted circuit of `case`.

    Instances: `src_<n>` and `tgt_<n>` for the two pins of net `n` (the
    order of the file), `obstacle_<n>` for each obstacle that holds no
    pin, and the two corner markers `corner_low` and `corner_high`. An
    obstacle that holds a pin is a shape of that pin's instance. Net
    `net_<n>` runs from `src_<n>,o1` to `tgt_<n>,o1`.
    """
    pin = Instance(component=_pin_cell(case.width_um))
    boxes = obstacle_boxes_um(case)
    body_of_pin = {pin_key: boxes[obstacle] for obstacle, pin_key in pin_of_obstacle(case).items()}
    schematic = Schematic()
    for index, (source, target) in enumerate(case.nets):
        for position, (name, end) in enumerate(
            ((source_name(index), source), (target_name(index), target))
        ):
            body = body_of_pin.get((index, position))
            schematic.add_instance(
                name,
                pin
                if body is None
                else Instance(
                    component=_pin_cell_with_body(
                        case.width_um,
                        _in_the_frame_of_a_pin(
                            body,
                            (end.point[0] * case.pitch_um, end.point[1] * case.pitch_um),
                            _ORIENTATION_OF_DIRECTION[end.direction],
                        ),
                    )
                ),
                Placement(
                    x=end.point[0] * case.pitch_um,
                    y=end.point[1] * case.pitch_um,
                    rotation=_ORIENTATION_OF_DIRECTION[end.direction],
                ),
            )
    with_a_pin = pin_of_obstacle(case)
    for index, (xmin, ymin, xmax, ymax) in enumerate(boxes):
        if index in with_a_pin:
            continue
        schematic.add_instance(
            f"obstacle_{index}",
            _rectangle(xmax - xmin, ymax - ymin),
            Placement(x=(xmin + xmax) / 2, y=(ymin + ymax) / 2),
        )
    xmin, ymin, xmax, ymax = case.routable_box_um
    half = CORNER_MARKER_UM / 2
    marker = _rectangle(CORNER_MARKER_UM, CORNER_MARKER_UM)
    schematic.add_instance("corner_low", marker, Placement(x=xmin + half, y=ymin + half))
    schematic.add_instance("corner_high", marker, Placement(x=xmax - half, y=ymax - half))
    for index in range(len(case.nets)):
        schematic.add_net(
            Net(p1=f"{source_name(index)},o1", p2=f"{target_name(index)},o1", name=f"net_{index}")
        )
    return schematic


def reference_lengths_um(case: str, arc_radius_um: float) -> list[float]:
    """Length of each committed path of `case` drawn with a quarter arc of `arc_radius_um` at every corner.

    The reference line of design note 0010, section 4.3: a path of
    axis-parallel stretches on the grid, each 90 degree corner shortened
    by `(2 - pi/2) R` against the sharp corner ELITE counts. The lengths
    are of the geometry only (no external length). `arc_radius_um` 0
    gives ELITE's own sharp-corner lengths.
    """
    import math

    pitch_um = read_case(case).pitch_um
    lengths = []
    for points in read_final_paths(case):
        sharp = sum(
            abs(x1 - x0) + abs(y1 - y0) for (x0, y0), (x1, y1) in itertools.pairwise(points)
        )
        lengths.append(sharp * pitch_um - corners(points) * (2 - math.pi / 2) * arc_radius_um)
    return lengths


def corners(points: tuple[PathPoint, ...]) -> int:
    """Number of 90 degree corners of a committed path (a point where the direction changes)."""
    count = 0
    for before, at, after in zip(points, points[1:], points[2:], strict=False):
        into = (at[0] - before[0], at[1] - before[1])
        out = (after[0] - at[0], after[1] - at[1])
        if into[0] * out[1] - into[1] * out[0] != 0:
            count += 1
    return count
