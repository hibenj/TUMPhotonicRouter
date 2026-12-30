"""Placing by hand on the page: what the moves of a user are as a placement file.

The page moves instances of the loaded circuit and sends, for each one
it moved, how far (`dx`, `dy` in micrometres from where the loaded
circuit has it). Here that becomes the placement file the reader takes
(`circuits/placement_file.py`, decision 0026): the circuit the loaded
one is, and a place for every instance that stands elsewhere than that
circuit puts it.

- The loaded circuit is never written. A placement names it; when the
  loaded circuit is itself a placement file, the new file names the
  circuit that one names and holds its places too, so no placement file
  names another.
- The file goes where the user says: a name of letters, digits and `_`
  is `<directory>/<name>.toml`, with `directory` the one the page offers
  circuits from (where the server was started); a path ending in `.toml`
  is that path, from `directory` when it is not absolute. Nothing is
  written beside the circuit unless the user names that place, so a
  circuit in a directory that cannot be written (an installed package)
  is placed like any other.
- A file that is there is written over only when the caller says so,
  and only when it is a placement file (`write_placement_file`).
- A component the user turned or mirrored comes as a `Turn`: where the
  page draws it now, in the terms of the layout the page was sent. The
  place written for it is the placement of the schematic that puts it
  there, by the rule the reader of a GDS has
  (`placement_of_transformation`); nothing here knows that rule.

Needs nothing beyond the router's own dependencies.
"""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path

import klayout.db as kdb
from gdsfactory.schematic import Placement

from photonic_router.circuit_error import CircuitContentError, CircuitError
from photonic_router.circuits import CircuitSource, find_circuit, is_gds_circuit
from photonic_router.circuits.gds_source import placement_of_transformation
from photonic_router.circuits.placement_file import (
    ENDING,
    Place,
    PlacementFile,
    is_a_finite_number,
    is_placement_file,
    write_placement_file,
)
from photonic_router.records.layout_from_schematic import what_is_not_read
from photonic_router.ui.rules import NAME

#: what is added to the name of a circuit for the name the page proposes
_PROPOSED = "_by_hand"
#: a name that ends in a number the page counts on from
_NUMBERED = re.compile(r"(.*)_(\d+)")
#: why a GDS whose top cell draws shapes of its own is not changed on the page
OWN_SHAPES = (
    "The top cell of this GDS draws shapes of its own (a frame, a label), which a circuit "
    "that is saved whole does not keep yet: it is not changed here (issue 42)."
)
#: why the places of a GDS are no placement file
_NO_PLACEMENT_OF_A_GDS = (
    "a circuit given as a GDS is saved whole, under a name of its own, and not as a "
    "placement file (issue 42)"
)
#: digits after the point of a micrometre that are written: a thousandth of a nanometre,
#: which takes the noise out of a sum of two numbers and moves no place
_DIGITS = 6


class PlacementThereError(RuntimeError):
    """The file a placement was to be saved as is there, and writing over it was not asked for."""


@dataclass(frozen=True)
class Turn:
    """A component the user turned or mirrored: where the page draws it now.

    In the terms of the layout, as the page was sent them
    (`circuit_data`): mirrored at the x axis of its cell, then turned,
    then moved.
    """

    #: where the origin of the cell is, in micrometres
    x: float
    y: float
    #: degrees, counter-clockwise
    angle: float
    mirror: bool
    #: the left edge of the box of its cell, in micrometres
    cell_left: float


@dataclass(frozen=True)
class Placing:
    """What the page is told about placing the loaded circuit by hand."""

    #: the name the page proposes for the file: the loaded placement file's
    #: own, or the circuit's with `_by_hand`
    save_as: str
    #: why the instances of this circuit cannot be moved; "" when they can
    refused: str
    #: instance name to why that one cannot be turned or mirrored by hand (`why_not_turned`)
    not_turned: Mapping[str, str] = field(default_factory=dict)
    #: whether every save of this circuit writes it whole (`changes.py`): a circuit given as
    #: a GDS, which no placement file names. False: its places alone are a placement file.
    whole: bool = False


def why_not_turned(instance: str, placement: Placement) -> str:
    """Why `instance`, placed by `placement`, cannot be turned or mirrored by hand; "" when it can.

    A placement the circuit gives for a point of the instance's box
    (`port="ce"`) is not turned: the place written for the turn would
    be one for the origin of the cell. The other ways a schematic has to
    hold an instance (an edge, a shift, a port of another instance) are
    in no circuit that is read (`records.layout_from_schematic.what_is_not_read`).
    """
    if placement.port is None:
        return ""
    return (
        f"the place of '{instance}' is given for a point of its box "
        f"(port={str(placement.port)!r}) and cannot be turned or mirrored by hand"
    )


def placing_of(
    source: str,
    placements: Mapping[str, Placement] | None = None,
    *,
    own_shapes: bool = False,
) -> Placing:
    """What placing the circuit `source` by hand needs to know; reads the defaults, builds nothing.

    `placements` are those of the schematic of the circuit when it has
    been built: the instances among them that cannot be turned or
    mirrored by hand are then named with the reason, which is the one a
    save would be refused with. `own_shapes` says that the circuit was
    read from a GDS whose top cell draws shapes of its own.

    A circuit given as a GDS is changed like any other and saved whole,
    under a name of its own (design note 0014, slice 4): the file it was
    read from is not written. One whose top cell draws shapes of its
    own is not changed: the writer does not write those shapes yet.
    """
    found = find_circuit(source)
    of_a_gds = is_gds_circuit(found.file)
    if of_a_gds and own_shapes:
        return Placing(save_as="", refused=OWN_SHAPES, whole=True)
    if of_a_gds:
        save_as = _the_next(found.name)
    elif found.placed is not None:
        save_as = found.name
    else:
        save_as = found.name.rsplit(".", 1)[-1] + _PROPOSED
    not_turned = {
        instance: reason
        for instance, placement in (placements or {}).items()
        if (reason := why_not_turned(instance, placement))
    }
    return Placing(save_as=save_as, refused="", not_turned=not_turned, whole=of_a_gds)


def _the_next(name: str) -> str:
    """The name the page proposes for a circuit saved from the GDS `name`: `chip` gives
    `chip_2`, and `chip_2` gives `chip_3`. Whether it is free the save says."""
    numbered = _NUMBERED.fullmatch(name)
    if numbered is None:
        return f"{name}_2"
    return f"{numbered.group(1)}_{int(numbered.group(2)) + 1}"


def file_named(name: str, directory: Path) -> Path:
    """The file the user means by `name`.

    Raises:
        CircuitError: `name` is neither a name of letters, digits and `_`
            nor a path ending in `.toml` that a file can have.
    """
    # a name the user gives in place of a path: `<directory>/<name>.toml`
    if NAME.fullmatch(name):
        return (directory / f"{name}{ENDING}").resolve()
    if is_placement_file(name) and "\0" not in name:
        try:
            return (directory / Path(name).expanduser()).resolve()
        except (OSError, RuntimeError) as error:  # a path too long, a home that is not known
            raise CircuitError(f"'{name}' names no file: {error}") from error
    raise CircuitError(
        f"'{name}' names no placement file: give a name of letters, digits and '_', which "
        f"is saved as <name>{ENDING} in {directory}, or a path ending in {ENDING}"
    )


def placement_of_moves(
    source: str,
    moves: Mapping[str, tuple[float, float]],
    target: Path,
    turns: Mapping[str, Turn] | None = None,
) -> PlacementFile:
    """The placement file for the circuit `source` with `moves` applied, to be written as `target`.

    `moves` is instance name to how far it was moved (`dx`, `dy` in
    micrometres) from where the circuit `source` has it. `turns` is
    instance name to where the page draws an instance that was turned
    or mirrored; such an instance is placed by its turn, and what
    `moves` says of it is not read.

    Raises:
        CircuitError: `source` cannot be read or is a GDS; `moves` or
            `turns` names an instance the circuit does not have, or one
            whose placement says what is not read (`what_is_not_read`);
            `turns` names one whose placement is given for a point of
            its box.
    """
    found = find_circuit(source)
    if is_gds_circuit(found.file):
        raise CircuitError(_NO_PLACEMENT_OF_A_GDS)
    places = places_of(found, found.read().schematic.placements, moves, turns)
    return PlacementFile(circuit=_named_from(target.parent, found.placed or found), places=places)


def places_of(
    found: CircuitSource,
    placements: Mapping[str, Placement],
    moves: Mapping[str, tuple[float, float]],
    turns: Mapping[str, Turn] | None = None,
) -> dict[str, Place]:
    """The places of the circuit `found`, whose schematic has `placements`, with `moves` and
    `turns` applied: those of a loaded placement file and one for every instance that was
    moved, turned or mirrored.

    Raises:
        CircuitError: as `placement_of_moves` says of `moves` and `turns`.
    """
    places = dict(found.places)
    turns = turns or {}
    for instance in (*moves, *(name for name in turns if name not in moves)):
        if instance not in placements:
            raise CircuitError(f"the circuit has no instance '{instance}'")
        placement = placements[instance]
        if not_read := what_is_not_read(instance, placement):
            raise CircuitContentError(not_read)
        if instance in turns:
            places[instance] = _turned(instance, placement, turns[instance])
            continue
        dx, dy = moves[instance]
        x, y = placement.x, placement.y
        assert is_a_finite_number(x) and is_a_finite_number(y), "what is read is numbers"
        if dx != 0 or dy != 0:
            # what a loaded placement file says of the turn and the mirror stays said
            said = places.get(instance, Place(x, y))
            places[instance] = said._replace(x=round(x + dx, _DIGITS), y=round(y + dy, _DIGITS))
    return places


def save_moves(
    source: str,
    moves: Mapping[str, tuple[float, float]],
    target: Path,
    *,
    replace: bool,
    turns: Mapping[str, Turn] | None = None,
) -> None:
    """Write the circuit `source` with `moves` and `turns` applied as the placement file `target`.

    Raises:
        CircuitError: as `placement_of_moves` and `write_placement_file` say.
        PlacementThereError: `target` is there and `replace` is false.
    """
    placement = placement_of_moves(source, moves, target, turns)
    if target.exists() and not replace:
        raise PlacementThereError(
            f"{target} is there already. Saving again under this name writes over it."
        )
    write_placement_file(target, placement)


def _turned(instance: str, placement: Placement, turn: Turn) -> Place:
    """The place that puts `instance` where `turn` says the page draws it."""
    if reason := why_not_turned(instance, placement):
        raise CircuitError(reason)
    return place_where_drawn(turn)


def place_where_drawn(turn: Turn) -> Place:
    """The place of a schematic that puts a component where `turn` says the page draws it, by
    the rule the reader of a GDS has (`placement_of_transformation`)."""
    to = placement_of_transformation(
        kdb.DCplxTrans(1.0, turn.angle, turn.mirror, turn.x, turn.y), turn.cell_left
    )
    assert is_a_finite_number(to.x) and is_a_finite_number(to.y), "a place of numbers"
    return Place(
        round(to.x, _DIGITS),
        round(to.y, _DIGITS),
        round(float(to.rotation), _DIGITS) % 360.0,
        bool(to.mirror),
    )


def _named_from(directory: Path, circuit: CircuitSource) -> str:
    """How a placement file in `directory` names `circuit`: its name, or the path of its file,
    from `directory` when the file lies in it or below."""
    if circuit.file is None:
        return circuit.name
    try:
        return circuit.file.relative_to(directory.resolve()).as_posix()
    except ValueError:
        return str(circuit.file)
