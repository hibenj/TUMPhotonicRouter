"""A placement file: a circuit with instances at other places (decision 0026).

A circuit placed by hand is saved as the circuit it was loaded from and
the places that were changed, and nothing of the circuit itself:

    circuit = "benes_4x4_flat"

    [place.sw_s0_0__mmi_in]
    x = 120.0
    y = -35.0

`circuit` names the circuit as the command line does: a name under
`benchmarks/`, or the path of a Python file; a path that is not absolute
starts at the directory of the placement file. `x` and `y` are the `x`
and `y` of the instance's placement in the schematic, in micrometres,
as the circuit's own `build_schematic()` sets them. A place may also
turn and mirror the instance:

    [place.sw_s0_0__mmi_in]
    x = 120.0
    y = -35.0
    rotation = 90.0
    mirror = true

`rotation` (degrees, counter-clockwise) and `mirror` (true or false)
are those of the same placement in the schematic and mean what they
mean there. A place that does not say one of them leaves it as the
circuit has it, and an instance the file does not name stays where the
circuit puts it.

This module owns the form: `read_placement_file` reads it with its
refusals, `write_placement_file` writes it, and `apply_places` puts the
places into a schematic. The reader of circuits (`reader.py`) takes such
a file as a source; the local page writes one through the function here,
so the two cannot drift apart.
"""

from __future__ import annotations

import difflib
import math
import os
import re
import secrets
import stat
from collections.abc import Collection, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import NamedTuple, TypeGuard

import tomllib
from gdsfactory.schematic import Schematic

from photonic_router.circuit_error import CircuitError

#: the ending of a placement file
ENDING = ".toml"
#: the key that names the circuit, and the table of the places
CIRCUIT = "circuit"
PLACE = "place"
_KEYS = ("x", "y")
#: what a place may say besides: the turn and the mirror of the placement in the schematic
ROTATION = "rotation"
MIRROR = "mirror"
#: a whole number of more digits is said by its length, not written out
_DIGITS_SHOWN = 40

#: the name of a placement file without its ending: the name of a circuit in a run
_FILE_NAME = re.compile(r"[A-Za-z0-9_]+")
#: a key TOML takes without quotes
_BARE_KEY = re.compile(r"[A-Za-z0-9_-]+")


class Place(NamedTuple):
    """Where a placement file puts one instance: the entries of its placement in the schematic."""

    #: micrometres
    x: float
    y: float
    #: degrees, counter-clockwise; None: as the circuit has it
    rotation: float | None = None
    #: None: as the circuit has it
    mirror: bool | None = None


@dataclass(frozen=True)
class PlacementFile:
    """What a placement file says."""

    #: the circuit the places belong to, as the file names it
    circuit: str
    #: instance name to its place, in file order; a pair (x, y) given here is taken as a `Place`
    places: Mapping[str, Place] = field(default_factory=dict)

    def __post_init__(self) -> None:
        places = {instance: Place(*place) for instance, place in self.places.items()}
        object.__setattr__(self, "places", places)


def is_placement_file(file: Path | str | None) -> bool:
    """Whether a circuit given as `file` is given as a placement file: by the ending."""
    return file is not None and Path(file).suffix == ENDING


def read_placement_file(path: Path) -> PlacementFile:
    """Read the placement file `path`.

    Raises:
        CircuitError: the file cannot be read or is not valid TOML; it
            holds no `circuit`, or one that is no text; it holds a key
            that is not known; `place` or one of its entries is no
            table; a place lacks `x` or `y`, holds a key that is not
            known, an `x`, `y` or `rotation` that is no finite number,
            or a `mirror` that is neither true nor false. Where the file has a line
            for what is refused, the message names it.
    """
    try:
        text = path.read_text(encoding="utf-8")
        data = tomllib.loads(text)
    except OSError as error:
        raise CircuitError(f"{path}: cannot be read: {error.strerror}") from error
    except ValueError as error:  # no TOML, no text, or a whole number Python does not take
        raise CircuitError(f"{path}: not valid TOML: {error}") from error
    if CIRCUIT not in data:
        raise CircuitError(
            f"{path}: a .toml given as a circuit is a placement file and must name its "
            f'circuit ({CIRCUIT} = "<name or path>"); this one does not. The .toml '
            "beside a circuit, with the flags it routes with, is read with that circuit "
            "and is not given itself"
        )
    circuit = data[CIRCUIT]
    if not isinstance(circuit, str) or not circuit.strip():
        raise CircuitError(
            f"{_at(path, text, CIRCUIT)}: '{CIRCUIT}' must be the name or the path of a "
            f"circuit as text, it is {_shown(circuit)}"
        )
    for key in data:
        if key not in (CIRCUIT, PLACE):
            raise CircuitError(
                f"{_at(path, text, key)}: '{key}' is not known; a placement file holds "
                f"'{CIRCUIT}' and the tables [{PLACE}.<instance>] and nothing else"
            )
    table = data.get(PLACE, {})
    if not isinstance(table, dict):
        raise CircuitError(
            f"{_at(path, text, PLACE)}: '{PLACE}' must hold one table for each instance "
            f"([{PLACE}.<instance>]), it is {_shown(table)}"
        )
    places = {
        instance: _place_of(instance, place, _at(path, text, PLACE, instance))
        for instance, place in table.items()
    }
    return PlacementFile(circuit=circuit, places=places)


def _place_of(instance: str, place: object, where: str) -> Place:
    """The place of `instance` as its table of the file gives it; `where` is the file and line."""
    if not isinstance(place, dict):
        raise CircuitError(
            f"{where}: the place of '{instance}' must be a table with x and y "
            f"([{PLACE}.{toml_key(instance)}]), it is {_shown(place)}"
        )
    for key in place:
        if key not in (*_KEYS, ROTATION, MIRROR):
            raise CircuitError(
                f"{where}: '{key}' is not known in the place of '{instance}'; a place "
                f"holds x and y in micrometres, and may hold {ROTATION} in degrees and "
                f"{MIRROR} (true or false), and nothing else"
            )
    for key in _KEYS:
        if key not in place:
            raise CircuitError(
                f"{where}: the place of '{instance}' has no {key}; a place holds "
                "both x and y in micrometres"
            )
        if not is_a_finite_number(place[key]):
            raise CircuitError(
                f"{where}: {key} of '{instance}' must be a finite number in "
                f"micrometres, it is {_shown(place[key])}"
            )
    rotation, mirror = _turn_of(instance, place.get(ROTATION), place.get(MIRROR), where)
    return Place(float(place["x"]), float(place["y"]), rotation, mirror)


def _turn_of(
    instance: str, rotation: object, mirror: object, where: str
) -> tuple[float | None, bool | None]:
    """The turn and the mirror the table of `instance` says, checked; None for one it does not say."""
    if rotation is not None and not is_a_finite_number(rotation):
        raise CircuitError(
            f"{where}: {ROTATION} of '{instance}' must be a finite number in degrees, "
            f"it is {_shown(rotation)}"
        )
    if mirror is not None and not isinstance(mirror, bool):
        raise CircuitError(
            f"{where}: {MIRROR} of '{instance}' must be true or false, it is "
            f"{_shown(mirror)}; a mirror at a port or at an x, as a schematic can say "
            "it, is not taken here"
        )
    return (None if rotation is None else float(rotation)), mirror


def text_of(placement: PlacementFile) -> str:
    """`placement` as the text of a placement file; read again it is equal."""
    lines = [f"{CIRCUIT} = {toml_string(placement.circuit)}"]
    for instance, place in placement.places.items():
        lines += [
            "",
            f"[{PLACE}.{toml_key(instance)}]",
            f"x = {_number(place.x)}",
            f"y = {_number(place.y)}",
        ]
        if place.rotation is not None:
            lines.append(f"{ROTATION} = {_number(place.rotation)}")
        if place.mirror is not None:
            lines.append(f"{MIRROR} = {'true' if place.mirror else 'false'}")
    return "\n".join(lines) + "\n"


def write_placement_file(path: Path, placement: PlacementFile) -> None:
    """Write `placement` as the file `path`, whole or not at all.

    A placement file never goes over anything else: `path` may be new or
    a placement file that is there, and nothing besides. A file that is
    written over keeps who may read and write it; a new one gets what
    the process gives a file it makes. Until it is whole the text lies
    beside `path` under a name that begins with a point and does not end
    in `.toml`, so a file left by a process that was killed is no
    placement file and is offered nowhere.

    Raises:
        CircuitError: `path` does not end in `.toml`, or its name is no
            name of a circuit (letters, digits and `_`); a circuit of
            that name lies beside it, whose own `.toml` the file would
            be; a file is there that is no placement file; a place is no
            finite number; the directory cannot be written.
    """
    check_the_name(path, _name_of(placement.circuit))
    if path.exists():
        try:
            read_placement_file(path)
        except CircuitError as other:
            raise CircuitError(
                f"{path}: not written: the file that is there is no placement file "
                f"({other}), and a placement is never saved over another file"
            ) from other
    _check_the_places(path, placement)
    text = text_of(placement)
    unfinished = path.with_name(f".{path.name}.{secrets.token_hex(4)}.unfinished")
    try:
        # made as the process makes any file, so a new placement file is for whom its files are
        handle = os.open(unfinished, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o666)
        try:
            with os.fdopen(handle, "w", encoding="utf-8") as file:
                file.write(text)
            if path.exists():
                unfinished.chmod(stat.S_IMODE(path.stat().st_mode))
            unfinished.replace(path)
        except BaseException:
            unfinished.unlink(missing_ok=True)
            raise
    except OSError as error:
        raise CircuitError(f"{path}: cannot be written: {error.strerror}") from error


def _check_the_places(path: Path, placement: PlacementFile) -> None:
    """Every place of `placement` can be read again as it is written."""
    for instance, place in placement.places.items():
        numbers = {"x": place.x, "y": place.y}
        if place.rotation is not None:
            numbers[ROTATION] = place.rotation
        for key, value in numbers.items():
            if not is_a_finite_number(value):
                raise CircuitError(
                    f"{path}: not written: {key} of '{instance}' must be a finite number "
                    f"in {'degrees' if key == ROTATION else 'micrometres'}, it is {_shown(value)}"
                )
        if place.mirror is not None and not isinstance(place.mirror, bool):
            raise CircuitError(
                f"{path}: not written: {MIRROR} of '{instance}' must be true or false, "
                f"it is {_shown(place.mirror)}"
            )


def apply_places(schematic: Schematic, places: Mapping[str, Place], path: Path) -> None:
    """Put `places` of the placement file `path` into `schematic`.

    What a place does not say (`rotation`, `mirror`) stays as the
    schematic has it.

    Raises:
        CircuitError: the file names an instance the circuit does not have.
    """
    known = schematic.placements
    for instance, place in places.items():
        if instance not in known:
            text = _text_or_nothing(path)
            raise CircuitError(
                f"{_at(path, text, PLACE, instance)}: the circuit has no instance "
                f"'{instance}'{_nearest(instance, list(known))}"
            )
        known[instance].x = place.x
        known[instance].y = place.y
        if place.rotation is not None:
            known[instance].rotation = place.rotation
        if place.mirror is not None:
            known[instance].mirror = place.mirror


def line_of_the_circuit(path: Path) -> str:
    """`path:line` of the line that names the circuit, for an error about that circuit."""
    return _at(path, _text_or_nothing(path), CIRCUIT)


def check_the_name(path: Path, circuit_name: str | None = None) -> None:
    """The name of the placement file `path` can be the name of a circuit in a run.

    Raises:
        CircuitError: as `write_placement_file` says of the name; or the
            name is `circuit_name`, the name of the circuit the file
            belongs to, whose layout a run of the file would write over.
    """
    _check_the_name(path)
    if circuit_name is not None and path.stem == circuit_name:
        raise CircuitError(
            f"{path}: a placement file has a name of its own; this one has the name of "
            f"its circuit, '{circuit_name}', and its run would write over the layout of "
            "that circuit"
        )


def _name_of(circuit: str) -> str:
    """The name the reader gives the circuit a placement file names."""
    return Path(circuit).stem if circuit.endswith(".py") else circuit


def _check_the_name(path: Path) -> None:
    if path.suffix != ENDING:
        raise CircuitError(f"{path}: a placement file ends in {ENDING}")
    if not _FILE_NAME.fullmatch(path.stem):
        raise CircuitError(
            f"{path}: the name of a placement file is the name of a circuit in a run: "
            f"letters, digits and '_', which '{path.stem}' is not"
        )
    for ending in (".py", ".gds"):
        beside = path.with_suffix(ending)
        if beside.exists():
            raise CircuitError(
                f"{path}: a placement file has a name of its own; '{path.name}' is the "
                f"file with the flags and settings of the circuit '{beside.name}' beside it"
            )


def is_a_finite_number(value: object) -> TypeGuard[float]:
    """Whether `value` is a number a place or a move can be: an int or a float, no truth
    value, finite, and no whole number too large to be a float."""
    if isinstance(value, bool) or not isinstance(value, int | float):
        return False
    try:
        return math.isfinite(float(value))
    except OverflowError:
        return False


def _shown(value: object) -> str:
    """A value of the file for a message: a table by its kind, anything else as written."""
    if isinstance(value, dict):
        return "a table"
    if isinstance(value, list):
        return "a list"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int) and abs(value) >= 10**_DIGITS_SHOWN:
        return f"a whole number of more than {_DIGITS_SHOWN} digits"
    return repr(value)


def _number(value: float) -> str:
    return repr(float(value))


def toml_string(text: str) -> str:
    """`text` as a basic string of TOML."""
    escaped = []
    for character in text:
        if character in ('"', "\\"):
            escaped.append("\\" + character)
        elif ord(character) < 0x20 or ord(character) == 0x7F:
            escaped.append(f"\\u{ord(character):04x}")
        else:
            escaped.append(character)
    return '"' + "".join(escaped) + '"'


def toml_key(name: str) -> str:
    """`name` as a key of TOML: bare where TOML takes it so, quoted otherwise."""
    return name if _BARE_KEY.fullmatch(name) else toml_string(name)


def _text_or_nothing(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError):
        return ""


def _at(path: Path, text: str, key: str, instance: str | None = None) -> str:
    """`path:line` of the top-level `key`, or of the table of `instance` in it; `path` alone
    when the file spells it in a way this does not find (an inline table, a dotted key)."""
    if instance is None:
        pattern = rf"\s*(\[\s*{re.escape(key)}\s*[.\]]|{re.escape(key)}\s*[=.])"
    else:
        spelt = "|".join(
            re.escape(form) for form in {instance, toml_string(instance), f"'{instance}'"}
        )
        pattern = rf"\s*\[\s*{re.escape(key)}\s*\.\s*({spelt})\s*\]"
    for number, line in enumerate(text.splitlines(), start=1):
        if re.match(pattern, line):
            return f"{path}:{number}"
    return str(path)


def _nearest(name: str, known: Collection[str]) -> str:
    """A hint at the instance that was meant, or at how many there are."""
    close = difflib.get_close_matches(name, list(known), n=1)
    if close:
        return f"; did you mean '{close[0]}'?"
    return f" (it has {len(known)})"
