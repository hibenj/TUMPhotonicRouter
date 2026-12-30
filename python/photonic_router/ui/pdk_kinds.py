"""The kinds of the PDK a component can be added of on the page (note 0014, slice 5).

The page adds a component of a kind the loaded circuit does not have:
one of the generic PDK, the one the flow routes with, built with the
settings the PDK gives it. Offered is a kind that

- is built as an instance of a schematic without a setting of the
  user's, and
- has at least one port the router joins: optical, of its width and
  on its layer. The rule is the reader's (`gds_source.why_not_joined`);
  nothing here knows the width or the layer; and
- has a cell that names the function that built it, by which the
  writer of a circuit names a component (`gds_source.kind_of`): a
  circuit with another cell is not saved.

A frame, a mark, a pad and a waveguide of another width are not
offered: on the page nothing could be done with them. `kinds_of_the_pdk`
says how many are left out and why. No circuit is refused by this: a
net at a port the router does not join is refused by the page when the
port is pressed, in the reader's words (`circuit_data.kind_data`), and
by the reader when the circuit is saved, as before.

Every kind is built once to see its ports, at the first asking, and
what was found is kept for the life of the process.

Needs nothing beyond the router's own dependencies.
"""

from __future__ import annotations

import functools
import tempfile
import threading
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import gdsfactory as gf
from gdsfactory.component import Component
from gdsfactory.schematic import Instance, Placement, Schematic

from photonic_router.circuit_error import CircuitError
from photonic_router.circuits.gds_source import kind_of, ports_of, why_not_joined
from photonic_router.circuits.gds_writer import write_circuit
from photonic_router.circuits.reader import Circuit
from photonic_router.ui.circuit_data import Kind, kind_data

#: why a kind is not offered, in the order the sentence names them
_NEEDS_A_SETTING = "cannot be built without a setting"
_DOES_NOT_BUILD = "cannot be built with the settings the PDK gives"
_NO_PORT = "have no port"
_NOT_JOINED = "have no optical port of the router's width and layer"
_ANY_ANGLE = "are drawn at any angle and not on the grid of a layout"
#: the writer of a circuit names a component by the function that built its cell
#: (`gds_source.kind_of`); a circuit with a cell that names none is not written
_NO_FUNCTION = "do not name the function that built them, which a saved circuit needs"
_REASONS = (_NOT_JOINED, _NO_PORT, _ANY_ANGLE, _NO_FUNCTION, _NEEDS_A_SETTING, _DOES_NOT_BUILD)

_lock = threading.RLock()


@dataclass(frozen=True)
class PdkKinds:
    """What the PDK offers the page."""

    #: the kinds a component can be added of, by name, sorted
    offered: tuple[str, ...]
    #: why a kind is not offered -> the kinds, sorted
    left_out: Mapping[str, tuple[str, ...]]

    @property
    def not_offered(self) -> str:
        """In a sentence, how many kinds are not offered and why; "" when every one is."""
        parts = [
            f"{len(self.left_out[reason])} {reason}"
            for reason in _REASONS
            if self.left_out.get(reason)
        ]
        if not parts:
            return ""
        total = sum(len(kinds) for kinds in self.left_out.values())
        return f"{total} kinds of the PDK are not offered: {', '.join(parts)}."


@functools.cache
def _names() -> tuple[str, ...]:
    from gdsfactory.gpdk import get_generic_pdk

    pdk = get_generic_pdk()
    # the PDK the flow routes with and every reading of a GDS activates
    # (`gds_source._activate_the_pdk`): the server has no other
    pdk.activate()
    return tuple(sorted(pdk.cells))


def instance_of(kind: str) -> Instance:
    """The instance of a schematic that is of the kind `kind` with the settings the PDK gives."""
    return Instance(component=kind)


def _built(kind: str) -> object:
    """The cell of an instance of `kind`, built as the layout of a schematic builds it
    (`records.layout_from_schematic`): that way, and not by the function of the PDK, which for
    some kinds gives another cell (`mzi2x2_2x2`: 91 um long by its function, 81.1 um as an
    instance of a schematic)."""
    instance = instance_of(kind)
    return gf.get_component(instance.component, settings=instance.settings)


def why_not_offered(kind: str) -> str | None:
    """Why the kind `kind` of the PDK is not offered; None when it is. Builds it, once."""
    with _lock:  # two requests at once build once
        return _why_not_offered(kind)


@functools.cache
def _why_not_offered(kind: str) -> str | None:
    try:
        cell = _built(kind)
    except Exception as error:  # noqa: BLE001  whatever a cell of the PDK raises: not offered
        return _NEEDS_A_SETTING if isinstance(error, TypeError) else _DOES_NOT_BUILD
    if not isinstance(cell, Component):
        return _ANY_ANGLE
    ports = ports_of(cell.kcl, cell)
    if not ports:
        return _NO_PORT
    if all(why_not_joined(*port) for port in ports.values()):
        return _NOT_JOINED
    if kind_of(cell) is None:
        return _NO_FUNCTION
    return None


def why_not_saved(kind: str) -> str | None:
    """Why a circuit with a component of the offered kind `kind` is not saved, in the words of
    the writer; None when it is. Writes a circuit of that one component into a directory of
    its own that is removed again, once for a kind.

    Not asked for every kind when the list is made: a write a kind, measured at 0.03 s for
    a small one, on top of the seconds the list takes already. One kind of the generic PDK
    is found by it (`ring_single_pn`, whose shapes do not come back as they were written).
    """
    with _lock:
        return _why_not_saved(kind)


@functools.cache
def _why_not_saved(kind: str) -> str | None:
    schematic = Schematic()
    schematic.add_instance("one", instance_of(kind), Placement(x=0, y=0))
    with tempfile.TemporaryDirectory() as folder:
        target = Path(folder) / "one.gds"
        try:
            write_circuit(target, Circuit(name="one", schematic=schematic))
        except CircuitError as error:
            return str(error).removeprefix(f"{target}: ")
    return None


def kinds_of_the_pdk() -> PdkKinds:
    """The kinds the PDK offers the page. The first call builds every kind once (seconds)."""
    offered: list[str] = []
    left_out: dict[str, list[str]] = {}
    for name in _names():
        why = why_not_offered(name)
        if why is None:
            offered.append(name)
        else:
            left_out.setdefault(why, []).append(name)
    return PdkKinds(tuple(offered), {why: tuple(kinds) for why, kinds in left_out.items()})


def is_offered(kind: str) -> bool:
    """Whether the PDK offers the kind `kind`. Builds that kind and no other."""
    return kind in _names() and why_not_offered(kind) is None


def kind_of_the_pdk(kind: str) -> Kind:
    """The kind `kind` of the PDK as the page draws it: its box, its outline and its ports.

    Asked when a component of the kind is added, so this is where a kind is found that a
    saved circuit does not keep (`why_not_saved`): the user is told when it is added and
    not when the circuit is saved.

    Raises:
        CircuitError: the PDK does not offer `kind`, or a circuit with one is not saved.
    """
    if not is_offered(kind):
        raise CircuitError(not_offered(kind))
    if why := why_not_saved(kind):
        raise CircuitError(
            f"'{kind}' is a kind of the PDK that cannot be added: a circuit with one is not "
            f"saved ({why})"
        )
    with _lock:
        cell = _built(kind)
        assert isinstance(cell, Component), "an offered kind is a component"
        return kind_data(cell)


def not_offered(kind: str) -> str:
    """The sentence for a kind the PDK does not offer."""
    if kind not in _names():
        return f"the PDK has no kind '{kind}'"
    return f"'{kind}' is a kind of the PDK that is not offered: such kinds {why_not_offered(kind)}"
