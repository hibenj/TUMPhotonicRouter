"""Generic components the rebuilt circuits need beyond the generic PDK's catalogue.

Private-circuits plan, 2026-10-06 (owner's review of the beam-splitter
circuit): an MZI arm pair -- two waveguides that enter as a parallel pair,
fan out over S-bends to two straight arms and rejoin to a parallel pair --
is a given structure of the design, one component with two inputs and two
outputs, not four nets to route. ``arm_pair`` builds it from straights and
circular 90-degree bends, the router's own primitives;
``register_generic_components`` makes it
available under that name in the generic PDK so that schematics and the
generated benchmark modules can name it like any other cell.
"""

from __future__ import annotations

import math
from collections.abc import Mapping

import gdsfactory as gf

ARM_PAIR = "arm_pair"
DIRECTIONAL_COUPLER = "directional_coupler"


@gf.cell
def arm_pair(
    arm_length: float = 146.0,
    arm_separation: float = 58.0,
    extension: float = 60.0,
    pitch_in: float = 2.0,
    pitch_out: float = 2.0,
    bend_radius: float = 5.0,
    cross_section: str = "strip",
) -> gf.Component:
    """Two arms ``arm_separation`` apart, spread and rejoined with 90-degree bends.

    The same primitives the router draws: straights and circular 90-degree
    arcs of ``bend_radius``. Each arm leaves its input port along a straight
    of ``extension - 2 * bend_radius``, turns away from the axis, rises over a
    straight, turns back, runs ``arm_length``, and returns the same way, so
    the component spans ``2 * extension + arm_length`` like the S-bend
    original. Ports like an MMI2x2: ``o1`` lower and ``o2`` upper input on
    the left, ``pitch_in`` apart; ``o3`` upper and ``o4`` lower output on the
    right, ``pitch_out`` apart.
    """

    component = gf.Component()
    lead = extension - 2 * bend_radius
    if lead < 0:
        raise ValueError(f"extension {extension} shorter than two bends of {bend_radius}")
    for sign, in_name, out_name in ((-1.0, "o1", "o4"), (1.0, "o2", "o3")):
        rise_in = (arm_separation - pitch_in) / 2 - 2 * bend_radius
        rise_out = (arm_separation - pitch_out) / 2 - 2 * bend_radius
        if min(rise_in, rise_out) < 0:
            raise ValueError("arm separation too small for two bends on each side")
        path = (
            gf.path.straight(length=lead)
            + gf.path.arc(radius=bend_radius, angle=90 * sign)
            + gf.path.straight(length=rise_in)
            + gf.path.arc(radius=bend_radius, angle=-90 * sign)
            + gf.path.straight(length=arm_length)
            + gf.path.arc(radius=bend_radius, angle=-90 * sign)
            + gf.path.straight(length=rise_out)
            + gf.path.arc(radius=bend_radius, angle=90 * sign)
            + gf.path.straight(length=lead)
        )
        arm = component << gf.path.extrude(path, cross_section=cross_section)
        arm.move((0.0, sign * pitch_in / 2))
        component.add_port(in_name, port=arm.ports["o1"])
        component.add_port(out_name, port=arm.ports["o2"])
    return component


# The parameters are the dimensions of the cell, each set by name (rule 4.4,
# owner 2026-11-25).
@gf.cell
def directional_coupler(  # noqa: PLR0913
    coupling_length: float = 30.0,
    gap_pitch: float = 0.75,
    extension: float = 20.0,
    pitch_in: float = 60.0,
    pitch_out: float = 60.0,
    bend_radius: float = 5.0,
    extension_out: float | None = None,
    cross_section: str = "strip",
) -> gf.Component:
    """Two waveguides that run together to ``gap_pitch``, couple over
    ``coupling_length`` and spread again: the directional coupler of an MZI
    built without MMIs (the owner's 2026-10-08 review of the ring circuit).

    The same primitives the router draws: straights and circular 90-degree
    arcs of ``bend_radius``. Each waveguide leaves its port along a straight
    of ``extension - 2 * bend_radius``, turns toward the axis, drops over a
    straight, turns back, runs the coupling section, and leaves the same
    way over ``extension_out`` (``extension`` when not given), so the
    component spans ``extension + coupling_length + extension_out``. Ports
    like an MMI2x2: ``o1`` lower and ``o2`` upper on the left, ``pitch_in``
    apart; ``o3`` upper and ``o4`` lower on the right, ``pitch_out`` apart.
    """

    component = gf.Component()
    extension_out = extension if extension_out is None else extension_out
    lead_in = extension - 2 * bend_radius
    lead_out = extension_out - 2 * bend_radius
    if min(lead_in, lead_out) < 0:
        raise ValueError(f"an extension is shorter than two bends of {bend_radius}")
    for sign, in_name, out_name in ((-1.0, "o1", "o4"), (1.0, "o2", "o3")):
        drop_in = (pitch_in - gap_pitch) / 2 - 2 * bend_radius
        drop_out = (pitch_out - gap_pitch) / 2 - 2 * bend_radius
        if min(drop_in, drop_out) < 0:
            raise ValueError("port pitch too small for two bends on each side")
        path = (
            gf.path.straight(length=lead_in)
            + gf.path.arc(radius=bend_radius, angle=-90 * sign)
            + gf.path.straight(length=drop_in)
            + gf.path.arc(radius=bend_radius, angle=90 * sign)
            + gf.path.straight(length=coupling_length)
            + gf.path.arc(radius=bend_radius, angle=90 * sign)
            + gf.path.straight(length=drop_out)
            + gf.path.arc(radius=bend_radius, angle=-90 * sign)
            + gf.path.straight(length=lead_out)
        )
        arm = component << gf.path.extrude(path, cross_section=cross_section)
        arm.move((0.0, sign * pitch_in / 2))
        component.add_port(in_name, port=arm.ports["o1"])
        component.add_port(out_name, port=arm.ports["o2"])
    return component


#: an argument a cell was built with, as far as a rule of this module reads it
Setting = float | str | bool | None


def internal_delay_um_by_rule(kind: str, settings: Mapping[str, Setting]) -> float | None:
    """The length the light travels inside a component of `kind`, in um, from its settings.

    Decision 0012: the internal delay is the physical length. An MMI is
    its body and its two tapers; the arm pair and the directional
    coupler of the extraction have their own formulas; any other kind
    with a setting `length` (a straight, a heater) is that long. None
    when no rule fits or a setting is missing or no number. The
    extraction of the private layouts and the reader of a GDS both ask
    this.
    """
    try:
        if "length_mmi" in settings and "length_taper" in settings:
            return _um(settings["length_mmi"]) + 2 * _um(settings["length_taper"])
        if kind == "arm_pair":
            return float(arm_pair_path_length_um(**settings))  # type: ignore[arg-type]
        if kind == "directional_coupler":
            return float(directional_coupler_path_length_um(**settings))  # type: ignore[arg-type]
        if "length" in settings:
            return _um(settings["length"])
    except (TypeError, ValueError):
        return None
    return None


def _um(value: Setting) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"no length: {value!r}")
    return float(value)


def directional_coupler_path_length_um(
    coupling_length: float,
    gap_pitch: float,
    extension: float,
    pitch_in: float,
    pitch_out: float,
    bend_radius: float,
    extension_out: float | None = None,
    **_ignored: object,
) -> float:
    """The optical length of one waveguide of `directional_coupler` (both are equal)."""

    extension_out = extension if extension_out is None else extension_out
    lead_in = extension - 2 * bend_radius
    lead_out = extension_out - 2 * bend_radius
    drop_in = (pitch_in - gap_pitch) / 2 - 2 * bend_radius
    drop_out = (pitch_out - gap_pitch) / 2 - 2 * bend_radius
    return lead_in + lead_out + drop_in + drop_out + coupling_length + 2 * math.pi * bend_radius


def arm_pair_path_length_um(
    arm_length: float,
    arm_separation: float,
    extension: float,
    pitch_in: float,
    pitch_out: float,
    bend_radius: float,
    **_ignored: object,
) -> float:
    """The optical length of one arm of `arm_pair` (both arms are equal): the
    two leads, the two rises, the arm and four quarter arcs."""

    lead = extension - 2 * bend_radius
    rise_in = (arm_separation - pitch_in) / 2 - 2 * bend_radius
    rise_out = (arm_separation - pitch_out) / 2 - 2 * bend_radius
    return 2 * lead + rise_in + rise_out + arm_length + 2 * math.pi * bend_radius


def register_generic_components() -> None:
    """Register the components above in the active generic PDK (idempotent)."""

    from gdsfactory.gpdk import get_generic_pdk

    pdk = get_generic_pdk()
    pdk.activate()
    for name, cell in ((ARM_PAIR, arm_pair), (DIRECTIONAL_COUPLER, directional_coupler)):
        if name not in pdk.cells:
            pdk.register_cells(**{name: cell})
