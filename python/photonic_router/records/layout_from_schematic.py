"""Convert gdsfactory.Schematic to unrouted gdsfactory.Component."""

from __future__ import annotations

import math
from uuid import uuid4

import gdsfactory as gf
import klayout.db as kdb
from gdsfactory.component import Component
from gdsfactory.schematic import Placement, Schematic

from photonic_router.circuit_error import CircuitContentError

ANCHORS = ("sw", "se", "nw", "ne", "sc", "nc", "cw", "ce", "cc", "center")
"""The points of an instance's bounding box a placement can name as `port`."""


def _anchor_point_from_bbox(bbox: kdb.DBox, anchor: str) -> tuple[float, float]:
    """Return a dbbox anchor point using gdsfactory placement anchor names."""
    left = float(bbox.left)
    right = float(bbox.right)
    bottom = float(bbox.bottom)
    top = float(bbox.top)
    center_x = 0.5 * (left + right)
    center_y = 0.5 * (bottom + top)
    match anchor:
        case "sw":
            return left, bottom
        case "se":
            return right, bottom
        case "nw":
            return left, top
        case "ne":
            return right, top
        case "sc":
            return center_x, bottom
        case "nc":
            return center_x, top
        case "cw":
            return left, center_y
        case "ce":
            return right, center_y
        case "center" | "cc":
            return center_x, center_y
        case _:
            raise ValueError(f"Unsupported placement anchor '{anchor}'")


def what_is_not_read(instance_name: str, placement: Placement) -> str:
    """What `placement` says that this stage does not read, as a sentence; "" when it reads all of it.

    gdsfactory has more ways to say where an instance is than are read
    here: a place relative to a port of another instance (`x="a,o2"`), a
    port of the instance itself as the anchor (`port="o1"`), a shift (`dx`,
    `dy`) and an edge (`xmin`, `xmax`, `ymin`, `ymax`). A circuit that uses
    one is refused: placed without it, the instance would be somewhere
    else than the circuit says (issue 283).
    """
    x, y = placement.x, placement.y
    if x is None or y is None:
        # Review of 2026-12-02, B6-01: such an instance was placed at 0
        # without a word. No benchmark leaves a coordinate out.
        return f"instance {instance_name!r}: the placement needs x and y, got x={x!r}, y={y!r}"
    if isinstance(x, str) or isinstance(y, str):
        return (
            f"instance {instance_name!r}: x and y of a placement are read as numbers in um; "
            f"a place given relative to another instance (x={x!r}, y={y!r}) is not read"
        )
    if not (math.isfinite(x) and math.isfinite(y)):
        return (
            f"instance {instance_name!r}: x and y of a placement are numbers in um, "
            f"got x={x!r}, y={y!r}"
        )
    if placement.port is not None and str(placement.port) not in ANCHORS:
        return (
            f"instance {instance_name!r}: port={placement.port!r} of a placement is not read; "
            f"x and y can be given for a point of the bounding box ({', '.join(ANCHORS)}), "
            "not for a port of the instance"
        )
    if placement.dx or placement.dy:
        return (
            f"instance {instance_name!r}: a shift of a placement (dx={placement.dx!r}, "
            f"dy={placement.dy!r}) is not read; add it to x and y"
        )
    edges = [
        f"{key}={getattr(placement, key)!r}"
        for key in ("xmin", "xmax", "ymin", "ymax")
        if getattr(placement, key) is not None
    ]
    if edges:
        return (
            f"instance {instance_name!r}: {', '.join(edges)} of a placement is not read; "
            "give x and y, with port for the point of the bounding box they are meant for"
        )
    return ""


def layout_from_schematic(schematic: Schematic) -> Component:
    """Convert a schematic to an unrouted layout component.

    This function places all instances from the schematic into a new component
    without routing. The result is a component with placed but unrouted instances.

    Parameters:
        schematic: A gdsfactory Schematic object containing instances and placements.

    Returns:
        A gdsfactory Component with all instances placed but not routed.
    """
    # Create a new component to hold the layout
    component = gf.Component(f"unrouted_layout_{uuid4().hex}")

    # Iterate through instances and placements
    for instance_name, instance in schematic.netlist.instances.items():
        placement = schematic.placements.get(instance_name)

        if placement is None:
            raise ValueError(f"No placement found for instance '{instance_name}'")

        if refusal := what_is_not_read(instance_name, placement):
            raise CircuitContentError(refusal)

        # Get the component specification from the instance
        component_name = instance.component
        component_settings = instance.settings

        # Retrieve the actual gdsfactory component
        sub_component = gf.get_component(component_name, settings=component_settings)

        x = placement.x
        y = placement.y
        assert isinstance(x, float | int) and isinstance(y, float | int), "what is read is numbers"
        rotation = placement.rotation
        mirror = placement.mirror
        anchor = placement.port

        # Add the component to the layout with transformation
        ref = component.add_ref(sub_component, name=instance_name)
        if anchor is None:
            if mirror:
                ref.mirror()
            ref.rotate(rotation)
            ref.movex(x)
            ref.movey(y)
        else:
            if mirror:
                ref.mirror()
            ref.rotate(rotation)
            anchor_x, anchor_y = _anchor_point_from_bbox(ref.dbbox(), str(anchor))
            ref.dmove((float(x) - anchor_x, float(y) - anchor_y))

    return component
