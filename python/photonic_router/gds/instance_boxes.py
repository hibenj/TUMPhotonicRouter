"""The bounding boxes of placed instances and the area two of them share.

One copy of the test for the router's message on a net without a route
(`routing.dispatch`) and for the finding `reading.instances_overlap` of
the logic harness.
"""

from __future__ import annotations

from typing import Any

#: below this width or height, in um, two boxes share no area
SHARED_AREA_TOLERANCE_UM = 1e-3

Box = tuple[float, float, float, float]


def box_of(instance: Any) -> Box:
    """The bounding box of a placed instance as (left, bottom, right, top), in um."""
    box = instance.dbbox()
    return (float(box.left), float(box.bottom), float(box.right), float(box.top))


def shared_area(box: Box, other: Box) -> str | None:
    """The area two bounding boxes share as `<width> x <height> um`, or None when they share none."""
    width = min(box[2], other[2]) - max(box[0], other[0])
    height = min(box[3], other[3]) - max(box[1], other[1])
    if width > SHARED_AREA_TOLERANCE_UM and height > SHARED_AREA_TOLERANCE_UM:
        return f"{width:.3f} x {height:.3f} um"
    return None


def overlap_of_instances(first: Any, second: Any) -> str | None:
    """The area the bounding boxes of two placed instances share, or None."""
    return shared_area(box_of(first), box_of(second))
