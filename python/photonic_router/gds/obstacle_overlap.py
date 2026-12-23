"""When a route lies on an obstacle shape: the one area and the one comparison.

The verifier reports a realised route that lies on a shape of an obstacle
layer (`waveguide_obstacle_overlap` in `verify.photonic_verification`),
and the hand-off refuses a port whose route lies on a foreign shape
wherever it is realised (`routing.shape_owners`). Both take the area of
a boolean of regions in database units, convert it here and compare it
here, so that an area at the threshold is the same to both.
"""

from __future__ import annotations

#: The area of a route on a foreign shape above which the overlap is an
#: error of the verifier and blocks a port; `docs/ARCHITECTURE.md` 2.14 has
#: the measurement behind the value. The one value of a run: the verifier
#: reads it as `VerificationChecks.min_obstacle_overlap_area_um2`, which
#: cannot be set, the hand-off from here.
MIN_OBSTACLE_OVERLAP_AREA_UM2 = 0.01


def area_um2(area_dbu2: float, dbu: float) -> float:
    """An area in database units squared, as `kdb.Region.area` gives it, in um2."""
    return float(area_dbu2) * float(dbu) * float(dbu)


def is_an_overlap(overlap_um2: float, min_overlap_area_um2: float) -> bool:
    """Whether an area a route has on a shape counts: it is above the threshold, not at it."""
    return overlap_um2 > float(min_overlap_area_um2)
