"""The distance of a route to the shapes of foreign instances: one measure for two askers.

The verifier measures a realised route with it and warns below
`waveguide_clearance_um` (`verify.photonic_verification`). The hand-off
measures the piece of a route that is certain before the search, the
stretch from a port that every route of the net contains
(`routing.handoff._certain_start`), and refuses the port below the same
value. So a port is refused only for what the verifier would report of
every route of the net. It is not refused for everything the verifier
may report: what a route passes beyond that piece is found after
routing. And the two do not ask about the same shapes in one case: the
hand-off measures the shapes of pre-placed tiles, the verifier does not.

Foreign is an instance that is not named among a route's own: the
instances of its two ports are exempt everywhere.
"""

from __future__ import annotations

from collections.abc import Collection, Iterator, Mapping, Sequence

import klayout.db as kdb
import numpy as np
import shapely
from shapely.geometry.base import BaseGeometry

#: The area of a route on a foreign shape above which the overlap is an
#: error of the verifier and blocks a port; `docs/ARCHITECTURE.md` 2.14 has
#: the measurement behind the value.
MIN_OBSTACLE_OVERLAP_AREA_UM2 = 0.01


def shapely_polygon_um(polygon: kdb.Polygon, dbu: float) -> shapely.Polygon:
    """A polygon of the layout, in database units, as a polygon in um."""

    # As arrays: a tuple per point cost 0.2 s of 0.3 s on heater_s_mod (121,000 points).
    def ring(points: Iterator[kdb.Point]) -> np.ndarray:
        return np.array([(point.x, point.y) for point in points], dtype=float) * dbu

    return shapely.Polygon(
        ring(polygon.each_point_hull()),
        [ring(polygon.each_point_hole(hole)) for hole in range(polygon.holes())],
    )


def pieces_of_instances(
    instance_regions: Mapping[str, kdb.Region], dbu: float
) -> tuple[list[str], list[shapely.Polygon]]:
    """The merged shapes of each instance as polygons in um, and per polygon its instance."""
    owners: list[str] = []
    pieces: list[shapely.Polygon] = []
    for name, region in instance_regions.items():
        for polygon in region.each_merged():
            owners.append(name)
            pieces.append(shapely_polygon_um(polygon, dbu))
    return owners, pieces


def smallest_distances_to_foreign(
    routes: Sequence[BaseGeometry],
    own: Sequence[Collection[str]],
    owners: Sequence[str],
    pieces: Sequence[shapely.Polygon],
    tree: shapely.STRtree,
    reach_um: float,
) -> dict[tuple[int, str], float]:
    """Per route and foreign instance closer than `reach_um`, their smallest edge-to-edge distance.

    `routes[i]` is a route's area and `own[i]` the names of its own
    instances; `tree` indexes `pieces`, and `owners[j]` is the instance of
    `pieces[j]`. A route that lies on a shape of an instance is at 0 from
    it. The key is the index of the route and the name of the instance.
    """
    smallest: dict[tuple[int, str], float] = {}
    route_indices, piece_indices = tree.query(routes, predicate="dwithin", distance=reach_um)
    for route_index, piece_index in zip(
        route_indices.tolist(), piece_indices.tolist(), strict=True
    ):
        pair = (route_index, owners[piece_index])
        if pair[1] in own[route_index]:
            continue
        distance = routes[route_index].distance(pieces[piece_index])
        if distance < smallest.get(pair, np.inf):
            smallest[pair] = float(distance)
    return smallest


def below_the_clearance(distance_um: float, clearance_um: float) -> bool:
    """Whether a distance to a foreign shape is one the clearance does not allow."""
    return distance_um < clearance_um - 1e-9
