"""The photonic verification sees the meanders of the path-length matching.

Until 2026-12-02 the verification was handed the records from before the
matching: the meanders were drawn into the layout and never checked. The
first test pins that the records it gets are the ones that are drawn, with
the meander in the centre line; the second that a meander lying on an
obstacle is an error, and that the same obstacle is none for the net as
it was before the matching.
"""

from __future__ import annotations

import contextlib
import io
import itertools
import math

import pytest
from photonic_router import flow_verification
from photonic_router.cli import main
from photonic_router.records.file_grid import grid_length_um
from photonic_router.routing.stage_observer import observe_stages

pytestmark = [pytest.mark.integration, pytest.mark.e2e]

#: half the side of the planted obstacle; the meander strip is 0.5 um wide,
#: so the overlap is far above the verifier's threshold of 0.01 um2
OBSTACLE_HALF_SIDE_UM = 3.0
#: the verifier exempts what lies this close to a port
PORT_EXEMPTION_UM = 25.0


def _route_and_capture(benchmark_name: str, monkeypatch) -> dict[str, object]:
    captured: dict[str, object] = {}

    def observer(stage, _settings, product):
        if stage == "verified":
            captured["before_matching"] = list(product.routed_net_records)
        if stage == "realized":
            captured["drawn"] = list(product.records)

    original = flow_verification.verify_photonic_routing

    def spy(*args, **kwargs):
        captured["args"], captured["kwargs"] = args, dict(kwargs)
        captured["verified"] = list(kwargs["routed_net_records"])
        return original(*args, **kwargs)

    monkeypatch.setattr(flow_verification, "verify_photonic_routing", spy)
    with observe_stages(observer), contextlib.redirect_stdout(io.StringIO()):
        main([benchmark_name])
    return captured


def _distance_to_polyline(point, polyline) -> float:
    best = math.inf
    for (ax, ay), (bx, by) in itertools.pairwise(polyline):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        t = 0.0 if length_sq == 0.0 else ((point[0] - ax) * dx + (point[1] - ay) * dy) / length_sq
        t = min(1.0, max(0.0, t))
        best = min(best, math.hypot(point[0] - (ax + t * dx), point[1] - (ay + t * dy)))
    return best


def _point_only_the_meander_reaches(record, before) -> tuple[float, float]:
    """The point of the record's centerline farthest from the centerline of `before`.

    `before` is the record of the same net before the matching: its line
    has no meander.
    """
    centerline = [(float(x), float(y)) for x, y in before.corrected_centerline_um]
    ends = (centerline[0], centerline[-1])
    candidates = [
        (float(x), float(y))
        for x, y in record.corrected_centerline_um
        if all(math.dist((x, y), end) > PORT_EXEMPTION_UM + OBSTACLE_HALF_SIDE_UM for end in ends)
    ]
    return max(candidates, key=lambda point: _distance_to_polyline(point, centerline))


def test_the_verification_gets_the_records_that_are_drawn(monkeypatch):
    captured = _route_and_capture("heater_s_mod", monkeypatch)
    drawn, verified = captured["drawn"], captured["verified"]

    with_meander = [record.net_name for record in drawn if record.meander_auto_plan is not None]
    assert with_meander, "the benchmark is expected to insert meanders"
    assert [record.net_name for record in verified] == [record.net_name for record in drawn]
    assert [
        record.net_name for record in verified if record.meander_auto_plan is not None
    ] == with_meander
    # the meander is in the line the verification reads, and in its length
    before = {record.net_name: record for record in captured["before_matching"]}
    for record in verified:
        was = before[record.net_name]
        if record.meander_auto_plan is None:
            assert record.corrected_centerline_um == was.corrected_centerline_um
            continue
        assert len(record.corrected_centerline_um) > len(was.corrected_centerline_um)
        assert record.total_length_um > was.total_length_um
        # the length on the 1 nm grid of the file, within a nanometre per
        # point of the length of the points as they were computed
        assert record.total_length_um == grid_length_um(record.corrected_centerline_um, 0.001)
        assert record.total_length_um == pytest.approx(
            sum(math.dist(a, b) for a, b in itertools.pairwise(record.corrected_centerline_um)),
            abs=1e-3 * len(record.corrected_centerline_um),
        )


def test_a_meander_on_an_obstacle_is_a_verifier_error(monkeypatch):
    captured = _route_and_capture("heater_s_mod", monkeypatch)
    args, kwargs = captured["args"], captured["kwargs"]
    verified = captured["verified"]
    obstacle_layer = tuple(next(iter(kwargs["geometry"].obstacle_layers)))

    before = {record.net_name: record for record in captured["before_matching"]}

    def far_enough(record) -> bool:
        was = before[record.net_name]
        point = _point_only_the_meander_reaches(record, was)
        centerline = [(float(x), float(y)) for x, y in was.corrected_centerline_um]
        return _distance_to_polyline(point, centerline) > 2.0 * OBSTACLE_HALF_SIDE_UM

    record = next(
        record for record in verified if record.meander_auto_plan is not None and far_enough(record)
    )
    x, y = _point_only_the_meander_reaches(record, before[record.net_name])
    h = OBSTACLE_HALF_SIDE_UM
    with_obstacle = kwargs["unrouted_layout"].dup()
    with_obstacle.add_polygon(
        [(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)], layer=obstacle_layer
    )

    def overlaps_at_the_obstacle(records) -> list[str]:
        result = flow_verification.verify_photonic_routing(
            *args, **{**kwargs, "routed_net_records": records, "unrouted_layout": with_obstacle}
        )
        at_the_obstacle = []
        for issue in result.issues:
            if issue.code != "waveguide_obstacle_overlap":
                continue
            x_min, y_min, x_max, y_max = issue.details["overlap_bbox_um"]
            if x_min <= x + h and x_max >= x - h and y_min <= y + h and y_max >= y - h:
                at_the_obstacle.append(issue.code)
        return at_the_obstacle

    assert overlaps_at_the_obstacle(verified) == ["waveguide_obstacle_overlap"]
    without_the_meander = [
        before[other.net_name] if other is record else other for other in verified
    ]
    assert overlaps_at_the_obstacle(without_the_meander) == []
