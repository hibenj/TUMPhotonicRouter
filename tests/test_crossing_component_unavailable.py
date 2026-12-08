"""A run with crossings does not go on without a crossing component (B6-13)."""

from __future__ import annotations

import gdsfactory as gf
import pytest
from photonic_router.crossings import route_rust_crossing_components as components
from photonic_router.crossings.route_rust_crossing_plan import resolve_crossing_half_size_cells
from photonic_router.records.crossing_plan_info import CrossingPlanInfo


def _no_crossing(*_args: object, **_kwargs: object) -> gf.Component:
    raise ValueError("no crossing in this PDK")


def test_a_crossing_component_that_cannot_be_built_is_an_error(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    with pytest.raises(RuntimeError, match=r"the crossing component cannot be built"):
        components.crossing_component_bbox_size_um()


def test_the_half_size_is_not_zero_for_a_missing_component(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    with pytest.raises(RuntimeError, match=r"the crossing component cannot be built"):
        resolve_crossing_half_size_cells(
            requested_half_size_cells=0,
            enable_crossings=True,
            grid_size_um=2.0,
            clearance_um=0.0,
        )


def test_a_given_half_size_needs_no_component(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    half_size, info = resolve_crossing_half_size_cells(
        requested_half_size_cells=3,
        enable_crossings=True,
        grid_size_um=2.0,
        clearance_um=0.0,
    )

    assert half_size == 3
    assert info["derived_from_component"] is False


def test_the_realization_does_not_go_on_without_a_component(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)
    info = CrossingPlanInfo.from_dict({"enabled": True, "realized_intersections": []})

    with pytest.raises(RuntimeError, match=r"the crossing component cannot be built"):
        components.place_realized_crossing_components(gf.Component("no_component"), info)


def test_a_component_without_a_box_is_refused_by_the_plan_and_by_the_realization(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(components, "_bbox_size_um", lambda _component: None)
    info = CrossingPlanInfo.from_dict({"enabled": True, "realized_intersections": []})

    with pytest.raises(RuntimeError, match=r"has no usable bounding box"):
        components.crossing_component_bbox_size_um()
    with pytest.raises(RuntimeError, match=r"has no usable bounding box"):
        components.place_realized_crossing_components(gf.Component("no_box"), info)
