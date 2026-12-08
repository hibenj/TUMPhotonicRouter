"""A run with crossings does not go on without a crossing component (B6-13)."""

from __future__ import annotations

import gdsfactory as gf
import pytest
from photonic_router.crossings import route_rust_crossing_components as components
from photonic_router.crossings.route_rust_crossing_plan import resolve_crossing_half_size_cells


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
