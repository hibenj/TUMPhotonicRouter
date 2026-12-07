"""The crossing-mode vocabulary (`python/photonic_router/crossings/crossing_modes.py`)."""

from __future__ import annotations

import pytest
from photonic_router.crossings.crossing_modes import (
    CROSSING_MODES,
    crossing_mode_from_name,
    is_guided_mode,
    normalize_crossing_mode,
)


def test_only_the_two_modes_exist():
    assert CROSSING_MODES == ("discover", "guided")
    assert [mode for mode in CROSSING_MODES if is_guided_mode(mode)] == ["guided"]


def test_normalize_lower_cases_and_strips_the_two_modes():
    assert normalize_crossing_mode(" Discover ") == "discover"
    assert normalize_crossing_mode("GUIDED") == "guided"


@pytest.mark.parametrize("alias", ["pure", "lidar", "lidar_guided", "lidar-pure", "lidar-guided"])
def test_inside_the_code_only_the_two_names_are_modes(alias):
    """`normalize_crossing_mode` takes no alias: the older names are resolved
    where a caller gives them (`crossing_mode_from_name`), not inside."""

    with pytest.raises(ValueError):
        normalize_crossing_mode(alias)


def test_a_caller_may_give_a_mode_by_its_older_name():
    assert crossing_mode_from_name("lidar-pure") == "discover"
    assert crossing_mode_from_name(" Lidar-Guided ") == "guided"
    assert crossing_mode_from_name("guided") == "guided"
    with pytest.raises(ValueError, match="'discover', 'guided'"):
        crossing_mode_from_name("window")


@pytest.mark.parametrize("removed_mode", ["window", "collision"])
def test_the_removed_modes_are_rejected(removed_mode):
    """`window` and `collision` were removed on 2026-09-24 (Milestone 8 of
    .agent/execplans/2026-09-22-modular-readable-router-restructure.md)."""

    with pytest.raises(ValueError) as excinfo:
        normalize_crossing_mode(removed_mode)
    message = str(excinfo.value)
    assert "'discover'" in message
    assert "'guided'" in message
    assert removed_mode in message
