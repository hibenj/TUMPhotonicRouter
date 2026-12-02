"""`photonic_router.logic_checks.router_setup`: each statement finds what it names.

The state is a real one: `heater_single` run through the flow up to the
router setup. Each test breaks one thing in a copy.
"""

from __future__ import annotations

import contextlib
import io
from dataclasses import replace
from types import SimpleNamespace

import pytest
from photonic_router import cli
from photonic_router.logic_checks import count_by_check
from photonic_router.logic_checks.router_setup import check_router_setup
from photonic_router.routing.stage_observer import StopAfterStage, observe_stages

pytestmark = pytest.mark.e2e


@pytest.fixture(scope="module")
def session():
    seen = {}

    def observer(stage: str, settings: object, product: object) -> None:
        if stage == "router_setup":
            seen["session"] = (settings, product)
            raise StopAfterStage

    with (
        pytest.raises(StopAfterStage),
        observe_stages(observer),
        contextlib.redirect_stdout(io.StringIO()),
    ):
        cli.main(["heater_single"])
    return seen["session"]


def _counts(settings, state, **kernel_changes) -> dict[str, int]:
    """The findings with `kernel_changes` applied to a copy of the kernel setup."""
    changed = SimpleNamespace(
        obstacles=state.obstacles, kernel=replace(state.kernel, **kernel_changes)
    )
    return count_by_check(check_router_setup(settings, changed))


def test_the_real_setup_is_sound(session) -> None:
    settings, state = session
    assert state.kernel.radii.bend_radius_cells >= 1
    assert _counts(settings, state) == {}


def test_the_frame_is_the_grid_of_the_obstacle_map(session) -> None:
    settings, state = session
    frame = replace(state.kernel.frame, grid_width=state.kernel.frame.grid_width + 1)
    assert _counts(settings, state, frame=frame) == {"router_setup.frame_not_the_grid": 1}


def test_the_bend_radius_is_rounded_up_and_is_the_kernels(session) -> None:
    settings, state = session
    radii = replace(state.kernel.radii, bend_radius_cells=0)
    assert _counts(settings, state, radii=radii) == {
        "router_setup.bend_radius_below_minimum": 1,
        "router_setup.bend_radius_not_the_kernels": 1,
    }
    larger = replace(state.kernel.radii, bend_radius_cells=state.kernel.radii.bend_radius_cells + 1)
    assert _counts(settings, state, radii=larger) == {"router_setup.bend_radius_not_the_kernels": 1}


def test_the_radii_are_ordered_and_the_keep_out_covers_the_clearance(session) -> None:
    """`heater_single` routes with a clearance of zero, so the test gives it one."""
    settings, state = session
    cell_um = float(state.obstacles.grid.grid_size_um)
    needed_cells = int((float(settings.route_width_um) / 2.0 + 1.0) // cell_um) + 1
    radii = replace(
        state.kernel.radii,
        route_clearance_um=1.0,
        commit_radius_cells=needed_cells,
        core_commit_radius_cells=0,
        block_radius_cells=needed_cells,
    )
    assert _counts(settings, state, radii=radii) == {}
    above = replace(radii, block_radius_cells=needed_cells + 1)
    assert _counts(settings, state, radii=above) == {"router_setup.radii_not_ordered": 1}
    negative = replace(radii, core_commit_radius_cells=-1)
    assert _counts(settings, state, radii=negative) == {"router_setup.radii_not_ordered": 1}
    thin = replace(radii, commit_radius_cells=0, block_radius_cells=0)
    assert _counts(settings, state, radii=thin) == {"router_setup.keepout_below_clearance": 1}


def test_the_dense_cap_holds_the_grid(session) -> None:
    settings, state = session
    cells = state.kernel.frame.grid_width * state.kernel.frame.grid_height
    small = SimpleNamespace(max_dense_obstacle_cells=cells - 1)
    assert _counts(settings, state, astar_cfg=small) == {"router_setup.dense_cap_below_grid": 1}


def test_a_static_cell_lies_inside_the_grid(session) -> None:
    settings, state = session
    cells = {*state.kernel.static.raw_static_cells, (-1, 0), (0, state.kernel.frame.grid_height)}
    static = replace(state.kernel.static, raw_static_cells=cells)
    assert _counts(settings, state, static=static) == {"router_setup.static_cell_outside_grid": 2}
