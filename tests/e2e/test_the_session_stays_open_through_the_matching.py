"""The routing session is open while the lengths are matched and closed before a route is drawn.

Until slice R6b the state of a session, and with it the kernel's router,
was a local of `RouteNetsRustSession.run` and gone when the routing
returned. The matching is to route nets again when a requirement has no
room (record 0021), and it can only do that against a kernel that still
holds every committed route.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
from typing import Any
from uuid import uuid4

import pytest
from gdsfactory.component import Component
from photonic_router.routing import api as routing_api
from photonic_router.routing import obstacle_context, route_jobs, verify_repair
from photonic_router.routing import session as session_module
from photonic_router.static_obstacle_builder import StaticObstacleMapConfig

from tests.fixtures.flows import run_flow
from tests.fixtures.sessions import session_options
from tests.fixtures.synthetic_layouts import (
    GRID_HEIGHT,
    GRID_WIDTH,
    ObstacleMapStandIn,
    port_from_instance,
    three_net_schematic,
)

pytestmark = pytest.mark.e2e

NOT_OPEN = "the routing session is not open"


def _three_nets(monkeypatch: pytest.MonkeyPatch) -> tuple[Component, Any, Any]:
    """The layout, schematic and options of the three-net scenario of `tests.fixtures.sessions`."""
    monkeypatch.setattr(
        obstacle_context,
        "build_static_obstacle_map",
        lambda _component, config=None: ObstacleMapStandIn(),
    )
    monkeypatch.setattr(route_jobs, "get_port_from_instance", port_from_instance)
    options = session_options(
        obstacle_config=StaticObstacleMapConfig(
            obstacle_mode="rasterized_polygons",
            grid_size_um=1.0,
            security_margin_um=0.0,
            clearance_um=0.0,
            port_open_radius_um=0.0,
            die_bbox=(0.0, 0.0, float(GRID_WIDTH), float(GRID_HEIGHT)),
        ),
        route_width_um=0.5,
        allow_45_degree_turns=True,
        bend_radius_um=1.0,
        max_iterations=20_000,
    )
    return Component(f"session_life_{uuid4().hex}"), three_net_schematic(), options


def _watch_the_sessions(monkeypatch: pytest.MonkeyPatch) -> list[Any]:
    """Every session `route_nets_rust` or `route_match_and_realize` builds from now on."""
    sessions: list[Any] = []

    class Watched(session_module.RouteNetsRustSession):
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            super().__init__(*args, **kwargs)
            sessions.append(self)

    monkeypatch.setattr(session_module, "RouteNetsRustSession", Watched)
    monkeypatch.setattr(routing_api, "RouteNetsRustSession", Watched)
    return sessions


def test_route_nets_rust_closes_its_session(monkeypatch: pytest.MonkeyPatch) -> None:
    layout, schematic, options = _three_nets(monkeypatch)
    sessions = _watch_the_sessions(monkeypatch)

    _routed, artifacts = session_module.route_nets_rust(layout, schematic, options)

    (session,) = sessions
    with pytest.raises(RuntimeError, match=NOT_OPEN):
        _ = session.state
    # what the run returned does not need the state
    assert [record.net_name for record in artifacts.routed_net_records] == [
        "net_0",
        "net_1",
        "net_2",
    ]


@pytest.mark.parametrize(
    "entry", [session_module.route_nets_rust, routing_api.route_match_and_realize]
)
def test_a_run_that_raises_leaves_the_session_closed(
    entry: Callable[..., Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    layout, schematic, options = _three_nets(monkeypatch)
    sessions = _watch_the_sessions(monkeypatch)
    held: list[int] = []

    def phase_8_fails(_settings: Any, state: Any, _records: Any) -> Any:
        # the session is open here: it gives out the state the phase was handed
        assert sessions[0].state is state
        held.extend(
            net_id
            for net_id in state.search.bookkeeping.records_by_id
            if state.kernel.router.get_net_cells(int(net_id))
        )
        raise RuntimeError("phase 8 fails for this test")

    monkeypatch.setattr(verify_repair, "repair_and_verify_final_geometry", phase_8_fails)

    with pytest.raises(RuntimeError, match="phase 8 fails for this test"):
        entry(layout, schematic, options)

    (session,) = sessions
    assert len(held) == 3  # the three nets were committed when the run failed
    with pytest.raises(RuntimeError, match=NOT_OPEN):
        _ = session.state


@pytest.mark.parametrize("matching", [True, False])
def test_the_session_holds_the_routes_until_the_matching_ends(
    matching: bool, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    sessions: list[Any] = []
    seen: dict[str, Any] = {}

    def is_open(session: Any) -> bool:
        try:
            return session.state is not None
        except RuntimeError as refused:
            assert "the routing session is not open" in str(refused)
            return False

    class Watched(routing_api.RouteNetsRustSession):
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            super().__init__(*args, **kwargs)
            seen["open_before_the_run"] = is_open(self)
            sessions.append(self)

    match, realize = routing_api._match_path_lengths, routing_api._realize

    def watched_matching(*args: Any, **kwargs: Any) -> Any:
        state = sessions[0].state
        net_ids = list(state.search.bookkeeping.records_by_id)
        seen["nets_the_kernel_holds"] = sum(
            1 for net_id in net_ids if state.kernel.router.get_net_cells(int(net_id))
        )
        seen["recorded_nets"] = len(net_ids)
        return match(*args, **kwargs)

    def watched_realization(*args: Any, **kwargs: Any) -> Any:
        seen["open_at_the_realization"] = is_open(sessions[0])
        return realize(*args, **kwargs)

    monkeypatch.setattr(routing_api, "RouteNetsRustSession", Watched)
    monkeypatch.setattr(routing_api, "_match_path_lengths", watched_matching)
    monkeypatch.setattr(routing_api, "_realize", watched_realization)

    run_flow(
        "heater_s_mod",
        show_unrouted=False,
        show_routed=False,
        show_static_obstacles_svg=False,
        enable_path_length_matching=matching,
        path_length_match_outputs=False,
    )

    assert len(sessions) == 1
    assert seen["open_before_the_run"] is False
    assert seen["open_at_the_realization"] is False
    if matching:
        assert seen["recorded_nets"] == 81
        assert seen["nets_the_kernel_holds"] == 81
