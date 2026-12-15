"""The routing session is open while the lengths are matched and closed before a route is drawn.

Until slice R6b the state of a session, and with it the kernel's router,
was a local of `RouteNetsRustSession.run` and gone when the routing
returned. The matching is to route nets again when a requirement has no
room (record 0021), and it can only do that against a kernel that still
holds every committed route.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest
from photonic_router.routing import api as routing_api

from tests.fixtures.flows import run_flow

pytestmark = pytest.mark.e2e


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
