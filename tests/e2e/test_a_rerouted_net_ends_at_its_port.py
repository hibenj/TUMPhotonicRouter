"""A net that is ripped up and routed again ends at its port, as after the first routing.

On `multiportmmi_8x8` 36 nets end at a target fan-out anchor: the search
ends 12 um in front of the port and the anchor's fixed stub is appended to
the record. The detour pass and the crossing repair recorded a rerouted
net without that stub: its record ended at the anchor and named the anchor
as its target, and the verification found nothing because it compared the
record with that. No pinned run reroutes such a net, so the test names one
to the detour pass.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest
from photonic_router.flow_stats import RoutingFlowStats
from photonic_router.records.route_records import center_of_port_um
from photonic_router.routing import detour_pass

from tests.fixtures.flows import run_flow

pytestmark = pytest.mark.e2e


def test_the_detour_pass_gives_a_target_anchored_net_its_stub_again(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    run_the_pass = detour_pass.run_detour_pass
    seen: dict[str, Any] = {}

    def one_named_net(settings: Any, state: Any, routed: Any) -> Any:
        """The pass with its selection replaced: the first target-anchored net, once."""
        net_id = min(state.fanout.anchor_target_net_ids)
        chosen = [[net_id]]
        monkeypatch.setattr(
            detour_pass, "select_detoured_net_ids", lambda *_: chosen.pop() if chosen else []
        )
        seen["before"] = state.search.bookkeeping.records_by_id[net_id]
        refreshed = run_the_pass(settings, state, routed)
        seen["after"] = state.search.bookkeeping.records_by_id[net_id]
        spec = f"{seen['after'].target.instance},{seen['after'].target.port}"
        seen["port_um"] = center_of_port_um(state.endpoints.ports_by_spec[spec][2])
        seen["anchor_um"] = state.fanout.anchor_by_port_spec[spec].center_um
        return refreshed

    monkeypatch.setattr(detour_pass, "run_detour_pass", one_named_net)
    stats = RoutingFlowStats()

    routed = run_flow(
        "multiportmmi_8x8",
        show_unrouted=False,
        show_routed=False,
        show_static_obstacles_svg=False,
        enable_path_length_matching=False,
        path_length_match_outputs=False,
        detour_pass_factor=3.0,
        stats=stats,
    )

    assert stats.detour_pass_reroutes == 1
    before, after = seen["before"], seen["after"]
    assert after is not before
    assert seen["anchor_um"] != seen["port_um"]
    assert after.corrected_centerline_um[-1] == seen["port_um"]
    assert after.target_port_center_um == seen["port_um"]
    # Nothing else moved, so the net finds the route it had.
    assert after.total_length_um == pytest.approx(before.total_length_um)
    assert dict(routed.info["photonic_verification"])["error_count"] == 0
