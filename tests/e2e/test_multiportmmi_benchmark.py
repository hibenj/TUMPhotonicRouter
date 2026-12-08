from __future__ import annotations

import pytest
from photonic_router.flow_stats import RoutingFlowStats
from photonic_router.records.layout_from_schematic import layout_from_schematic

from benchmarks.multiportmmi_8x8 import build_schematic
from tests.fixtures.flows import run_flow


def test_multiportmmi_8x8_builds_from_lidar_netlist():
    schematic = build_schematic()

    assert len(schematic.netlist.instances) == 82
    assert len(schematic.placements) == 82
    assert len(schematic.netlist.routes) == 111

    assert schematic.netlist.instances["gc1"].component == "grating_coupler_elliptical_lumerical"
    assert schematic.netlist.instances["mmi0_multiport_0_0"].component == "mmi"
    assert schematic.netlist.instances["mmi0_multiport_0_0"].settings["inputs"] == 6
    assert schematic.netlist.instances["mmi0_multiport_0_0"].settings["outputs"] == 6

    placement = schematic.placements["mmi0_multiport_0_0"]
    assert placement.x == 1263.8
    assert placement.y == 685.0
    assert placement.port == "sw"

    assert schematic.netlist.routes["n_31"].links == {
        "mmi0_multiport_0_0,o12": "mmi0_ps_array_1_heater_4,o1"
    }


def test_multiportmmi_8x8_unrouted_layout_instantiates():
    schematic = build_schematic()
    layout = layout_from_schematic(schematic)

    assert len(layout.insts) == 82
    bbox = layout.dbbox()
    assert bbox.right > 4300
    assert bbox.top > 1100


@pytest.mark.parametrize(
    (
        "enable_crossings",
        "crossing_mode",
        "expected_route_attempts",
        "expected_failed_attempts",
        "expected_repair_count",
    ),
    [
        (False, "discover", 31, 0, 0),
        # With crossings on, the pinned counts are the same as with crossings
        # off: 31 attempts, 0 failures, 0 repairs. A clean result of the
        # collision-crossing search with zero crossing events is accepted on
        # the main routing path (owner decision of 2026-09-02,
        # `accept_clean_zero_event` in `try_route_with_collision_crossings`),
        # so every net through the first-mmi fanin boundary routes on its
        # first attempt.
        (True, "discover", 31, 0, 0),
    ],
)
def test_multiportmmi_8x8_routes_cleanly_through_first_mmi_fanin_boundary(
    enable_crossings,
    crossing_mode,
    expected_route_attempts,
    expected_failed_attempts,
    expected_repair_count,
):
    stats = RoutingFlowStats()

    routed = run_flow(
        "multiportmmi_8x8",
        debug_svgs=False,
        show_unrouted=False,
        show_routed=False,
        show_static_obstacles_svg=False,
        debug_timing=False,
        verbose_routes=False,
        enable_path_length_matching=False,
        path_length_match_outputs=False,
        enable_crossings=enable_crossings,
        crossing_mode=crossing_mode,
        debug_stop_after_route_index=31,
        stats=stats,
    )

    photonic_verification = dict(routed.info["photonic_verification"])
    assert photonic_verification["success"] is True
    assert photonic_verification["error_count"] == 0
    assert photonic_verification["debug_stop_after_route_index"] == 31
    assert photonic_verification["routed_record_count"] == 31
    assert stats.route_attempts == expected_route_attempts
    assert stats.failed_attempts == expected_failed_attempts
    assert stats.repair_count == expected_repair_count
