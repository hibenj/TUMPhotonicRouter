"""Each test forces one fallback of `photonic_router.records.fallbacks` and sees it counted.

A fallback that no benchmark takes stays in the code when it has a role in
the pipeline, and then a test takes it (`docs/adr/0005-unused-paths-and-dead-code.md`).
"""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
from photonic_router import flow as routing_flow
from photonic_router.config import RoutingConfig
from photonic_router.electrical import (
    ElectricalRoutingConfig,
    bundle_detail_router,
    route_electrical_heaters,
)
from photonic_router.electrical.river_routing import ChannelRoutingResult
from photonic_router.flow_options import FlowOptions
from photonic_router.plm.matching_failure import MatchingFailedError, failed_matching_text
from photonic_router.records import fallbacks
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.records.route_types import (
    MeanderCandidateRequest,
    MeanderEdgeReport,
    MeanderRoomReport,
    RouteTimingBucket,
    edge_key_info,
)
from photonic_router.routing import dispatch, verify_repair
from photonic_router.static_obstacle_builder import load_rust_backend

from tests.fixtures.circuits import circuit_of
from tests.fixtures.path_length import edge_key, meander_report
from tests.fixtures.sessions import pipeline_for_test
from tests.fixtures.synthetic_layouts import multi_heater_schematic


def _walled_router(backend: Any, *, fallback_full_grid: bool) -> Any:
    """A 60 x 40 grid with a wall at x = 30 that is open only above y = 35.

    The routing window around a net from (5, 20) to (55, 20) is two cells
    wider than the net's box and does not reach the opening.
    """
    router = backend.PyPhotonicRouter(
        backend.GridSpec(60, 40, 1.0, 0.0, 0.0),
        backend.PrimitiveLibraryConfig(
            grid_size_um=1.0,
            straight_short_cells=1,
            straight_long_cells=4,
            bend_radius_cells=1,
            allow_45_degree_turns=False,
        ),
        backend.AStarConfig(
            max_iterations=200_000,
            require_target_angle=False,
            use_routing_window=True,
            routing_window_min_margin_cells=2,
            routing_window_scale=0.05,
            routing_window_max_expansions=0,
            routing_window_fallback_full_grid=fallback_full_grid,
            heuristic_mode="distance",
        ),
        backend.RouterConfig(),
    )
    router.add_static_cells([(30, y) for y in range(36)])
    return router


def test_the_full_grid_search_routes_what_the_window_cannot() -> None:
    backend = load_rust_backend()
    assert backend is not None
    source, target = backend.State(5, 20, 0), backend.State(55, 20, 0)

    with pytest.raises(RuntimeError, match="No route found"):
        _walled_router(backend, fallback_full_grid=False).route_single_net(source, target)

    route = _walled_router(backend, fallback_full_grid=True).route_single_net(source, target)
    assert route.used_full_grid_fallback
    assert max(y for _, y in route.compressed_waypoints) >= 36

    bucket = RouteTimingBucket()
    bucket.record_route(0.0, route)
    assert bucket.full_grid_fallbacks == 1


@pytest.mark.parametrize("collect_timing", [False, True])
def test_the_dispatch_counts_the_full_grid_search_with_and_without_timing(
    collect_timing: bool,
) -> None:
    """The fallback is counted where the route is taken, not in the timing bucket."""
    backend = load_rust_backend()
    assert backend is not None
    route = _walled_router(backend, fallback_full_grid=True).route_single_net(
        backend.State(5, 20, 0), backend.State(55, 20, 0)
    )
    assert route.used_full_grid_fallback
    job = SimpleNamespace(
        net_id=7, net_name="net_7", route_index=0, inst1="a", port1="o1", inst2="b", port2="o1"
    )
    state = SimpleNamespace(
        run=SimpleNamespace(route_jobs_by_id={7: job}, collect_timing=collect_timing),
        obstacles=SimpleNamespace(debug_path=None),
        search=SimpleNamespace(timing_buckets={}, attempt_records=[]),
    )
    settings = SimpleNamespace(debug_route_indices=None, collect_attempt_diagnostics=False)
    attempts = [
        {"net_id": 7, "route": route, "failed": False, "bucket_name": "normal_route"},
        {"net_id": 7, "route": None, "failed": True, "bucket_name": "normal_route"},
    ]
    fallbacks.reset()

    dispatch._record_batch_attempts(settings, state, attempts, 0.0)  # type: ignore[arg-type]

    assert fallbacks.taken() == {"routing.full_grid_search": 1}


def test_the_full_grid_search_routes_a_pad_wire_the_channel_router_did_not_place(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """One wire is withheld from the channel router's result; the fallback routes it."""
    schematic = multi_heater_schematic()
    layout = layout_from_schematic(schematic)
    route_as_channels = bundle_detail_router.route_bundles_as_channels

    def withhold_the_first_wire(*args: Any, **kwargs: Any) -> ChannelRoutingResult:
        result = route_as_channels(*args, **kwargs)
        (member, _centerline, _shape), *placed = result.placed
        return ChannelRoutingResult(
            placed=tuple(placed),
            unplaced=(*result.unplaced, (member, "withheld by the test")),
        )

    monkeypatch.setattr(bundle_detail_router, "route_bundles_as_channels", withhold_the_first_wire)
    fallbacks.reset()

    result = route_electrical_heaters(layout, schematic, ElectricalRoutingConfig())

    assert fallbacks.taken() == {"electrical.pad_wire_full_grid": 1}
    detailed = result.detailed_bundle_routes
    assert detailed is not None
    assert [route.construction for route in detailed.routes].count("fallback") == 1
    assert detailed.failed_routes == ()
    assert list(detailed.bundle_fallback_reasons.values()) == ["withheld by the test"]
    assert result.verification is not None
    assert result.verification.error_count == 0


def test_the_final_crossing_repair_rips_up_and_reroutes_the_nets_of_an_illegal_crossing(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The first verification reports one illegal crossing; the repair reroutes its two nets.

    The kernel produces no illegal crossing on this scenario (three parallel
    nets), so the first report is made up: a crossing of `net_0` and `net_1`
    that is not perpendicular, at a cell neither net needs. Everything after
    it is the real repair: the keep-out, the rip-up, the negotiated reroute,
    the endpoint correction and the second verification, which finds
    nothing.
    """
    pipeline = pipeline_for_test(monkeypatch, enable_crossings=True, crossing_loss=1.0)
    records = pipeline.through(7).routed_net_records
    state = pipeline.state
    verify = verify_repair._refresh_realized_crossing_verification
    verifications: list[list[dict[str, object]]] = []

    def one_made_up_crossing_first(settings: Any, session_state: Any) -> list[dict[str, object]]:
        found = verify(settings, session_state)
        if not verifications:
            found = [
                {
                    "net_id_a": records[0].net_id,
                    "net_id_b": records[1].net_id,
                    "net_name_a": records[0].net_name,
                    "net_name_b": records[1].net_name,
                    "reason": "not_perpendicular",
                    "grid_cell": (15, 16),
                }
            ]
        verifications.append(found)
        return found

    monkeypatch.setattr(
        verify_repair, "_refresh_realized_crossing_verification", one_made_up_crossing_first
    )
    fallbacks.reset()

    verified = verify_repair.repair_and_verify_final_geometry(pipeline.settings, state, records)

    assert fallbacks.taken() == {"routing.final_crossing_repair": 1}
    assert len(verifications) == 2 and verifications[1] == []
    assert verified.illegal_realized_crossings == []
    assert [record.net_name for record in verified.routed_net_records] == [
        record.net_name for record in records
    ]
    attempts = state.crossing_plan_info.final_crossing_repair_attempts
    assert attempts is not None and len(attempts) == 1
    assert attempts[0]["status"] == "routed"
    assert attempts[0]["repair_net_ids"] == [records[1].net_id, records[0].net_id]
    assert attempts[0]["routed_net_ids"] == attempts[0]["repair_net_ids"]


def test_a_repair_round_that_rips_up_nothing_is_not_counted(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """With crossings off the repair has nothing to do; the illegal crossing is handed on."""
    pipeline = pipeline_for_test(monkeypatch)
    records = pipeline.through(7).routed_net_records
    made_up = [{"net_id_a": 1, "net_id_b": 2, "reason": "not_perpendicular", "grid_cell": (15, 16)}]
    monkeypatch.setattr(
        verify_repair, "_refresh_realized_crossing_verification", lambda _settings, _state: made_up
    )
    fallbacks.reset()

    verified = verify_repair.repair_and_verify_final_geometry(
        pipeline.settings, pipeline.state, records
    )

    assert fallbacks.taken() == {}
    assert verified.illegal_realized_crossings == made_up


def test_a_failed_matching_keeps_its_text_when_the_room_cannot_be_put_into_words() -> None:
    """A candidate with two nets and one asked length cannot be worded; the
    text of the failure holds one line in place of the room."""
    own = edge_key("own", "src0,o1", "gate0,i0")
    other = edge_key("other", "src1,o1", "src0,i0")
    report = meander_report(
        [
            MeanderEdgeReport(
                edge=own,
                requested_extra_length_um=30.0,
                status="no_candidate",
                unmatched_length_um=30.0,
                candidate_requests=(
                    MeanderCandidateRequest("direct_edge", (own, other), (30.0,), 30.0),
                ),
            )
        ]
    )
    report.room = MeanderRoomReport(
        narrowest_comb_um=50.0,
        shallowest_comb_depth_um=21.032,
        smallest_comb_extra_um=24.8298,
        max_meander_height_um=80.0,
        nets=(),
    )
    fallbacks.reset()

    text = failed_matching_text(
        "Path-length matching failed: x",
        ["gate0"],
        report,
        {"failed_groups": [{"node_name": "gate0", "failures": [{"edge": edge_key_info(own)}]}]},
    )

    assert fallbacks.taken() == {"plm.failure_room_not_worded": 1}
    assert text.splitlines()[:2] == [
        "Path-length matching failed: x",
        "  Undeclared group(s): gate0.",
    ]
    fallbacks.reset()


def test_a_failed_matching_ends_the_run_when_its_report_raises(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The run ends by the failure of the matching, not by the error of its report."""
    monkeypatch.chdir(tmp_path)
    failure = MatchingFailedError(
        "Path-length matching failed: x", analysis_info={}, meander_report=meander_report([])
    )

    def fails(*_arguments: object) -> None:
        raise failure

    def no_report(**_arguments: object) -> None:
        raise TypeError("the report of this test cannot be written")

    monkeypatch.setattr(routing_flow, "_route_circuit", fails)
    monkeypatch.setattr(routing_flow, "report_failed_path_length_matching", no_report)
    fallbacks.reset()

    with pytest.raises(MatchingFailedError) as raised:
        routing_flow.route_circuit(
            circuit_of(None),
            RoutingConfig(),
            FlowOptions.from_names(benchmark_name="X", enable_path_length_matching=True),
        )

    assert raised.value is failure
    assert fallbacks.taken() == {"plm.failure_not_reported": 1}
    fallbacks.reset()
