"""Path-length matching through the flow, with the routing, planning and
realization stages monkeypatched: `route_match_and_realize` on a lifted
sub-bump group and on an unrealized one, and the flow flag that enables
matching."""

from __future__ import annotations

from dataclasses import replace
from typing import Any, cast

import pytest
from gdsfactory.component import Component
from photonic_router import flow as routing_flow
from photonic_router import flow_optical
from photonic_router.plm.matching_failure import MatchingFailedError
from photonic_router.plm.path_length_graph import MissingLengthRequirement
from photonic_router.records.route_keys import PortRef, RoutedEdgeKey
from photonic_router.records.route_types import (
    MeanderCandidateRequest,
    MeanderEdgeReport,
    MeanderInsertionReport,
    MeanderNetRoom,
    MeanderRoomReport,
    RoutedNetRecord,
    RouteRustPipelineResult,
    RustRouteDebugArtifacts,
)
from photonic_router.routing import api as routing_api
from photonic_router.routing.api import route_match_and_realize
from photonic_router.routing.options import CircuitMetadata, MatchingOptions

from tests.fixtures.circuits import circuit_of
from tests.fixtures.flows import (
    NOT_VERIFIED,
    leave_out_of_the_verdict,
    leave_the_written_file_unchecked,
    run_flow,
)
from tests.fixtures.path_length import (
    FakeLayout,
    meander_report,
    schematic_from_links,
)
from tests.fixtures.sessions import session_stand_in
from tests.fixtures.synthetic_layouts import (
    path_length_schematic,
)


def test_route_match_and_realize_plans_lifted_sub_bump_group(monkeypatch):
    schematic = path_length_schematic()
    short_edge = RoutedEdgeKey(
        net_name="gc0_to_mmi_in1",
        source=PortRef(instance="gc_0", port="o1"),
        target=PortRef(instance="mmi_0", port="o2"),
    )
    long_edge = RoutedEdgeKey(
        net_name="gc1_to_mmi_in2",
        source=PortRef(instance="gc_1", port="o1"),
        target=PortRef(instance="mmi_0", port="o1"),
    )
    records = [
        RoutedNetRecord(
            net_name=short_edge.net_name,
            source=short_edge.source,
            target=short_edge.target,
            route_obj=object(),
            total_length_um=99.5,
        ),
        RoutedNetRecord(
            net_name=long_edge.net_name,
            source=long_edge.source,
            target=long_edge.target,
            route_obj=object(),
            total_length_um=100.0,
        ),
        RoutedNetRecord(
            net_name="mmi_out1_to_gc2",
            source=PortRef(instance="mmi_0", port="o3"),
            target=PortRef(instance="gc_2", port="o1"),
            route_obj=object(),
            total_length_um=60.0,
        ),
        RoutedNetRecord(
            net_name="mmi_out2_to_gc3",
            source=PortRef(instance="mmi_0", port="o4"),
            target=PortRef(instance="gc_3", port="o1"),
            route_obj=object(),
            total_length_um=60.0,
        ),
    ]
    routed_layout = Component(name="lifted_pipeline")
    captured: dict[str, object] = {}
    events: list[str] = []

    monkeypatch.setattr(
        routing_api,
        "RouteNetsRustSession",
        session_stand_in(
            routed_layout,
            RustRouteDebugArtifacts(
                obstacle_svg=None,
                route_svgs=[],
                routed_net_records=records,
                realization_grid_spec=(200, 200, 1.0, 0.0, 0.0),
                realization_bend_radius_cells=4,
            ),
            events,
        ),
    )

    class _ObstacleMap:
        blocked_cells: tuple[tuple[int, int], ...] = ((5, 5),)
        # the keep-out outside the routable box: here two cells of the grid's first row
        chip_boundary_rects: tuple[tuple[int, int, int, int], ...] = ((0, 0, 1, 0),)

    monkeypatch.setattr(
        routing_api,
        "build_static_obstacle_map",
        lambda *args, **kwargs: _ObstacleMap(),
    )

    def _fake_meander_planner(
        routed_net_records: list[RoutedNetRecord],
        requirements: list[MissingLengthRequirement],
        **_kwargs: object,
    ) -> tuple[list[RoutedNetRecord], MeanderInsertionReport]:
        required_by_edge = {req.edge_key: req.missing_length_um for req in requirements}
        assert required_by_edge[short_edge] == pytest.approx(25.5)
        assert required_by_edge[long_edge] == pytest.approx(25.0)
        captured["planner_requirements"] = requirements
        captured["planning_space"] = _kwargs["space"]
        events.append("matching")
        # a matched record holds its meander: its length is the routed
        # length and the extra length
        updated = [
            replace(
                record,
                total_length_um=record.total_length_um
                + required_by_edge[
                    RoutedEdgeKey(
                        net_name=record.net_name, source=record.source, target=record.target
                    )
                ],
                meander_auto_plan={
                    "requested_extra_length_um": required_by_edge[
                        RoutedEdgeKey(
                            net_name=record.net_name,
                            source=record.source,
                            target=record.target,
                        )
                    ],
                },
            )
            if RoutedEdgeKey(
                net_name=record.net_name,
                source=record.source,
                target=record.target,
            )
            in required_by_edge
            else record
            for record in routed_net_records
        ]
        return updated, meander_report(
            [
                MeanderEdgeReport(
                    edge=short_edge,
                    requested_extra_length_um=25.5,
                    status="planned",
                    inserted_extra_length_um=25.5,
                    physical_inserted_extra_length_um=25.5,
                    planned_edges=(short_edge,),
                ),
                MeanderEdgeReport(
                    edge=long_edge,
                    requested_extra_length_um=25.0,
                    status="planned",
                    inserted_extra_length_um=25.0,
                    physical_inserted_extra_length_um=25.0,
                    planned_edges=(long_edge,),
                ),
            ],
            realized={short_edge: 25.5, long_edge: 25.0},
        )

    monkeypatch.setattr(
        routing_api,
        "minimum_four_bend_extra_length_um",
        lambda **_kwargs: 25.0,
    )
    monkeypatch.setattr(
        routing_api,
        "analyze_meander_insertion_for_requirements",
        _fake_meander_planner,
    )
    monkeypatch.setattr(
        routing_api,
        "realize_routed_net_records",
        lambda _layout, routed_net_records, **_kwargs: (
            events.append("realization"),
            captured.update(realized_records=routed_net_records),
        ),
    )

    result = route_match_and_realize(
        Component(name="unrouted_lifted_pipeline_pass"),
        schematic,
        matching=MatchingOptions(enable_path_length_matching=True),
        metadata=CircuitMetadata(
            node_types={
                "gc_0": "input",
                "gc_1": "input",
                "mmi_0": "gate",
                "gc_2": "output",
                "gc_3": "output",
            },
            internal_delays_um={},
        ),
    )

    # The session is open while the lengths are matched and closed before a route is drawn.
    assert events == ["run", "matching", "close", "realization"]
    analysis_info = cast(dict[str, object], result.path_length_analysis_info)
    requirements_info = cast(list[dict[str, object]], result.meander_requirements_info)
    diagnostics = cast(
        list[dict[str, object]],
        analysis_info["matching_group_diagnostics"],
    )
    acceptance = cast(dict[str, object], analysis_info["path_length_acceptance"])
    # without a kernel handle the planner's static cells are the map's blocked
    # cells and the cells of the keep-out outside the routable box
    planning_space = cast(Any, captured["planning_space"])
    assert planning_space.static_blocked_cell_handle is None
    assert planning_space.static_blocked_cells == {(5, 5), (0, 0), (1, 0)}
    realized_records = cast(list[RoutedNetRecord], captured["realized_records"])
    realized_by_edge = {
        RoutedEdgeKey(
            net_name=record.net_name,
            source=record.source,
            target=record.target,
        ): record
        for record in realized_records
    }

    assert len(requirements_info) == 2
    assert analysis_info["minimum_insertable_extra_length_um"] == pytest.approx(25.0)
    assert diagnostics[0]["target_lift_um"] == pytest.approx(25.0)
    assert diagnostics[0]["max_physical_residual_um"] == pytest.approx(0.0)
    assert diagnostics[0]["max_disregarded_residual_um"] == pytest.approx(0.0)
    assert diagnostics[0]["within_tolerance"] is True
    assert acceptance["passed"] is True
    assert acceptance["failed_edge_count"] == 0
    assert diagnostics[0]["edges_requiring_meander"] == 2
    assert realized_by_edge[short_edge].meander_auto_plan is not None
    assert realized_by_edge[long_edge].meander_auto_plan is not None
    assert cast(dict[str, object], realized_by_edge[short_edge].meander_auto_plan)[
        "requested_extra_length_um"
    ] == pytest.approx(25.5)
    assert cast(dict[str, object], realized_by_edge[long_edge].meander_auto_plan)[
        "requested_extra_length_um"
    ] == pytest.approx(25.0)


def test_route_match_and_realize_rejects_unrealized_lifted_plm(monkeypatch):
    schematic = path_length_schematic()
    short_edge = RoutedEdgeKey(
        net_name="gc0_to_mmi_in1",
        source=PortRef(instance="gc_0", port="o1"),
        target=PortRef(instance="mmi_0", port="o2"),
    )
    long_edge = RoutedEdgeKey(
        net_name="gc1_to_mmi_in2",
        source=PortRef(instance="gc_1", port="o1"),
        target=PortRef(instance="mmi_0", port="o1"),
    )
    records = [
        RoutedNetRecord(
            net_name=short_edge.net_name,
            source=short_edge.source,
            target=short_edge.target,
            route_obj=object(),
            total_length_um=99.5,
        ),
        RoutedNetRecord(
            net_name=long_edge.net_name,
            source=long_edge.source,
            target=long_edge.target,
            route_obj=object(),
            total_length_um=100.0,
        ),
        RoutedNetRecord(
            net_name="mmi_out1_to_gc2",
            source=PortRef(instance="mmi_0", port="o3"),
            target=PortRef(instance="gc_2", port="o1"),
            route_obj=object(),
            total_length_um=60.0,
        ),
        RoutedNetRecord(
            net_name="mmi_out2_to_gc3",
            source=PortRef(instance="mmi_0", port="o4"),
            target=PortRef(instance="gc_3", port="o1"),
            route_obj=object(),
            total_length_um=60.0,
        ),
    ]
    captured: dict[str, object] = {"realized": False}
    planned: list[MeanderInsertionReport] = []
    events: list[str] = []

    monkeypatch.setattr(
        routing_api,
        "RouteNetsRustSession",
        session_stand_in(
            Component(name="failed_lifted_pipeline"),
            RustRouteDebugArtifacts(
                obstacle_svg=None,
                route_svgs=[],
                routed_net_records=records,
                realization_grid_spec=(200, 200, 1.0, 0.0, 0.0),
                realization_bend_radius_cells=4,
            ),
            events,
        ),
    )

    class _ObstacleMap:
        blocked_cells: tuple[tuple[int, int], ...] = ()
        chip_boundary_rects: tuple[tuple[int, int, int, int], ...] = ()

    monkeypatch.setattr(
        routing_api,
        "build_static_obstacle_map",
        lambda *args, **kwargs: _ObstacleMap(),
    )

    def _fake_failed_planner(
        _routed_net_records: list[RoutedNetRecord],
        requirements: list[MissingLengthRequirement],
        **_kwargs: object,
    ) -> tuple[list[RoutedNetRecord], MeanderInsertionReport]:
        required_by_edge = {req.edge_key: req.missing_length_um for req in requirements}
        report = meander_report(
            [
                MeanderEdgeReport(
                    edge=edge,
                    requested_extra_length_um=required_by_edge[edge],
                    status="no_candidate",
                    reason="synthetic planning failure",
                    unmatched_length_um=required_by_edge[edge],
                    candidate_requests=(
                        MeanderCandidateRequest(
                            "direct_edge",
                            (edge,),
                            (required_by_edge[edge],),
                            required_by_edge[edge],
                        ),
                    ),
                )
                for edge in (short_edge, long_edge)
            ]
        )
        report.room = MeanderRoomReport(
            narrowest_comb_um=50.0,
            shallowest_comb_depth_um=21.032,
            smallest_comb_extra_um=24.8298,
            max_meander_height_um=20.0,
            nets=tuple(
                MeanderNetRoom(
                    edge=edge,
                    longest_straight_um=32.5,
                    one_comb_extra_um=0.0,
                    one_comb_extra_without_height_limit_um=0.0,
                    strips=(),
                )
                for edge in (short_edge, long_edge)
            ),
        )
        planned.append(report)
        return records, report

    monkeypatch.setattr(
        routing_api,
        "minimum_four_bend_extra_length_um",
        lambda **_kwargs: 25.0,
    )
    monkeypatch.setattr(
        routing_api,
        "analyze_meander_insertion_for_requirements",
        _fake_failed_planner,
    )
    monkeypatch.setattr(
        routing_api,
        "realize_routed_net_records",
        lambda *args, **kwargs: captured.update(realized=True),
    )

    with pytest.raises(MatchingFailedError, match="Path-length matching failed") as exc_info:
        route_match_and_realize(
            Component(name="unrouted_lifted_pipeline_fail"),
            schematic,
            matching=MatchingOptions(enable_path_length_matching=True),
            metadata=CircuitMetadata(
                node_types={
                    "gc_0": "input",
                    "gc_1": "input",
                    "mmi_0": "gate",
                    "gc_2": "output",
                    "gc_3": "output",
                },
                internal_delays_um={},
            ),
        )

    # A matching that fails closes the session too.
    assert events == ["run", "close"]
    failure = exc_info.value
    lines = str(failure).splitlines()
    assert "gc0_to_mmi_in1" in str(failure)
    assert "no_candidate" in str(failure)
    # the groups that are not declared stand on a line of their own, and
    # the room of each requirement without a plan follows
    assert "  Undeclared group(s): mmi_0." in lines
    assert (
        "  - group mmi_0 needs 25.5 um more on gc0_to_mmi_in1; the planner tried 1 way:"
    ) in lines
    assert (
        "        gc0_to_mmi_in1, asked for 25.5 um: no straight is long enough for a comb "
        "(its longest is 32.5 um, the smallest comb replaces 50 um)"
    ) in lines
    assert "  - group mmi_0 needs 25 um more on gc1_to_mmi_in2; the planner tried 1 way:" in lines
    # the planner's own reason stands behind what a user can read and change
    assert not any(line.startswith("    reason=") for line in lines)
    advice = next(index for index, line in enumerate(lines) if "What can be changed" in line)
    assert lines[advice + 2 :] == [
        "  - gc0_to_mmi_in1: synthetic planning failure",
        "  - gc1_to_mmi_in2: synthetic planning failure",
    ]
    # the error carries what the matching found, for the run that reports it
    # (the report after the closing on the grid, with the planner's room)
    assert failure.meander_report.room is planned[0].room
    acceptance = failure.analysis_info["path_length_acceptance"]
    assert isinstance(acceptance, dict) and acceptance["passed"] is False
    assert failure.report_file is None
    # nothing is drawn after a failed acceptance
    assert captured["realized"] is False


def test_main_flow_flag_enables_path_length_matching(monkeypatch):
    schematic = schematic_from_links(
        ["src0", "src1", "gate0"],
        {"n0": {"src0,o1": "gate0,i0"}, "n1": {"src1,o1": "gate0,i1"}},
    )
    captured: dict[str, object] = {}

    monkeypatch.setattr(
        routing_flow,
        "read_circuit",
        lambda _: circuit_of(
            schematic,
            node_types={"src0": "input", "src1": "input", "gate0": "gate"},
            internal_delays_um={},
        ),
    )
    monkeypatch.setattr(routing_flow, "layout_from_schematic", lambda _: FakeLayout())
    leave_out_of_the_verdict(monkeypatch, NOT_VERIFIED)  # the fake routing below verifies nothing
    leave_the_written_file_unchecked(monkeypatch)  # the fake layout writes no file

    def _fake_route_match_and_realize(*args: object, **kwargs: object) -> RouteRustPipelineResult:
        captured.update(kwargs)
        return RouteRustPipelineResult(
            routed_layout=Component(name="dummy_routed"),
            debug_artifacts=RustRouteDebugArtifacts(
                obstacle_svg=None,
                route_svgs=[],
                routed_net_records=[
                    RoutedNetRecord(
                        net_name="n0",
                        source=PortRef(instance="src0", port="o1"),
                        target=PortRef(instance="gate0", port="i0"),
                        route_obj=object(),
                        total_length_um=80.0,
                    ),
                    RoutedNetRecord(
                        net_name="n1",
                        source=PortRef(instance="src1", port="o1"),
                        target=PortRef(instance="gate0", port="i1"),
                        route_obj=object(),
                        total_length_um=100.0,
                    ),
                ],
                # None (not a real grid spec) deliberately opts this test out of
                # python/photonic_router/flow_verification.py's verify_and_attach_photonic_reports
                # gate (`if not routed_records or realization_grid_spec is None:
                # return`) -- that gate is unconditional final-geometry
                # verification unrelated to path-length matching, and this
                # test's fake RoutedNetRecords use bare `object()` route_obj
                # placeholders that a real PyO3 realization call cannot accept.
                # This test only cares about the PLM-specific layout.info
                # fields populated independently of that gate.
                realization_grid_spec=None,
            ),
            path_length_analysis_info={"requirements": [{}]},
            meander_requirements_info=[{"edge": {"net_name": "n0"}, "missing_length_um": 20.0}],
        )

    monkeypatch.setattr(
        flow_optical,
        "route_match_and_realize",
        _fake_route_match_and_realize,
    )

    layout = run_flow(
        "DUMMY",
        enable_path_length_matching=True,
        path_length_match_outputs=True,
    )

    assert captured["matching"].path_length_match_outputs is True
    assert "path_length_analysis" in layout.info
    assert "meander_requirements" in layout.info
    assert len(layout.info["meander_requirements"]) == 1


def test_main_flow_matching_uses_record_lengths(monkeypatch):
    schematic = schematic_from_links(
        ["src0", "src1", "gate0"],
        {"n0": {"src0,o1": "gate0,i0"}, "n1": {"src1,o1": "gate0,i1"}},
    )

    monkeypatch.setattr(
        routing_flow,
        "read_circuit",
        lambda _: circuit_of(
            schematic,
            node_types={"src0": "input", "src1": "input", "gate0": "gate"},
            internal_delays_um={},
        ),
    )
    monkeypatch.setattr(routing_flow, "layout_from_schematic", lambda _: FakeLayout("dummy"))
    leave_out_of_the_verdict(monkeypatch, NOT_VERIFIED)  # the fake routing below verifies nothing
    leave_the_written_file_unchecked(monkeypatch)  # the fake layout writes no file
    monkeypatch.setattr(
        flow_optical,
        "route_match_and_realize",
        lambda *args, **kwargs: RouteRustPipelineResult(
            routed_layout=Component(name="dummy"),
            debug_artifacts=RustRouteDebugArtifacts(
                obstacle_svg=None,
                route_svgs=[],
                routed_net_records=[],
                realization_grid_spec=(10, 10, 0.5, 0.0, 0.0),
            ),
            path_length_analysis_info={"requirements": [{}]},
            meander_requirements_info=[{"edge": {"net_name": "n0"}, "missing_length_um": 20.0}],
        ),
    )

    layout = run_flow("DUMMY", enable_path_length_matching=True)
    assert len(layout.info["meander_requirements"]) == 1
    assert layout.info["meander_requirements"][0]["edge"]["net_name"] == "n0"
