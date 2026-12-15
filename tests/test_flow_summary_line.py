"""The fixed SUMMARY line every flow run ends with (agents grep it)."""

from __future__ import annotations

import pytest
from photonic_router import flow as routing_flow
from photonic_router.flow_stats import RoutingFlowStats, format_flow_summary_line, run_is_ok

from tests.fixtures.flows import run_flow


def test_summary_line_lists_every_field_and_marks_skipped_stages():
    stats = RoutingFlowStats()
    stats.benchmark_name = "cascade_8_folded"
    stats.net_count = 81
    stats.failed_attempts = 0
    stats.verification_error_count = 0
    stats.verification_warning_count = 0
    stats.path_length_groups = 26
    stats.path_length_groups_over_tolerance = 0
    stats.meander_inserted_um = 23536.447
    stats.electrical_terminal_groups = 21
    stats.electrical_pad_assignments = 22
    stats.electrical_failed_detailed_routes = 0
    stats.electrical_verification_success = True
    stats.total_time_s = 4.94
    stats.path_length_matching_requested = True
    stats.electrical_routing_requested = True

    line = format_flow_summary_line(stats)

    assert line == (
        "SUMMARY benchmark=cascade_8_folded ok=yes nets=81 failed_attempts=0 detours=- "
        "verifier_errors=0 verifier_warnings=0 plm_groups=26 plm_over_tolerance=0 "
        "meander_inserted_um=23536.4 gds_length_errors=- plm_measured_spread_um=- "
        "electrical_heaters=21 electrical_pads=22 "
        "electrical_failed_wires=0 electrical_ok=yes total_s=4.9"
    )
    assert stats.as_dict()["gds_measured_spread_um"] is None


def test_the_check_of_the_written_file_has_two_fields_after_the_meander_length():
    """`-` when the check did not run; the count of its failures and the measured spread else."""
    stats = _a_run_in_order()
    stats.meander_inserted_um = 10.0
    between = " meander_inserted_um=10.0 {} electrical_heaters=- "

    not_run = "gds_length_errors=- plm_measured_spread_um=-"
    assert between.format(not_run) in format_flow_summary_line(stats)

    stats.gds_length_failures = ()
    stats.gds_measured_spread_um = 0.00042212217431369936
    held = "gds_length_errors=0 plm_measured_spread_um=0.000422"
    assert between.format(held) in format_flow_summary_line(stats)
    assert stats.as_dict()["gds_measured_spread_um"] == 0.00042212217431369936

    stats.gds_length_failures = ("net n1: one", "group g: two")
    stats.gds_measured_spread_um = 0.0035
    line = format_flow_summary_line(stats)
    assert between.format("gds_length_errors=2 plm_measured_spread_um=0.003500") in line
    assert " ok=no " in line

    # the check ran and no group is held to the tolerance (all declared unmatched)
    stats.gds_length_failures = ()
    stats.gds_measured_spread_um = None
    assert between.format("gds_length_errors=0 plm_measured_spread_um=-") in (
        format_flow_summary_line(stats)
    )


def _a_run_in_order() -> RoutingFlowStats:
    """A run that was asked for everything and where everything is in order."""
    stats = RoutingFlowStats()
    stats.benchmark_name = "x"
    stats.net_count = 81
    stats.verification_error_count = 0
    stats.path_length_matching_requested = True
    stats.path_length_groups = 3
    stats.path_length_groups_over_tolerance = 0
    stats.electrical_routing_requested = True
    stats.electrical_verification_success = True
    return stats


def test_the_verdict_is_yes_when_every_part_asked_for_is_in_order():
    stats = _a_run_in_order()

    assert run_is_ok(stats)
    assert " ok=yes " in format_flow_summary_line(stats)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("run_failed", True),  # the run ended by an error
        ("verification_error_count", 2),  # the photonic verification counted errors
        ("verification_error_count", None),  # the photonic verification did not run
        ("path_length_groups", None),  # matching was asked for and did not finish
        ("electrical_verification_success", False),  # a heater is not wired
        (
            "electrical_verification_success",
            None,
        ),  # electrical routing was asked for and did not run
    ],
)
def test_the_verdict_is_no_when_one_part_is_not_in_order(field, value):
    stats = _a_run_in_order()
    setattr(stats, field, value)

    assert not run_is_ok(stats)
    assert " ok=no " in format_flow_summary_line(stats)


def test_a_part_that_was_not_asked_for_does_not_enter_the_verdict():
    stats = RoutingFlowStats()
    stats.verification_error_count = 0

    assert run_is_ok(stats)  # neither matching nor electrical routing asked for


def test_a_run_without_a_net_is_in_order_when_nothing_was_asked_for():
    """Nothing was routed, so nothing was verified, and nothing is wrong
    (owner, 2026-12-02): the test cases of the electrical suite through the
    optical flow."""
    stats = RoutingFlowStats()
    stats.benchmark_name = "heater_lanes_20"

    assert stats.net_count == 0 and stats.verification_error_count is None
    assert run_is_ok(stats)


def test_a_group_declared_unmatched_does_not_make_the_run_bad():
    """Decision record 0006: it is counted and shown, and the run passed the acceptance."""
    stats = _a_run_in_order()
    stats.path_length_groups_over_tolerance = 4

    assert run_is_ok(stats)
    assert "plm_over_tolerance=4" in format_flow_summary_line(stats)


def test_failed_attempts_print_a_dash_without_per_route_collection():
    """``populate_route_stats`` copies the failure count from the timing
    buckets, which are empty unless per-route collection ran; then the line
    says ``-``, not a guessed 0 (merge review 2026-10-05)."""

    import gdsfactory as gf
    from photonic_router.flow_stats import populate_route_stats
    from photonic_router.records.route_types import (
        RouteRustPipelineResult,
        RouteSearchSummary,
        RustRouteDebugArtifacts,
    )

    def populated(attempts: int, failures: int) -> RoutingFlowStats:
        stats = RoutingFlowStats()
        stats.benchmark_name = "x"
        stats.net_count = 128
        artifacts = RustRouteDebugArtifacts(
            obstacle_svg=None,
            route_svgs=[],
            route_search_summary=RouteSearchSummary(
                route_attempts=attempts, failed_attempts=failures
            ),
        )
        populate_route_stats(
            stats,
            route_result=RouteRustPipelineResult(
                routed_layout=gf.Component(), debug_artifacts=artifacts
            ),
            debug_artifacts=artifacts,
            route_summary=artifacts.route_search_summary,
            route_attempt_records=[],
            route_time_s=0.0,
        )
        return stats

    assert "failed_attempts=- " in format_flow_summary_line(populated(0, 0))
    assert "failed_attempts=4 " in format_flow_summary_line(populated(132, 4))


def test_every_search_counter_and_time_reaches_the_stats():
    """``populate_route_stats`` copies the counters and times by name: every
    listed name is a field on both sides, and each value arrives (the times
    converted from microseconds to seconds)."""

    import dataclasses

    import gdsfactory as gf
    from photonic_router import flow_stats
    from photonic_router.records.route_types import (
        RouteRustPipelineResult,
        RouteSearchSummary,
        RustRouteDebugArtifacts,
    )

    counters = flow_stats._SUMMARY_COUNTERS
    times = flow_stats._SUMMARY_TIMES
    assert len(counters) == 27 and len(set(counters)) == 27
    assert len(times) == 9 and len(set(times)) == 9
    stats_fields = {field.name for field in dataclasses.fields(RoutingFlowStats)}
    summary_fields = {field.name for field in dataclasses.fields(RouteSearchSummary)}
    assert set(counters) <= stats_fields & summary_fields
    assert {f"{name}_s" for name in times} <= stats_fields
    assert {f"{name}_us" for name in times} <= summary_fields

    values = {name: 100 + index for index, name in enumerate(counters)}
    values.update({f"{name}_us": 1_000_000 * (index + 1) for index, name in enumerate(times)})
    summary = RouteSearchSummary(**values)
    artifacts = RustRouteDebugArtifacts(
        obstacle_svg=None, route_svgs=[], route_search_summary=summary
    )
    stats = RoutingFlowStats()
    flow_stats.populate_route_stats(
        stats,
        route_result=RouteRustPipelineResult(
            routed_layout=gf.Component(), debug_artifacts=artifacts
        ),
        debug_artifacts=artifacts,
        route_summary=summary,
        route_attempt_records=[],
        route_time_s=0.0,
    )
    for index, name in enumerate(counters):
        assert getattr(stats, name) == 100 + index, name
    for index, name in enumerate(times):
        assert getattr(stats, f"{name}_s") == float(index + 1), name


def test_summary_line_tells_zero_heaters_from_a_skipped_electrical_stage():
    stats = RoutingFlowStats()
    stats.benchmark_name = "plain"
    stats.net_count = 8
    assert "electrical_heaters=- electrical_pads=- electrical_failed_wires=- " in (
        format_flow_summary_line(stats)
    )
    stats.electrical_terminal_groups = 0
    stats.electrical_pad_assignments = 0
    stats.electrical_failed_detailed_routes = 0
    assert "electrical_heaters=0 electrical_pads=0 electrical_failed_wires=0 " in (
        format_flow_summary_line(stats)
    )


def test_a_failing_run_still_ends_with_the_summary_line(monkeypatch, capsys):
    """``route_benchmark`` prints the footer in a ``finally``: a stage that
    raises leaves the SUMMARY line on stdout with ``-`` for what did not run."""

    monkeypatch.setattr(routing_flow, "_load_benchmark_stage", lambda **kwargs: object())

    def explode(schematic, config, options):
        raise RuntimeError("stage failed")

    monkeypatch.setattr(routing_flow, "route_circuit", explode)
    with pytest.raises(RuntimeError, match="stage failed"):
        run_flow("FAKE_FAILING")
    out = capsys.readouterr().out
    assert "SUMMARY benchmark=FAKE_FAILING" in out
    assert "failed_attempts=- " in out


def test_summary_line_prints_dashes_for_stages_that_did_not_run():
    stats = RoutingFlowStats()
    stats.benchmark_name = "benes_4x4_flat"
    stats.net_count = 8

    line = format_flow_summary_line(stats)

    assert "verifier_errors=- " in line
    assert "plm_groups=- " in line
    assert "gds_length_errors=- plm_measured_spread_um=- " in line
    assert "electrical_heaters=- " in line
    assert "electrical_ok=-" in line
    assert format_flow_summary_line(None) == "SUMMARY stats=off"
