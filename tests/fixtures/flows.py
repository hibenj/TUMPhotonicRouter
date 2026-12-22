"""Run the flow from a test with a few named options."""

from __future__ import annotations

from typing import Any

from gdsfactory.component import Component
from photonic_router.config import RoutingConfig
from photonic_router.flow import route_benchmark
from photonic_router.flow_options import FlowOptions


def run_flow(
    benchmark_name: str, *, config: RoutingConfig | None = None, **names: Any
) -> Component:
    """Route a benchmark with the default flow and the named options.

    `names` are leaf field names of `FlowOptions` (`FlowOptions.from_names`).
    Without a `config` the configuration is the default `RoutingConfig()`.
    A test that hands in a `stats` record wants it filled, so that implies
    `collect_route_stats`.
    """
    if names.get("stats") is not None:
        names["collect_route_stats"] = True
    return route_benchmark(
        config if config is not None else RoutingConfig(),
        FlowOptions.from_names(benchmark_name=benchmark_name, **names),
    )


#: what a run with nets says when its routing ran no photonic verification
NOT_VERIFIED = "the photonic verification did not run"
#: what a run says when electrical routing was asked for and a fake stood in for it
NOT_WIRED = "electrical routing was asked for and its verification did not pass"


def leave_out_of_the_verdict(monkeypatch: Any, *parts: str) -> None:
    """For a test whose fake routing leaves a part of the run out.

    A run with nets whose routing ran no photonic verification is `ok=no`,
    and `route_benchmark` ends with `RunNotInOrderError` (decision record
    0006). A test that is about something else names the parts its fake
    leaves out (`NOT_VERIFIED`, `NOT_WIRED`); every other part still
    decides the verdict of its run. The verdict itself is tested in
    `tests/test_flow_summary_line.py` and `tests/test_run_exit_code.py`.
    """
    from photonic_router import run_result

    judge = run_result.parts_not_in_order
    monkeypatch.setattr(
        run_result, "parts_not_in_order", lambda stats: [p for p in judge(stats) if p not in parts]
    )


def leave_the_written_file_unchecked(monkeypatch: Any) -> None:
    """For a test whose fake routing writes no file a layout could be read from.

    Every run that writes a GDS reads it back and checks the circuit in it
    (decision record 0023); a fake layout whose `write_gds` writes nothing,
    or a fake schematic without nets, leaves that check nothing to read,
    and the run would end `ok=no` for it. Such a test is about another
    stage. A test that routes, or whose layout writes a real file, must
    never use this: there the check is part of what the run is. The step
    itself is tested in
    `tests/test_gds_connectivity_in_a_run.py` and
    `tests/e2e/test_gds_connectivity_flow.py`.
    """
    from photonic_router import flow
    from photonic_router.flow_gds_check import WrittenGdsChecks

    monkeypatch.setattr(flow, "check_written_gds", lambda **_step: WrittenGdsChecks())
