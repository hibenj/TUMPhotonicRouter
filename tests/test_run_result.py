"""The result of a run as one value (`photonic_router.run_result`).

One sorting says how a run ended, for the value a caller from Python gets
and for the exit code of the program (decision record 0022); the verdict
of the value is the field `ok=` of the SUMMARY line (decision record 0006).
"""

from __future__ import annotations

import dataclasses
from pathlib import Path

import photonic_router
import pytest
from photonic_router import cli
from photonic_router import flow as routing_flow
from photonic_router.circuit_error import CircuitContentError, CircuitError
from photonic_router.config import RoutingConfig
from photonic_router.flow_options import FlowOptions
from photonic_router.flow_stats import RoutingFlowStats, format_flow_summary_line
from photonic_router.flow_verification import ResultRefusedError
from photonic_router.plm.matching_failure import MatchingFailedError
from photonic_router.routing.dispatch import NoRoomAtChipEdgeError, NoRouteError
from photonic_router.run_result import (
    RunEnd,
    RunNotInOrderError,
    RunResult,
    end_of_error,
    result_of_run,
)

from tests.fixtures.circuits import circuit_of
from tests.fixtures.path_length import FakeLayout, schematic_from_links
from tests.test_route_file import _CIRCUIT


def _run(monkeypatch, route_circuit) -> RunResult:
    """`run_benchmark` on a two-net schematic whose routing is `route_circuit`."""
    schematic = schematic_from_links(
        ["a", "b", "c"], {"n0": {"a,o1": "c,i0"}, "n1": {"b,o1": "c,i1"}}
    )
    monkeypatch.setattr(routing_flow, "read_circuit", lambda _: circuit_of(schematic))
    monkeypatch.setattr(routing_flow, "layout_from_schematic", lambda _: FakeLayout())
    monkeypatch.setattr(routing_flow, "route_circuit", route_circuit)
    return routing_flow.run_benchmark(RoutingConfig(), FlowOptions.from_names(benchmark_name="x"))


def _in_order(_circuit, _config, options):
    options.stats.stats.verification_error_count = 0
    options.stats.stats.gds_file = Path("build/routed_x.gds")
    return FakeLayout("routed")


def test_a_run_in_order_gives_its_layout_its_file_and_the_verdict(monkeypatch, capsys):
    result = _run(monkeypatch, _in_order)

    assert result.ok and result.end is RunEnd.IN_ORDER
    assert result.name == "x"
    assert result.not_in_order == () and result.error is None
    assert isinstance(result.layout, FakeLayout)
    assert result.layout_or_raise() is result.layout
    assert result.gds_file == Path("build/routed_x.gds")
    assert result.summary["ok"] == "yes" and result.summary["nets"] == "2"


def test_the_summary_line_of_the_result_is_the_line_the_run_printed(monkeypatch, capsys):
    result = _run(monkeypatch, _in_order)

    printed = [line for line in capsys.readouterr().out.splitlines() if line.startswith("SUMMARY")]
    assert printed == [result.summary_line]
    assert list(result.summary)[:3] == ["benchmark", "ok", "nets"]


def test_a_run_that_is_not_in_order_returns_with_its_parts_and_its_layout(monkeypatch):
    """Two nets, and the routing never ran the verification."""
    result = _run(monkeypatch, lambda *_: FakeLayout("routed"))

    assert not result.ok and result.end is RunEnd.NOT_IN_ORDER
    assert result.not_in_order == ("the photonic verification did not run",)
    assert result.summary["ok"] == "no"
    assert result.error is None and isinstance(result.layout, FakeLayout)
    with pytest.raises(RunNotInOrderError, match="x: the run is not in order: the photonic") as e:
        result.layout_or_raise()
    assert e.value.routed_layout is result.layout


@pytest.mark.parametrize(
    ("error", "end"),
    [
        (NoRouteError("No route found for n0"), RunEnd.NO_ROUTE),
        (NoRoomAtChipEdgeError("no room"), RunEnd.NO_ROUTE),
        (CircuitError("the tables have gaps"), RunEnd.WRONG_INPUT),
        (CircuitContentError("a port in two nets"), RunEnd.WRONG_INPUT),
        (ResultRefusedError("refused"), RunEnd.NOT_IN_ORDER),
        (ZeroDivisionError("division by zero"), RunEnd.DEFECT),
    ],
)
def test_a_run_that_ends_by_an_error_returns_with_the_error_and_its_end(monkeypatch, error, end):
    def route(*_):
        raise error

    result = _run(monkeypatch, route)

    assert result.end is end and not result.ok
    assert result.error is error and result.layout is None and result.gds_file is None
    assert "the run ended by an error" in result.not_in_order
    assert result.summary["ok"] == "no"
    with pytest.raises(type(error)) as raised:
        result.layout_or_raise()
    assert raised.value is error


def test_a_collector_used_for_a_second_run_names_no_file_of_the_first(monkeypatch):
    stats = RoutingFlowStats(gds_file=Path("build/routed_earlier.gds"))
    schematic = schematic_from_links(["a", "b"], {"n0": {"a,o1": "b,i0"}})
    monkeypatch.setattr(routing_flow, "read_circuit", lambda _: circuit_of(schematic))
    monkeypatch.setattr(routing_flow, "layout_from_schematic", lambda _: FakeLayout())
    monkeypatch.setattr(routing_flow, "route_circuit", lambda *_: FakeLayout("routed"))

    result = routing_flow.run_benchmark(
        RoutingConfig(), FlowOptions.from_names(benchmark_name="x", stats=stats)
    )

    assert result.gds_file is None


def test_an_interrupt_is_not_put_into_a_result_and_the_summary_line_is_printed(monkeypatch, capsys):
    def route(*_):
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        _run(monkeypatch, route)

    assert " ok=no " in capsys.readouterr().out


def test_the_end_of_a_matching_that_failed_is_not_in_order():
    failure = MatchingFailedError.__new__(MatchingFailedError)

    assert end_of_error(failure) is RunEnd.NOT_IN_ORDER


@pytest.mark.parametrize("end", list(RunEnd))
def test_every_end_has_an_exit_code_and_only_in_order_has_zero(end):
    assert (cli.EXIT_CODE_OF[end] == 0) == (end is RunEnd.IN_ORDER)
    assert len(set(cli.EXIT_CODE_OF.values())) == len(RunEnd)


@pytest.mark.parametrize(
    "stats",
    [
        RoutingFlowStats(benchmark_name="x", net_count=2),
        RoutingFlowStats(benchmark_name="x", net_count=2, verification_error_count=0),
        RoutingFlowStats(benchmark_name="x", net_count=2, verification_error_count=3),
    ],
)
def test_the_program_exits_with_the_code_of_the_end_the_result_names(stats, capsys):
    """One run, read as a value and as a program: the same end."""
    result = result_of_run(stats, layout=FakeLayout("routed"), error=None)

    def entry():
        result.layout_or_raise()

    try:
        cli.run_as_program(entry)
        code = 0
    except SystemExit as exit_:
        code = exit_.code
    capsys.readouterr()

    assert code == cli.EXIT_CODE_OF[result.end]
    assert result.summary_line == format_flow_summary_line(stats)
    assert (result.summary["ok"] == "yes") == result.ok


def test_the_fields_of_the_result_are_the_ones_named_as_its_interface():
    """A field more is a decision (decision record 0004 keeps the statistics out)."""
    assert [f.name for f in dataclasses.fields(RunResult)] == [
        "name",
        "end",
        "not_in_order",
        "summary",
        "layout",
        "error",
        "gds_file",
    ]


@pytest.mark.e2e
def test_a_circuit_file_is_run_from_python(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    result = photonic_router.run_file("mine.py")

    assert result.ok and result.end is photonic_router.RunEnd.IN_ORDER
    assert result.name == "mine" and result.summary["nets"] == "1"
    assert result.gds_file == Path("build/routed_mine.gds")
    assert result.gds_file.stat().st_size > 0
    assert result.layout is not None and result.layout.name == "routed_mine"


@pytest.mark.e2e
def test_a_net_without_a_route_is_a_result_and_no_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The two components stand in each other's way and the chip has no room around them."""
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT.replace("Placement(x=120, y=60)", "Placement(x=-40, y=1)"))

    result = photonic_router.run_file("mine.py")

    assert result.end is photonic_router.RunEnd.NO_ROUTE
    assert isinstance(result.error, NoRouteError)
    assert result.layout is None and result.gds_file is None
    assert not Path("build/routed_mine.gds").exists()
