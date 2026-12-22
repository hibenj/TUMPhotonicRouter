"""The result of a run as one value (`photonic_router.run_result`).

One sorting says how a run ended, for the value a caller from Python gets
and for the exit code of the program (decision record 0022); the verdict
of the value is the field `ok=` of the SUMMARY line (decision record 0006).
The value holds no object of the run and crosses a process boundary.
"""

from __future__ import annotations

import dataclasses
import gc
import pickle
import weakref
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
    RunError,
    RunResult,
    end_of_error,
    result_of_run,
)

from tests.fixtures.circuits import circuit_of
from tests.fixtures.path_length import FakeLayout, schematic_from_links
from tests.test_route_file import _CIRCUIT


def _two_nets(monkeypatch, route_circuit) -> None:
    """Make every run a two-net schematic whose routing is `route_circuit`."""
    schematic = schematic_from_links(
        ["a", "b", "c"], {"n0": {"a,o1": "c,i0"}, "n1": {"b,o1": "c,i1"}}
    )
    monkeypatch.setattr(routing_flow, "read_circuit", lambda _: circuit_of(schematic))
    monkeypatch.setattr(routing_flow, "layout_from_schematic", lambda _: FakeLayout())
    monkeypatch.setattr(routing_flow, "route_circuit", route_circuit)


def _run(monkeypatch, route_circuit, **options: object) -> RunResult:
    _two_nets(monkeypatch, route_circuit)
    return routing_flow.run_benchmark(
        RoutingConfig(), FlowOptions.from_names(benchmark_name="x", **options)
    )


def _in_order(_circuit, _config, options):
    options.stats.stats.verification_error_count = 0
    options.stats.stats.gds_file = Path("build/routed_x.gds")
    return FakeLayout("routed")


def _raises(error: BaseException):
    def route(*_):
        raise error

    return route


def test_a_run_in_order_gives_its_file_and_the_verdict(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)

    result = _run(monkeypatch, _in_order)

    assert result.ok and result.end is RunEnd.IN_ORDER
    assert result.name == "x"
    assert result.not_in_order == () and result.error is None
    assert result.gds_file == tmp_path / "build" / "routed_x.gds"  # absolute
    assert result.summary["ok"] == "yes" and result.summary["nets"] == "2"


def test_the_summary_line_of_the_result_is_the_line_the_run_printed(monkeypatch, capsys):
    result = _run(monkeypatch, _in_order)

    printed = [line for line in capsys.readouterr().out.splitlines() if line.startswith("SUMMARY")]
    assert printed == [result.summary_line]
    assert list(result.summary)[:3] == ["benchmark", "ok", "nets"]


def test_a_run_that_is_not_in_order_returns_with_its_parts(monkeypatch):
    """Two nets, and the routing never ran the verification."""
    result = _run(monkeypatch, lambda *_: FakeLayout("routed"))

    assert not result.ok and result.end is RunEnd.NOT_IN_ORDER
    assert result.not_in_order == ("the photonic verification did not run",)
    assert result.summary["ok"] == "no"
    assert result.error is None
    assert result.not_in_order_message() == (
        "x: the run is not in order: the photonic verification did not run"
    )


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
def test_a_run_that_ends_by_an_error_returns_with_its_text_and_its_end(monkeypatch, error, end):
    result = _run(monkeypatch, _raises(error))

    assert result.end is end and not result.ok
    assert result.gds_file is None
    assert result.error is not None
    assert (result.error.kind, result.error.message) == (type(error).__name__, str(error))
    assert result.error.traceback.rstrip().endswith(f"{type(error).__name__}: {error}")
    assert "in route" in result.error.traceback  # where it was raised
    assert "the run ended by an error" in result.not_in_order
    assert result.summary["ok"] == "no"


@pytest.mark.parametrize(
    ("error", "end"),
    [
        (KeyError("x"), RunEnd.DEFECT),  # a circuit file that raises
        (CircuitError("no circuit is named 'x'"), RunEnd.WRONG_INPUT),  # a name without a module
    ],
)
def test_a_circuit_that_cannot_be_read_is_a_result_and_no_run_began(
    monkeypatch, capsys, error, end
):
    """The value comes back; no SUMMARY line is printed, by a name as by a path."""
    _two_nets(monkeypatch, _in_order)
    monkeypatch.setattr(routing_flow, "read_circuit", _raises(error))

    result = routing_flow.run_benchmark(RoutingConfig(), FlowOptions.from_names(benchmark_name="x"))

    assert result.end is end and result.name == "x"
    assert result.error is not None and result.error.kind == type(error).__name__
    assert result.summary["ok"] == "no"
    assert "SUMMARY" not in capsys.readouterr().out


def test_the_command_line_prints_no_summary_line_for_a_name_that_is_no_circuit(capsys):
    """As for a path that is not there: no run began (review of the stack, round 2)."""
    with pytest.raises(CircuitError):
        cli.main(["no_such_circuit_anywhere"])

    assert "SUMMARY" not in capsys.readouterr().out


def test_an_error_that_comes_back_as_a_value_is_logged_in_one_line(monkeypatch, caplog):
    with caplog.at_level("ERROR", logger="photonic_router"):
        _run(monkeypatch, _raises(NoRouteError("No route found for n0")))

    assert [r.getMessage() for r in caplog.records if r.levelname == "ERROR"] == [
        "error: No route found for n0"
    ]


def test_a_defect_that_comes_back_as_a_value_is_logged_with_its_traceback(monkeypatch, caplog):
    with caplog.at_level("ERROR", logger="photonic_router"):
        _run(monkeypatch, _raises(ZeroDivisionError("division by zero")))

    traceback_text, line = [r.getMessage() for r in caplog.records if r.levelname == "ERROR"]
    assert traceback_text.startswith("Traceback (most recent call last):")
    assert line == "internal error: ZeroDivisionError: division by zero"
    assert all(record.exc_info is None for record in caplog.records)  # text, no frames


def test_the_layout_and_the_error_themselves_come_from_route_benchmark(monkeypatch):
    error = NoRouteError("No route found for n0")
    _two_nets(monkeypatch, _raises(error))
    with pytest.raises(NoRouteError) as raised:
        routing_flow.route_benchmark(RoutingConfig(), FlowOptions.from_names(benchmark_name="x"))
    assert raised.value is error

    _two_nets(monkeypatch, _in_order)
    layout = routing_flow.route_benchmark(
        RoutingConfig(), FlowOptions.from_names(benchmark_name="x")
    )
    assert isinstance(layout, FakeLayout)


def test_the_result_is_a_value(monkeypatch):
    """Frozen, hashable, equal by content, and its summary cannot be written."""
    result = _run(monkeypatch, _raises(NoRouteError("No route found for n0")))
    again = dataclasses.replace(result)

    assert result == again and hash(result) == hash(again)
    assert len({result, again}) == 1
    with pytest.raises(dataclasses.FrozenInstanceError):
        result.end = RunEnd.IN_ORDER  # type: ignore[misc]
    with pytest.raises(TypeError):
        result.summary["ok"] = "yes"  # type: ignore[index]
    assert result.summary_line.split()[2] == "ok=no"


@pytest.mark.parametrize("route", [_in_order, _raises(ZeroDivisionError("division by zero"))])
def test_the_result_crosses_a_process_boundary(monkeypatch, route):
    result = _run(monkeypatch, route)

    assert pickle.loads(pickle.dumps(result)) == result


def test_the_result_holds_nothing_of_the_run(monkeypatch):
    """The layout and the frames of the error are free once the caller has the value."""

    class Held:
        pass

    seen: list[weakref.ref[Held]] = []

    def route(*_):
        held = Held()
        seen.append(weakref.ref(held))
        raise ZeroDivisionError(str(id(held)))

    gc.disable()  # freed by the last reference, not by a collection of cycles
    try:
        result = _run(monkeypatch, route)
        freed = seen[0]() is None
    finally:
        gc.enable()

    assert result.error is not None
    assert freed


def test_an_interrupt_is_not_put_into_a_result_and_the_summary_line_is_printed(monkeypatch, capsys):
    with pytest.raises(KeyboardInterrupt):
        _run(monkeypatch, _raises(KeyboardInterrupt()))

    assert " ok=no " in capsys.readouterr().out


def test_a_collector_used_before_says_nothing_of_that_run_in_the_next(monkeypatch):
    """A failed run, then a good one, with the same collector: the good one is in order."""
    stats = RoutingFlowStats()
    first = _run(monkeypatch, _raises(NoRouteError("No route found for n0")), stats=stats)
    assert stats.run_failed

    def good_without_a_file(_circuit, _config, options):
        options.stats.stats.verification_error_count = 0
        return FakeLayout("routed")

    second = _run(monkeypatch, good_without_a_file, stats=stats)

    assert not first.ok
    assert second.ok and second.not_in_order == () and second.gds_file is None
    assert not stats.run_failed

    stats.gds_file = Path("build/routed_earlier.gds")
    assert _run(monkeypatch, good_without_a_file, stats=stats).gds_file is None


def test_the_end_of_a_matching_that_failed_is_not_in_order():
    failure = MatchingFailedError.__new__(MatchingFailedError)

    assert end_of_error(failure) is RunEnd.NOT_IN_ORDER


@pytest.mark.parametrize("end", list(RunEnd))
def test_every_end_has_an_exit_code_and_only_in_order_has_zero(end):
    assert (cli.EXIT_CODE_OF[end] == 0) == (end is RunEnd.IN_ORDER)
    assert len(set(cli.EXIT_CODE_OF.values())) == len(RunEnd)


@pytest.mark.parametrize(
    "route",
    [
        _in_order,
        lambda *_: FakeLayout("routed"),  # not in order: nothing was verified
        _raises(NoRouteError("No route found for n0")),
        _raises(CircuitContentError("a port in two nets")),
        _raises(ResultRefusedError("refused")),
        _raises(ZeroDivisionError("division by zero")),
    ],
)
def test_the_program_exits_with_the_code_of_the_end_the_result_names(monkeypatch, capsys, route):
    """One run, read as a value and as a program: the same end."""
    result = _run(monkeypatch, route)

    def entry():
        routing_flow.route_benchmark(RoutingConfig(), FlowOptions.from_names(benchmark_name="x"))

    try:
        cli.run_as_program(entry)
        code = 0
    except SystemExit as exit_:
        code = exit_.code
    capsys.readouterr()

    assert code == cli.EXIT_CODE_OF[result.end]
    assert (result.summary["ok"] == "yes") == result.ok


def test_the_summary_line_is_the_one_of_the_statistics():
    stats = RoutingFlowStats(benchmark_name="x", net_count=2, verification_error_count=3)

    result = result_of_run(stats, error=None)

    assert result.summary_line == format_flow_summary_line(stats)
    assert result.end is RunEnd.NOT_IN_ORDER


def test_the_fields_of_the_result_are_the_ones_named_as_its_interface():
    """A field more is a decision (decision record 0004 keeps the statistics out)."""
    assert [f.name for f in dataclasses.fields(RunResult)] == [
        "name",
        "end",
        "not_in_order",
        "summary_fields",
        "error",
        "gds_file",
    ]
    assert [f.name for f in dataclasses.fields(RunError)] == ["kind", "message", "traceback"]


def test_a_file_that_is_not_there_is_a_result_and_no_error(tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)

    result = photonic_router.run_file("not_there.py")

    assert result.end is photonic_router.RunEnd.WRONG_INPUT and result.name == "not_there"
    assert result.error is not None and result.error.kind == "CircuitError"
    assert "not_there.py" in result.error.message
    assert result.summary["ok"] == "no" and result.gds_file is None
    assert "SUMMARY" not in capsys.readouterr().out  # no run began


def test_route_file_raises_for_the_same_file(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)

    with pytest.raises(photonic_router.CircuitError, match=r"not_there\.py"):
        photonic_router.route_file("not_there.py")


def test_a_circuit_file_that_raises_is_a_result_from_run_file(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text("def build_schematic():\n    raise KeyError('x')\n")

    result = photonic_router.run_file("mine.py")

    assert result.end is photonic_router.RunEnd.DEFECT
    assert result.error is not None and result.error.kind == "KeyError"
    assert "raise KeyError('x')" in result.error.traceback


@pytest.mark.e2e
def test_a_circuit_file_is_run_from_python(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    result = photonic_router.run_file("mine.py")

    assert result.ok and result.end is photonic_router.RunEnd.IN_ORDER
    assert result.name == "mine" and result.summary["nets"] == "1"
    assert result.gds_file == tmp_path / "build" / "routed_mine.gds"
    assert result.gds_file.stat().st_size > 0
    assert pickle.loads(pickle.dumps(result)) == result


@pytest.mark.e2e
def test_a_net_without_a_route_is_a_result_and_no_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The two components stand in each other's way and the chip has no room around them."""
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT.replace("Placement(x=120, y=60)", "Placement(x=-40, y=1)"))

    result = photonic_router.run_file("mine.py")

    assert result.end is photonic_router.RunEnd.NO_ROUTE
    assert result.error is not None and result.error.kind == "NoRoomAtChipEdgeError"
    assert result.error.message.startswith("No route found for n0")
    assert result.gds_file is None
    assert not Path("build/routed_mine.gds").exists()
