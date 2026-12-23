"""The exit of a run follows its verdict (`docs/adr/0006-the-verdict-of-a-run.md`).

`route_benchmark` ends with `RunNotInOrderError` when the run finished
without an error and its SUMMARY line says `ok=no`; the two entry points
turn that into exit code 1 without a traceback.
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest
from photonic_router import cli
from photonic_router import flow as routing_flow
from photonic_router.circuit_error import CircuitContentError, CircuitError
from photonic_router.config import RoutingConfig
from photonic_router.flow_options import FlowOptions
from photonic_router.flow_verification import ResultRefusedError
from photonic_router.routing.dispatch import NoRoomAtChipEdgeError
from photonic_router.routing.no_route import NoRouteError
from photonic_router.routing.route_jobs import refuse_a_port_in_two_nets
from photonic_router.run_result import RunNotInOrderError

from tests.fixtures.circuits import circuit_of
from tests.fixtures.path_length import FakeLayout, schematic_from_links

REPO = Path(__file__).resolve().parents[1]


def _run(monkeypatch, capsys, route_schematic) -> tuple[object, str]:
    """`route_benchmark` on a two-net schematic whose routing is `route_schematic`."""
    schematic = schematic_from_links(
        ["a", "b", "c"], {"n0": {"a,o1": "c,i0"}, "n1": {"b,o1": "c,i1"}}
    )
    monkeypatch.setattr(routing_flow, "read_circuit", lambda _: circuit_of(schematic))
    monkeypatch.setattr(routing_flow, "layout_from_schematic", lambda _: FakeLayout())
    monkeypatch.setattr(routing_flow, "route_circuit", route_schematic)
    try:
        result: object = routing_flow.route_benchmark(
            RoutingConfig(), FlowOptions.from_names(benchmark_name="x")
        )
    except Exception as error:
        result = error
    return result, capsys.readouterr().out


def _summary(output: str) -> str:
    return next(line for line in output.splitlines() if line.startswith("SUMMARY "))


def test_a_run_in_order_returns_its_layout(monkeypatch, capsys):
    layout = FakeLayout("routed")

    def route(_schematic, _config, options):
        options.stats.stats.verification_error_count = 0
        return layout

    result, output = _run(monkeypatch, capsys, route)

    assert result is layout
    assert " ok=yes " in _summary(output)


def test_a_run_that_is_not_in_order_ends_with_the_error_after_its_summary_line(monkeypatch, capsys):
    """Two nets, and the routing never ran the verification."""
    result, output = _run(monkeypatch, capsys, lambda *_: FakeLayout("routed"))

    assert isinstance(result, RunNotInOrderError)
    assert str(result) == "x: the run is not in order: the photonic verification did not run"
    assert isinstance(result.routed_layout, FakeLayout)  # the layout of the run, for the caller
    assert " ok=no " in _summary(output)


def test_a_run_that_ends_by_another_error_keeps_that_error(monkeypatch, capsys):
    def route(*_):
        raise RuntimeError("No route found for n0")

    result, output = _run(monkeypatch, capsys, route)

    assert type(result) is RuntimeError and str(result) == "No route found for n0"
    assert " ok=no " in _summary(output)


def test_a_net_without_a_route_ends_the_program_with_a_code_of_its_own(capsys):
    assert issubclass(NoRouteError, RuntimeError)
    assert issubclass(NoRoomAtChipEdgeError, NoRouteError)

    def entry():
        raise NoRoomAtChipEdgeError("No route found for n0\nPort a,o1 faces the top chip edge")

    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(entry)

    assert ended.value.code == cli.EXIT_NO_ROUTE_FOUND == 3
    assert capsys.readouterr().err == (
        "error: No route found for n0\nPort a,o1 faces the top chip edge\n"
    )


def test_a_circuit_that_says_what_cannot_be_ends_the_program_as_a_wrong_input(capsys):
    assert issubclass(CircuitContentError, CircuitError)
    assert issubclass(CircuitContentError, ValueError)

    def entry():
        raise CircuitContentError("Net 'n0': Instance 'zz' not found in component")

    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(entry)

    assert ended.value.code == 2
    assert capsys.readouterr().err == "error: Net 'n0': Instance 'zz' not found in component\n"


def test_a_result_the_verifier_refuses_ends_the_program_as_not_in_order(capsys):
    assert issubclass(ResultRefusedError, RuntimeError)

    def entry():
        raise ResultRefusedError("Photonic geometry verification failed before GDS write: 1")

    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(entry)

    assert ended.value.code == cli.EXIT_RESULT_NOT_IN_ORDER == 1
    assert capsys.readouterr().err == (
        "error: Photonic geometry verification failed before GDS write: 1\n"
    )


def test_an_error_of_no_named_class_ends_the_program_as_a_defect(capsys):
    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(lambda: 1 / 0)

    assert ended.value.code == cli.EXIT_INTERNAL_DEFECT == 70
    lines = capsys.readouterr().err.splitlines()
    assert lines[0] == "Traceback (most recent call last):"
    assert lines[-2:] == [
        "ZeroDivisionError: division by zero",
        "internal error: ZeroDivisionError: division by zero",
    ]


def test_an_interrupt_is_not_a_defect():
    def entry():
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        cli.run_as_program(entry)


def test_a_port_that_is_an_end_of_two_nets_is_refused():
    def nets(*links):
        return {f"n{i}": dict([link]) for i, link in enumerate(links)}

    refuse_a_port_in_two_nets(nets(("a,o2", "b,o1"), ("b,o2", "c,o1")))
    with pytest.raises(ValueError, match="Port 'b,o1' is an end of two nets, 'n0' and 'n1'"):
        refuse_a_port_in_two_nets(nets(("a,o2", "b,o1"), ("b,o1", "c,o1")))
    with pytest.raises(ValueError, match="Port 'b,o1' is an end of two links of net 'n'"):
        refuse_a_port_in_two_nets({"n": {"a,o2": "b,o1", "b,o1": "c,o1"}})


@pytest.mark.e2e  # each case starts the program in a process of its own, 2.5 s
@pytest.mark.parametrize(
    ("run_entry", "arguments"),
    [
        ("runpy.run_path('routing_flow.py', run_name='__main__')", ["benes_4x4_flat"]),
        ("runpy.run_module('photonic_router', run_name='__main__')", ["route", "benes_4x4_flat"]),
        ("runpy.run_module('photonic_router.cli', run_name='__main__')", ["benes_4x4_flat"]),
    ],
)
def test_the_entry_points_exit_with_1_and_one_line(run_entry: str, arguments: list[str]) -> None:
    """The three entry points with their real chain down to the routing, which is
    replaced by one that is not in order."""
    driver = (
        "import runpy, sys\n"
        "from photonic_router import flow, run_result\n"
        "def route_benchmark(*_):\n"
        "    raise run_result.RunNotInOrderError('x: the run is not in order: y', routed_layout=None)\n"
        "flow.route_benchmark = route_benchmark\n"  # before `cli` imports it
        f"sys.argv = ['entry', *{arguments!r}]\n"
        f"{run_entry}\n"
    )

    run = subprocess.run(
        [sys.executable, "-c", driver], cwd=REPO, capture_output=True, text=True, check=False
    )

    assert run.returncode == 1
    assert run.stderr.strip().splitlines()[-1] == "error: x: the run is not in order: y"
    assert "Traceback" not in run.stderr
