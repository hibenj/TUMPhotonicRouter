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
from photonic_router.config import RoutingConfig
from photonic_router.flow_options import FlowOptions
from photonic_router.routing.dispatch import NoRoomAtChipEdgeError, NoRouteError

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

    assert isinstance(result, routing_flow.RunNotInOrderError)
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
        "from photonic_router import flow\n"
        "def route_benchmark(*_):\n"
        "    raise flow.RunNotInOrderError('x: the run is not in order: y', routed_layout=None)\n"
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
