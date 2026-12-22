"""A run of the page: its process, its stages, its result (`photonic_router.ui.run`, `.child`)."""

from __future__ import annotations

import dataclasses
import pickle
import subprocess
from pathlib import Path

import pytest
from photonic_router.circuits import CircuitError
from photonic_router.flow_stats import RoutingFlowStats
from photonic_router.run_result import RunEnd, RunResult, result_of_run, result_without_a_run
from photonic_router.ui import child
from photonic_router.ui import run as runs
from photonic_router.ui.routes_data import routes_data
from photonic_router.ui.run import Progress, Run

from tests.test_route_file import _CIRCUIT


class Process:
    """A process as `Run` asks it: it lives until it is given an exit code."""

    def __init__(self, *, deaf: bool = False) -> None:
        self.code: int | None = None
        self.deaf = deaf  # does not end when asked to
        self.asked: list[str] = []

    def poll(self) -> int | None:
        return self.code

    def terminate(self) -> None:
        self.asked.append("terminate")
        if not self.deaf:
            self.code = -15

    def kill(self) -> None:
        self.asked.append("kill")
        self.code = -9

    def wait(self, timeout: float | None = None) -> int:
        if self.code is None:
            raise subprocess.TimeoutExpired("child", timeout or 0.0)
        return self.code


@pytest.fixture
def a_run(tmp_path: Path) -> Run:
    return Run(source="x", arguments=(), directory=tmp_path, process=Process())  # type: ignore[arg-type]


def _in_order(gds_file: Path | None = None) -> RunResult:
    result = result_of_run(RoutingFlowStats(benchmark_name="x"), error=None)
    return dataclasses.replace(result, gds_file=gds_file)


def test_the_stages_and_the_net_are_read_from_the_lines_a_run_prints():
    progress = Progress()

    progress.take(
        [
            "      - Benchmark stable defaults applied: --x 1",
            "[1/3] Loading benchmark: benes_8x8...",
            "      ✓ Schematic loaded",
            "[2a/3] Analysing the placed design...",
            "[3/3] Routing nets with Rust backend...",
            "  Routing [1/48] n_a: a,o1 -> b,o2...",
            "  Routing [17/48] n_b: a,o1 -> b,o2...",
        ]
    )

    assert progress.stages == [
        "1/3 Loading benchmark: benes_8x8",
        "2a/3 Analysing the placed design",
        "3/3 Routing nets with Rust backend",
    ]
    assert progress.net == (17, 48)

    progress.take(["[4/4] Writing...", ""])
    assert progress.net is None  # the count belongs to the stage it was printed in
    assert progress.last_lines[-1] == "[4/4] Writing..."


def test_only_the_last_lines_are_kept():
    progress = Progress()

    progress.take([f"line {k}" for k in range(500)])

    assert list(progress.last_lines) == [f"line {k}" for k in range(480, 500)]


def test_a_run_goes_on_while_its_process_lives_and_its_log_is_read_as_it_grows(a_run):
    a_run.log.write_text("[1/3] Loading benchmark: x...\n[2/3] Transl")

    first = a_run.state()
    with a_run.log.open("a") as log:
        log.write("ating schematic to layout...\n  Routing [3/9] n: a -> b...\n")
    second = a_run.state()

    assert first["status"] == "running" and first["stages"] == ["1/3 Loading benchmark: x"]
    assert second["stages"] == [
        "1/3 Loading benchmark: x",
        "2/3 Translating schematic to layout",
    ]
    assert second["net"] == [3, 9] and second["result"] is None and second["last_lines"] == []


def test_a_run_that_wrote_its_result_is_done_and_says_it(a_run, tmp_path):
    gds = tmp_path / "routed_x.gds"
    child.write_whole(_in_order(gds), a_run.result_file)
    a_run.process.code = 0

    state = a_run.state()

    assert state["status"] == "done" and state["net"] is None and state["exit_code"] is None
    assert state["result"] is not None
    assert state["result"]["gds_file"] == str(gds)
    assert state["result"]["name"] == "x" and state["result"]["error"] is None
    assert dict(state["result"]["summary"])["benchmark"] == "x"
    assert a_run.state()["seconds"] == state["seconds"]  # the clock of an ended run stands


def test_a_run_that_ended_by_an_error_is_done_with_the_error_as_text(a_run):
    child.write_whole(
        result_without_a_run("x", CircuitError("no circuit is named 'x'")), a_run.result_file
    )
    a_run.process.code = 0

    result = a_run.state()["result"]

    assert result is not None and not result["ok"] and result["end"] == "wrong input"
    assert result["error"] == {
        "kind": "CircuitError",
        "message": "no circuit is named 'x'",
        "traceback": result["error"]["traceback"],
    }


def test_a_run_that_is_stopped_says_stopped_and_a_deaf_process_is_killed(a_run, monkeypatch):
    monkeypatch.setattr(runs, "_PATIENCE_S", 0.0)
    a_run.process.deaf = True

    a_run.stop()

    assert a_run.process.asked == ["terminate", "kill"]
    assert a_run.state()["status"] == "stopped" and a_run.state()["result"] is None

    a_run.stop()  # a run that ended is left as it is
    assert a_run.process.asked == ["terminate", "kill"]


def test_a_process_that_ended_without_a_result_is_lost_with_its_last_lines(a_run):
    a_run.log.write_text("[1/3] Loading benchmark: x...\nKilled\n")
    a_run.process.code = -9

    state = a_run.state()

    assert (state["status"], state["exit_code"]) == ("lost", -9)
    assert state["last_lines"] == ["[1/3] Loading benchmark: x...", "Killed"]


def test_a_result_file_that_holds_something_else_is_not_taken(a_run):
    a_run.result_file.write_bytes(pickle.dumps({"ok": True}))
    a_run.process.code = 0

    with pytest.raises(TypeError, match="not a RunResult"):
        a_run.state()


def test_discarding_a_run_ends_it_and_removes_its_directory(a_run):
    a_run.discard()

    assert a_run.process.asked == ["terminate"] and not a_run.directory.exists()


def test_the_result_is_written_whole(tmp_path):
    result = _in_order(tmp_path / "x.gds")

    child.write_whole(result, tmp_path / "result.pickle")

    assert pickle.loads((tmp_path / "result.pickle").read_bytes()) == result
    assert [file.name for file in tmp_path.iterdir()] == ["result.pickle"]


@pytest.mark.parametrize(
    ("arguments", "says"),
    [
        (["--bend-radius-um", "abc"], "invalid float value"),
        (["--no-such-flag", "1"], "no-such-flag"),
        (["--set", "router.search.no_such_setting=1"], "no_such_setting"),
    ],
)
def test_a_setting_that_cannot_be_taken_is_a_result_and_no_run(
    tmp_path, monkeypatch, capsys, arguments, says
):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    result = child.result_of("mine.py", arguments)

    assert result.end is RunEnd.WRONG_INPUT and result.error is not None
    assert result.error.kind == "CircuitError" and says in result.error.message
    assert result.error.message.startswith("the settings of the page: ")
    assert "SUMMARY" not in capsys.readouterr().out


def test_a_circuit_that_cannot_be_read_is_a_result_and_no_run(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)

    result = child.result_of("not_there.py", [])

    assert result.end is RunEnd.WRONG_INPUT and result.name == "not_there"


def test_the_child_asks_for_a_result_file_and_a_circuit(capsys):
    assert child.main(["only_one"]) == 2
    assert "usage" in capsys.readouterr().err


def test_without_klayout_on_the_path_the_file_is_named(monkeypatch, tmp_path):
    monkeypatch.setattr(runs.shutil, "which", lambda _program: None)

    with pytest.raises(runs.NoKLayoutError, match=r"x\.gds"):
        runs.open_in_klayout(tmp_path / "x.gds")


def test_klayout_is_started_with_the_file_as_a_program_of_its_own(monkeypatch, tmp_path):
    started: list[tuple[list[str], dict[str, object]]] = []
    monkeypatch.setattr(runs.shutil, "which", lambda _program: "/opt/klayout")
    monkeypatch.setattr(
        runs.subprocess, "Popen", lambda command, **how: started.append((command, how))
    )

    runs.open_in_klayout(tmp_path / "x.gds")

    ((command, how),) = started
    assert command == ["/opt/klayout", str(tmp_path / "x.gds")]
    assert how["start_new_session"] is True


@pytest.mark.e2e
def test_a_real_run_in_its_process_writes_a_layout_whose_routes_the_page_gets(
    tmp_path, monkeypatch
):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    run = runs.start("mine.py", ["--output-dir", "out"])
    try:
        assert run.process.wait(120) == 0
        state = run.state()
        result = run.result()
    finally:
        run.discard()

    assert state["status"] == "done" and state["stages"][0].startswith("1/3 Loading benchmark")
    assert result is not None and result.ok, state
    assert result.gds_file == tmp_path / "out" / "routed_mine.gds"
    pieces = routes_data(result.gds_file)
    assert pieces and all(piece["net"] and piece["width"] > 0 for piece in pieces)
    assert not run.directory.exists()


@pytest.mark.e2e
def test_a_real_run_is_stopped(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    run = runs.start("mine.py", ["--output-dir", "out"])
    try:
        run.stop()
        state = run.state()
    finally:
        run.discard()

    assert state["status"] == "stopped" and state["result"] is None
    assert not (tmp_path / "out" / "routed_mine.gds").exists()
