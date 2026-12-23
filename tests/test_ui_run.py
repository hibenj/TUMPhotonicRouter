"""A run of the page: its process, its stages, its result (`photonic_router.ui.run`, `.child`)."""

from __future__ import annotations

import dataclasses
import os
import pickle
import re
import signal
import subprocess
import threading
import time
from pathlib import Path

import pytest
from photonic_router.circuits import CircuitError
from photonic_router.flow_reporting import routed_gds_file, unfinished_file_of, unfinished_files_of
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
        self.pid = 4242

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


def test_the_stages_are_read_from_the_lines_a_run_prints_and_nothing_else_is():
    progress = Progress()

    progress.take(
        [
            "      - Benchmark stable defaults applied: --x 1",
            "[1/3] Loading benchmark: benes_8x8...",
            "      ✓ Schematic loaded",
            "[2a/3] Analysing the placed design...",
            "[3/3] Routing nets with Rust backend...",
            # a diagnostic line, printed in some configurations and for a net that failed:
            # it is no progress of the run
            "  Routing [17/48] n_b: a,o1 -> b,o2...",
            "",
        ]
    )

    assert progress.stages == [
        "1/3 Loading benchmark: benes_8x8",
        "2a/3 Analysing the placed design",
        "3/3 Routing nets with Rust backend",
    ]
    assert progress.last_lines[-1] == "  Routing [17/48] n_b: a,o1 -> b,o2..."
    assert not hasattr(progress, "net")


def test_only_the_last_lines_are_kept():
    progress = Progress()

    progress.take([f"line {k}" for k in range(500)])

    assert list(progress.last_lines) == [f"line {k}" for k in range(480, 500)]


def test_a_run_goes_on_while_its_process_lives_and_its_log_is_read_as_it_grows(a_run):
    a_run.log.write_text("[1/3] Loading benchmark: x...\n[2/3] Transl")

    first = a_run.state()
    with a_run.log.open("a") as log:
        log.write("ating schematic to layout...\n")
    second = a_run.state()

    assert first["status"] == "running" and first["stages"] == ["1/3 Loading benchmark: x"]
    assert second["stages"] == [
        "1/3 Loading benchmark: x",
        "2/3 Translating schematic to layout",
    ]
    assert second["result"] is None and second["last_lines"] == [] and "net" not in second


def test_a_run_that_wrote_its_result_is_done_and_says_it(a_run, tmp_path):
    gds = tmp_path / "routed_x.gds"
    child.write_whole(_in_order(gds), a_run.result_file)
    a_run.process.code = 0

    state = a_run.state()

    assert state["status"] == "done" and state["exit_code"] is None and state["note"] == ""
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


@pytest.mark.parametrize(
    ("content", "says"),
    [
        (pickle.dumps({"ok": True}), "holds a dict, not the result of a run"),
        (b"not a pickle at all", "the result file cannot be read"),
        (b"", "the result file cannot be read"),
    ],
)
def test_a_result_file_that_is_no_result_is_a_lost_run_that_says_so(a_run, content, says):
    """A state and not an error: the page is told with every request (review of 256, point 5)."""
    a_run.result_file.write_bytes(content)
    a_run.process.code = 0

    state = a_run.state()

    assert state["status"] == "lost" and says in state["note"]
    assert a_run.state() == state and a_run.result() is None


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
    assert child.main(["1", "only_the_result_file"]) == 2
    assert child.main(["not a pid", "result.pickle", "mine.py"]) == 2
    assert capsys.readouterr().err.count("usage") == 2


def test_without_klayout_on_the_path_the_file_is_named(monkeypatch, tmp_path):
    monkeypatch.setattr(runs.shutil, "which", lambda _program: None)

    with pytest.raises(runs.NoKLayoutError, match=r"x\.gds"):
        runs.open_in_klayout(tmp_path / "x.gds")


class Program:
    """A started program as `open_in_klayout` asks it: it lives, or ended with a code."""

    def __init__(self, code: int | None = None) -> None:
        self.code = code

    def wait(self, timeout: float | None = None) -> int:
        if self.code is None:
            raise subprocess.TimeoutExpired("klayout", timeout or 0.0)
        return self.code

    def poll(self) -> int | None:
        return self.code


def test_klayout_is_started_with_the_file_as_a_program_of_its_own(monkeypatch, tmp_path):
    started: list[tuple[list[str], dict[str, object]]] = []
    program = Program()

    def popen(command, **how):
        started.append((command, how))
        return program

    monkeypatch.setattr(runs.shutil, "which", lambda _program: "/opt/klayout")
    monkeypatch.setattr(runs.subprocess, "Popen", popen)

    assert runs.open_in_klayout(tmp_path / "x.gds") is program

    ((command, how),) = started
    assert command == ["/opt/klayout", str(tmp_path / "x.gds")]
    assert how["start_new_session"] is True


def test_a_klayout_that_ends_at_once_did_not_open_the_file(monkeypatch, tmp_path):
    monkeypatch.setattr(runs.shutil, "which", lambda _program: "/opt/klayout")
    monkeypatch.setattr(runs.subprocess, "Popen", lambda _command, **_how: Program(code=1))

    with pytest.raises(runs.NoKLayoutError, match=r"ended at once with exit code 1.*x\.gds"):
        runs.open_in_klayout(tmp_path / "x.gds")


def test_the_child_is_handed_the_server_it_ends_with(tmp_path, monkeypatch):
    started: list[list[str]] = []
    monkeypatch.setattr(
        runs.subprocess, "Popen", lambda command, **_how: started.append(command) or Process()
    )

    run = runs.start("mine.py", ["--bend-radius-um=10"])
    run.discard()

    ((_python, unbuffered, _m, module, server, result_file, *rest),) = started
    assert (unbuffered, module, server) == ("-u", "photonic_router.ui.child", str(os.getpid()))
    assert result_file == str(run.result_file) and rest == ["mine.py", "--bend-radius-um=10"]


def test_a_child_whose_parent_is_gone_ends_itself(monkeypatch):
    """The thread that looks at the parent: for a system that does not tell, and a parent gone early."""
    ended: list[tuple[int, int]] = []
    done = threading.Event()
    monkeypatch.setattr(child, "_LOOK_EVERY_S", 0.01)
    monkeypatch.setattr(child.sys, "platform", "another system")
    monkeypatch.setattr(child.os, "kill", lambda pid, sig: (ended.append((pid, sig)), done.set()))

    child.end_with_the_parent(os.getpid() + 1)  # not the parent of this process

    assert done.wait(5)
    assert ended == [(os.getpid(), signal.SIGTERM)]


def test_a_child_whose_parent_lives_goes_on(monkeypatch):
    ended: list[int] = []
    monkeypatch.setattr(child, "_LOOK_EVERY_S", 0.01)
    monkeypatch.setattr(child.sys, "platform", "another system")
    monkeypatch.setattr(child.os, "kill", lambda pid, _sig: ended.append(pid))

    child.end_with_the_parent(os.getppid())
    time.sleep(0.1)

    assert ended == []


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
        log = run.log.read_text(encoding="utf-8").splitlines()
    finally:
        run.discard()

    assert state["status"] == "done" and state["stages"][0].startswith("1/3 Loading benchmark")
    # The progress the page names is what a standard run prints: every line a stage begins
    # with, and all of them. Such a run prints no line per net, so the page names none.
    begun = [line for line in log if re.match(r"\[\d+[a-z]?/\d+\] ", line)]
    assert len(begun) >= 3 and len(state["stages"]) == len(begun)
    assert [line for line in log if re.match(r"\s*Routing \[\d+/\d+\]", line)] == []
    assert result is not None and result.ok, state
    assert result.gds_file == tmp_path / "out" / "routed_mine.gds"
    pieces = routes_data(result.gds_file)
    assert pieces and all(piece["net"] and piece["width"] > 0 for piece in pieces)
    assert not run.directory.exists()


def test_a_configuration_that_is_not_known_is_a_wrong_input_and_no_run(tmp_path, monkeypatch):
    """Review of 256, point 6: the name went on as an empty set of flags and the run was routed."""
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    monkeypatch.setattr(child, "run_benchmark", lambda *_a, **_k: pytest.fail("a run was begun"))

    result = child.result_of("mine.py", ["--configuration=bogus"])

    assert result.end is RunEnd.WRONG_INPUT and result.error is not None
    assert "bogus" in result.error.message and "the settings of the page" in result.error.message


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


# --- what an ended write leaves behind ---------------------------------------------


def _left_by(process: int, layout: Path, random: str = "0a1b2c3d") -> Path:
    left = layout.with_name(f"unfinished_{layout.stem}_{process}_{random}{layout.suffix}")
    left.parent.mkdir(parents=True, exist_ok=True)
    left.write_bytes(b"half a layout")
    return left


def test_the_files_of_an_ended_write_are_found_by_the_name_the_write_gives(tmp_path):
    """`unfinished_files_of` finds what `unfinished_file_of` names, of that process alone."""
    layout = routed_gds_file("a[1]", tmp_path)
    mine = unfinished_file_of(layout)
    mine.write_bytes(b"")
    other = _left_by(os.getpid() + 1, layout)
    longer = _left_by(int(f"{os.getpid()}7"), layout)  # a number that begins with this one

    assert unfinished_files_of(layout, os.getpid()) == [mine]
    assert other.exists() and longer.exists()


def test_a_stopped_run_removes_the_unfinished_layout_of_its_process_and_no_other(a_run, tmp_path):
    layout = tmp_path / "out" / "routed_mine.gds"
    (a_run.directory / runs.LAYOUT_NAME_FILE).write_text(str(layout))
    mine = [_left_by(4242, layout), _left_by(4242, layout, "ffffffff")]
    of_another_run = _left_by(4243, layout)
    of_another_circuit = _left_by(4242, layout.with_name("routed_other.gds"))
    before = layout
    before.write_bytes(b"the layout of the run before")

    a_run.stop()

    assert not any(left.exists() for left in mine)
    assert sorted(a_run.removed_unfinished) == sorted(mine)
    assert of_another_run.exists() and of_another_circuit.exists()
    assert before.read_bytes() == b"the layout of the run before"


def test_a_lost_run_removes_the_unfinished_layout_when_its_end_is_seen(a_run, tmp_path):
    layout = tmp_path / "out" / "routed_mine.gds"
    (a_run.directory / runs.LAYOUT_NAME_FILE).write_text(str(layout))
    left = _left_by(4242, layout)

    assert a_run.state()["status"] == "running" and left.exists()  # nothing while it runs
    a_run.process.code = -9

    assert a_run.state()["status"] == "lost" and not left.exists()
    assert a_run.state()["status"] == "lost" and a_run.removed_unfinished == [left]


def test_a_run_that_did_not_name_its_layout_removes_nothing(a_run, tmp_path):
    left = _left_by(4242, tmp_path / "routed_mine.gds")

    a_run.stop()

    assert left.exists() and a_run.removed_unfinished == []


@pytest.mark.e2e
def test_a_real_run_names_the_layout_it_writes_before_it_writes_it(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    run = runs.start("mine.py", ["--output-dir", "out"])
    try:
        run.process.wait(120)
        result = run.result()
        named = Path((run.directory / runs.LAYOUT_NAME_FILE).read_text())
    finally:
        run.discard()

    assert result is not None and result.gds_file is not None
    assert named == result.gds_file.resolve() == (tmp_path / "out" / "routed_mine.gds").resolve()
    assert run.removed_unfinished == [] and named.exists()  # a run that ended by itself left none
