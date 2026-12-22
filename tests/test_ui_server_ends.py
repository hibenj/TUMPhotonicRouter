"""A run of the page does not outlive its server, however the server ends.

Real processes: the command `ui`, a run started over HTTP, a signal. The
circuit of the run sleeps while it is read in the process of the run, so
the run is alive when the server ends. Review of pull request 256,
point 1: a server ended by SIGTERM left its run going with gigabytes.
"""

from __future__ import annotations

import contextlib
import json
import os
import signal
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import pytest

pytest.importorskip("starlette", reason="the optional extra `ui` is not installed")

from photonic_router.ui.server import free_port

from tests.test_route_file import _CIRCUIT

pytestmark = [
    pytest.mark.e2e,
    pytest.mark.skipif(
        sys.platform != "linux", reason="reads /proc to see whether a process lives"
    ),
]

#: the circuit of the tests, which takes two minutes to read in the process of a run
_SLOW = (
    "import sys, time\n"
    "if 'photonic_router.ui.child' in ' '.join(sys.orig_argv):\n"
    "    open('reached', 'w').close()\n"
    "    time.sleep(120)\n" + _CIRCUIT
)


#: A circuit that, read in the process of a run, stays inside one call of the interpreter that
#: lets no other thread run, as a call into the kernel of the router does while it routes.
_HOLDS_THE_INTERPRETER = (
    "import sys\n"
    "if 'photonic_router.ui.child' in ' '.join(sys.orig_argv):\n"
    "    open('reached', 'w').close()\n"
    "    sum(range(40_000_000_000))\n" + _CIRCUIT
)


def _lives(pid: int) -> bool:
    """Whether the process `pid` runs: it is there and is no zombie waiting to be collected."""
    try:
        state = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0]
    except (FileNotFoundError, ProcessLookupError):
        return False
    return state != "Z"


def _children(pid: int) -> list[int]:
    found = subprocess.run(["pgrep", "-P", str(pid)], capture_output=True, text=True, check=False)
    return [int(line) for line in found.stdout.split()]


def _until(condition, seconds: float = 20.0) -> bool:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.1)
    return bool(condition())


@pytest.fixture
def server_with_a_run(tmp_path: Path, request: pytest.FixtureRequest):
    """The command `ui` with a run that goes on: the server, the process of the run, its directory."""
    (tmp_path / "slow.py").write_text(getattr(request, "param", _SLOW))
    (tmp_path / "tmp").mkdir()
    server = subprocess.Popen(
        [sys.executable, "-m", "photonic_router", "ui", "slow.py", "--port", str(free_port())],
        cwd=tmp_path,
        env={**os.environ, "TMPDIR": str(tmp_path / "tmp"), "PYTHONUNBUFFERED": "1"},
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    try:
        assert server.stdout is not None
        line = server.stdout.readline()
        assert line.startswith("photonic router page: http://127.0.0.1:"), line
        base, token = line.split(": ", 1)[1].strip().split("/?token=")
        assert _until(lambda: _answers(base, token)), "the server does not answer"
        request = urllib.request.Request(
            f"{base}/api/run",
            data=json.dumps({"values": {}, "settings": ""}).encode(),
            headers={"X-Token": token, "Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(request, timeout=30) as answer:
            assert json.load(answer)["run"]["status"] == "running"
        assert _until(lambda: len(_children(server.pid)) == 1)
        (run,) = _children(server.pid)
        # the run is inside its circuit: past its imports and past the start of its watch
        assert _until((tmp_path / "reached").exists, seconds=60), (
            "the run did not get to its circuit"
        )
        yield server, run, tmp_path / "tmp"
    finally:
        for pid in [server.pid, *_children(server.pid)]:
            with contextlib.suppress(ProcessLookupError):
                os.kill(pid, signal.SIGKILL)
        server.wait(10)


def _answers(base: str, token: str) -> bool:
    try:
        request = urllib.request.Request(f"{base}/api/run", headers={"X-Token": token})
        with urllib.request.urlopen(request, timeout=5):
            return True
    except OSError:
        return False


@pytest.mark.parametrize("asked", [signal.SIGTERM, signal.SIGHUP, signal.SIGINT])
def test_a_server_asked_to_end_ends_its_run_and_removes_what_it_kept(server_with_a_run, asked):
    server, run, kept = server_with_a_run
    assert _lives(run) and len(list(kept.glob("photonic-router-run-*"))) == 1

    server.send_signal(asked)

    server.wait(20)
    assert _until(lambda: not _lives(run)), "the run outlived its server"
    assert list(kept.glob("photonic-router-run-*")) == []
    # it ends as a program that was asked to: no traceback on the terminal
    assert server.stdout is not None
    printed = server.stdout.read()
    assert "Traceback" not in printed and "Error" not in printed, printed
    assert server.returncode in (0, 128 + asked, -asked)


def test_a_server_that_is_killed_does_not_leave_its_run_going(server_with_a_run):
    """Nothing of the server runs after SIGKILL: the system ends the run (the directory stays)."""
    server, run, _kept = server_with_a_run
    assert _lives(run)

    server.kill()

    server.wait(20)
    assert _until(lambda: not _lives(run)), "the run outlived its server"


@pytest.mark.parametrize("server_with_a_run", [_HOLDS_THE_INTERPRETER], indirect=True)
def test_a_run_inside_a_long_call_ends_with_a_server_that_is_killed(server_with_a_run):
    """The run cannot look at its parent here: only the signal of the system ends it.

    Without `prctl(PR_SET_PDEATHSIG)` in the child this test fails: the
    thread that watches the parent does not get to run while one call
    holds the interpreter, which is what routing does for most of a run.
    """
    server, run, _kept = server_with_a_run
    assert _lives(run)

    server.kill()

    server.wait(20)
    assert _until(lambda: not _lives(run), seconds=5), "the run outlived its server"
