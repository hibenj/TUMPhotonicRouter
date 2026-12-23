"""A run of the page: started as a process, watched, stopped, and its result.

The server starts `photonic_router.ui.child` for a run and keeps a `Run`
for it. The child prints what the command line prints into a log file; the
stages the page shows are read from that log (`Progress`). When the child
has ended, its result file holds the `run_result.RunResult`.

A run has one of four states for the page:

    running   the process lives
    done      the process ended and wrote a result (a run in order, not in
              order, or ended by an error: the result says which)
    stopped   the process was ended because the page asked for it
    lost      the process ended without a result and nobody asked for it
              (ended by the system for lack of memory, a crash of the
              kernel); the last lines of the log are all there is
"""

from __future__ import annotations

import os
import pickle
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal, TypedDict

from photonic_router.flow_reporting import unfinished_files_of
from photonic_router.run_result import RunResult

#: `[2a/3] Analysing the placed design...`, the line a stage of the flow begins with
_STAGE = re.compile(r"^\[(\d+[a-z]?)/(\d+)\] (.*?)(?:\.\.\.)?$")
#: how many of the last lines of the log are kept for a run that is lost
_LAST_LINES = 20
#: what reading a file that is no pickle of this package raises
_NOT_A_PICKLE = (
    pickle.UnpicklingError,
    EOFError,
    AttributeError,
    ImportError,
    IndexError,
    TypeError,
    ValueError,
)
#: seconds KLayout is watched after its start: a program that cannot open ends at once
_KLAYOUT_STARTS_S = 0.5
#: seconds a process is given to end after it was asked to, before it is killed
_PATIENCE_S = 5.0


class ErrorOfRun(TypedDict):
    """The error a run ended by, as text."""

    kind: str
    message: str
    traceback: str


class ResultOfRun(TypedDict):
    """A `RunResult` as the page reads it."""

    name: str
    #: the value of `RunEnd`: "in order", "not in order", "wrong input", "no route", "defect"
    end: str
    ok: bool
    #: what is not in order, as the run says it; "" when everything is
    not_in_order: str
    #: the fields of the SUMMARY line, in its order
    summary: list[list[str]]
    error: ErrorOfRun | None
    #: the written layout, absolute; None when none was written
    gds_file: str | None


class StateOfRun(TypedDict):
    """What the page is told about the run of its session."""

    status: Literal["running", "done", "stopped", "lost"]
    seconds: float
    #: the stages that began, in order, as the flow names them
    stages: list[str]
    result: ResultOfRun | None
    #: for a lost run: the exit code of the process, the last lines of its log, and what
    #: is wrong with its result file when it wrote one that cannot be read
    exit_code: int | None
    last_lines: list[str]
    note: str


def described(result: RunResult) -> ResultOfRun:
    """`result` as the page reads it."""
    error = result.error
    return ResultOfRun(
        name=result.name,
        end=result.end.value,
        ok=result.ok,
        not_in_order=result.not_in_order_message() if result.not_in_order else "",
        summary=[[key, value] for key, value in result.summary_fields],
        error=None
        if error is None
        else ErrorOfRun(kind=error.kind, message=error.message, traceback=error.traceback or ""),
        gds_file=None if result.gds_file is None else str(result.gds_file),
    )


@dataclass
class Progress:
    """What the lines a run printed so far say about where it is: the stages that began.

    Only the lines a stage begins with are read. They are printed by every
    run. The lines the router prints per net are diagnostics, printed in
    some configurations and for a net that failed; where the router is
    within a stage is therefore not said.
    """

    stages: list[str] = field(default_factory=list)
    last_lines: deque[str] = field(default_factory=lambda: deque(maxlen=_LAST_LINES))

    def take(self, lines: list[str]) -> None:
        """Read further lines of the log, in the order they were printed."""
        for line in lines:
            if not line.strip():
                continue
            self.last_lines.append(line.rstrip())
            stage = _STAGE.match(line)
            if stage:
                self.stages.append(f"{stage.group(1)}/{stage.group(2)} {stage.group(3)}")


#: the name of the file with what a run found out about its layout, beside its result file
FOUND_FILE = "found.json"
#: the name of the file in which a run names the layout it will write, beside its result file
LAYOUT_NAME_FILE = "layout_name"


@dataclass
class Run:
    """One run of the page and the process it happens in."""

    source: str
    arguments: tuple[str, ...]
    #: a directory of this run alone, readable by this user alone: the log and the result file
    directory: Path
    process: subprocess.Popen[bytes]
    started: float = field(default_factory=time.monotonic)
    stop_asked: bool = False
    _progress: Progress = field(default_factory=Progress, repr=False)
    _read_to: int = 0
    _unfinished_line: str = ""
    _ended: float | None = None
    _result: RunResult | None = None
    #: what is wrong with the result file, when the process wrote one that cannot be read
    _unreadable: str = ""
    #: the files an ended write of this run left beside its layout and this run removed
    removed_unfinished: list[Path] = field(default_factory=list)
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    @property
    def log(self) -> Path:
        """The file the process prints into."""
        return self.directory / "run.log"

    @property
    def result_file(self) -> Path:
        """The file the process writes its result into."""
        return self.directory / "result.pickle"

    @property
    def found_file(self) -> Path:
        """The file the process writes into what it found out about the layout it wrote."""
        return self.directory / FOUND_FILE

    def found(self) -> str | None:
        """What the run found out about its layout, as the JSON text its process wrote.

        None while the run goes on, for a run without a result and for
        one that wrote no such file (it wrote no layout). The text is
        handed on as it is: the process that wrote it is this server's
        own, and it wrote strict JSON.
        """
        if self.result() is None:
            return None
        try:
            return self.found_file.read_text(encoding="utf-8")
        except OSError:
            return None

    def _read_log(self) -> None:
        """Take the lines the process printed since the last look."""
        try:
            with self.log.open("rb") as log:
                log.seek(self._read_to)
                new = log.read()
        except FileNotFoundError:
            return
        self._read_to += len(new)
        text = self._unfinished_line + new.decode("utf-8", errors="replace")
        lines = text.split("\n")
        self._unfinished_line = lines.pop()
        self._progress.take(lines)

    def result(self) -> RunResult | None:
        """The result of the run; None while it runs and when it ended without one."""
        with self._lock:
            return self._result_now()

    def _result_now(self) -> RunResult | None:
        if (
            self._result is None
            and not self._unreadable
            and self.process.poll() is not None
            and self.result_file.exists()
        ):
            # The file is this server's own: written by the process it started, into a
            # directory only this user reads. Nothing a page sends is unpickled.
            try:
                loaded = pickle.loads(self.result_file.read_bytes())
            except _NOT_A_PICKLE as error:
                self._unreadable = (
                    f"the result file cannot be read: {type(error).__name__}: {error}"
                )
                return None
            if not isinstance(loaded, RunResult):
                self._unreadable = (
                    f"the result file holds a {type(loaded).__name__}, not the result of a run"
                )
                return None
            self._result = loaded
        return self._result

    def _remove_what_an_ended_write_left(self) -> None:
        """Remove the unfinished layout of the process of this run, which has ended.

        A process that is ended while it writes its layout leaves the file
        it wrote into behind. Its name holds the number of the process, so
        only files of this run are taken; a run that ended by itself has
        moved its file and left none. Asked more than once it finds nothing.
        """
        try:
            layout = Path((self.directory / LAYOUT_NAME_FILE).read_text(encoding="utf-8"))
        except (OSError, ValueError):  # the run ended before it knew where it writes
            return
        for left in unfinished_files_of(layout, self.process.pid):
            try:
                left.unlink()
            except OSError:  # gone meanwhile, or not ours to remove: it stays
                continue
            self.removed_unfinished.append(left)

    def state(self) -> StateOfRun:
        """Where the run is, for the page."""
        with self._lock:
            code = self.process.poll()
            self._read_log()
            if code is not None and self._ended is None:
                self._ended = time.monotonic()
                self._remove_what_an_ended_write_left()
            result = self._result_now()
            status: Literal["running", "done", "stopped", "lost"]
            if code is None:
                status = "running"
            elif result is not None:
                status = "done"
            elif self.stop_asked:
                status = "stopped"
            else:
                status = "lost"
            return StateOfRun(
                status=status,
                seconds=round((self._ended or time.monotonic()) - self.started, 1),
                stages=list(self._progress.stages),
                result=None if result is None else described(result),
                exit_code=code if status == "lost" else None,
                last_lines=list(self._progress.last_lines) if status == "lost" else [],
                note=self._unreadable if status == "lost" else "",
            )

    def stop(self) -> None:
        """End the process; returns when it has ended. A run that ended already is left as it is."""
        if self.process.poll() is not None:
            return
        self.stop_asked = True
        self.process.terminate()
        try:
            self.process.wait(_PATIENCE_S)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self._remove_what_an_ended_write_left()

    def discard(self) -> None:
        """End the process and remove the directory of the run. The written layout is not in it."""
        self.stop()
        shutil.rmtree(self.directory, ignore_errors=True)


def start(source: str, arguments: list[str]) -> Run:
    """Start a run of the circuit `source` with the arguments of the command line `arguments`.

    The process inherits the working directory, so a relative output
    directory is where the command line would put it.
    """
    directory = Path(tempfile.mkdtemp(prefix="photonic-router-run-"))
    result_file = directory / "result.pickle"
    with (directory / "run.log").open("wb") as log:
        process = subprocess.Popen(
            [
                sys.executable,
                "-u",  # the stages are read while the run goes on, so nothing may wait in a buffer
                "-m",
                "photonic_router.ui.child",
                str(os.getpid()),  # the child ends when this process has ended
                str(result_file),
                source,
                *arguments,
            ],
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    return Run(source=source, arguments=tuple(arguments), directory=directory, process=process)


class NoKLayoutError(LookupError):
    """KLayout is not installed where this server can start it, or it ended as soon as it began."""


def open_in_klayout(gds_file: Path) -> subprocess.Popen[bytes]:
    """Open `gds_file` in KLayout, as a program of its own that outlives the server.

    Returns the started program once it has lived for half a second: one
    that cannot open its window ends before that. A caller keeps it to
    know whether the file is still open (`Popen.poll`).

    Raises:
        NoKLayoutError: no program `klayout` is on the PATH, or it ended at once.
    """
    program = shutil.which("klayout")
    if program is None:
        raise NoKLayoutError(f"no program `klayout` is on the PATH; the file is {gds_file}")
    started = subprocess.Popen(
        [program, str(gds_file)],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    try:
        code = started.wait(_KLAYOUT_STARTS_S)
    except subprocess.TimeoutExpired:
        return started
    raise NoKLayoutError(f"`{program}` ended at once with exit code {code}; the file is {gds_file}")
