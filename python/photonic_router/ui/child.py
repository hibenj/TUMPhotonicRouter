"""The process a run of the page happens in: `python -m photonic_router.ui.child`.

    python -m photonic_router.ui.child <pid of the server> <result file> <circuit> [arguments]

The arguments are those of the command line.

A run can take minutes and gigabytes and must be endable, so the server
starts it as a process of its own and ends that process to stop it. The
process prints what a run of the command line prints (the server reads the
stages from it) and writes the result of the run, a `run_result.RunResult`,
pickled into `<result file>`: the value was made to cross a process
boundary. The file appears whole or not at all.

The run is the one of the command line for the same arguments: the `.toml`
beside the circuit under the arguments, by `run_arguments.run_settings`.

The process does not outlive the server that started it, however that
server ends (`end_with_the_parent`): a run left alone would go on for
minutes with gigabytes and nobody to read its result.
"""

from __future__ import annotations

import ctypes
import logging
import os
import pickle
import signal
import sys
import threading
import time
from pathlib import Path

from photonic_router.circuits import CircuitError
from photonic_router.flow import log_error_of_run, run_benchmark
from photonic_router.reporting import show_reports
from photonic_router.run_arguments import load_benchmark_defaults, run_settings, what_was_applied
from photonic_router.run_result import RunResult, result_without_a_run

_LOGGER = logging.getLogger(__name__)


def result_of(source: str, arguments: list[str]) -> RunResult:
    """Route the circuit `source` with the arguments of the command line `arguments`.

    Returns in every case. A circuit that cannot be read, a flag that is
    not known and a value that does not fit are results with
    `WRONG_INPUT` and no run begun; for the two of the arguments the error
    in the result is a `CircuitError` that carries the message of the
    parser, since that is the class a wrong input of a run has.
    """
    name = Path(source).stem
    try:
        toml_flags, toml_settings = load_benchmark_defaults(source)
        settings = run_settings(
            [source, *arguments],
            toml_flags=toml_flags,
            toml_settings=toml_settings,
            for_a_caller=True,
        )
    except CircuitError as unreadable:
        log_error_of_run(unreadable)
        return result_without_a_run(name, unreadable)
    except ValueError as wrong:  # a flag or a setting that cannot be taken
        refused = CircuitError(f"the settings of the page: {wrong}")
        log_error_of_run(refused)
        return result_without_a_run(name, refused)
    for line in what_was_applied(settings, arguments, toml_settings):
        _LOGGER.info(line)
    return run_benchmark(settings.config, settings.options)


#: `prctl(PR_SET_PDEATHSIG, ...)` of Linux: the signal this process gets when its parent ends
_PR_SET_PDEATHSIG = 1
#: seconds between two looks at the parent
_LOOK_EVERY_S = 1.0


def end_with_the_parent(parent: int) -> None:
    """Have this process end when the process `parent`, which started it, has ended.

    On Linux the system sends SIGTERM at the moment the parent ends,
    whatever it ended by and whatever this process is doing. Everywhere, a
    thread also looks once a second whether `parent` is still the parent
    and ends the process when it is not: that covers the other systems,
    and a parent that ended before the line above ran. The thread cannot
    run while a call into the kernel of the router holds the interpreter,
    so on Linux it is the second line of defence, not the first.
    """
    if sys.platform == "linux":
        try:
            ctypes.CDLL(None).prctl(_PR_SET_PDEATHSIG, int(signal.SIGTERM))
        except (OSError, AttributeError):  # a C library without prctl: the thread remains
            _LOGGER.debug("prctl is not available; the parent is watched by a thread only")

    def watch() -> None:
        while os.getppid() == parent:
            time.sleep(_LOOK_EVERY_S)
        os.kill(os.getpid(), signal.SIGTERM)

    threading.Thread(target=watch, name="parent-watch", daemon=True).start()


def write_whole(result: RunResult, file: Path) -> None:
    """Write `result` pickled into `file` so that a reader sees all of it or no file."""
    unfinished = file.with_name(file.name + ".part")
    unfinished.write_bytes(pickle.dumps(result))
    os.replace(unfinished, file)


#: the arguments the process needs: the server, the result file, the circuit
_NEEDED = 3


def main(argv: list[str] | None = None) -> int:
    """Run as the module docstring says; the exit code is 0 when a result was written."""
    arguments = sys.argv[1:] if argv is None else list(argv)
    if len(arguments) < _NEEDED or not arguments[0].isdigit():
        sys.stderr.write(
            "usage: python -m photonic_router.ui.child <pid of the server> <result file> <circuit> ...\n"
        )
        return 2
    end_with_the_parent(int(arguments[0]))
    show_reports()
    result = result_of(arguments[2], arguments[3:])
    sys.stdout.flush()
    write_whole(result, Path(arguments[1]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
