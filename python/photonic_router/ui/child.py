"""The process a run of the page happens in: `python -m photonic_router.ui.child`.

    python -m photonic_router.ui.child <result file> <circuit> [arguments of the command line]

A run can take minutes and gigabytes and must be endable, so the server
starts it as a process of its own and ends that process to stop it. The
process prints what a run of the command line prints (the server reads the
stages from it) and writes the result of the run, a `run_result.RunResult`,
pickled into `<result file>`: the value was made to cross a process
boundary. The file appears whole or not at all.

The run is the one of the command line for the same arguments: the `.toml`
beside the circuit under the arguments, by `run_arguments.run_settings`.
"""

from __future__ import annotations

import logging
import os
import pickle
import sys
from pathlib import Path

from photonic_router.circuits import CircuitError
from photonic_router.flow import log_error_of_run, run_benchmark
from photonic_router.reporting import show_reports
from photonic_router.run_arguments import load_benchmark_defaults, run_settings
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
    if settings.stable_flags:
        _LOGGER.info(
            f"      - Benchmark stable defaults applied: {' '.join(settings.stable_flags)}"
        )
    if settings.configuration_flags:
        _LOGGER.info(
            f"      - Configuration flags applied: {' '.join(settings.configuration_flags)}"
        )
    return run_benchmark(settings.config, settings.options)


def write_whole(result: RunResult, file: Path) -> None:
    """Write `result` pickled into `file` so that a reader sees all of it or no file."""
    unfinished = file.with_name(file.name + ".part")
    unfinished.write_bytes(pickle.dumps(result))
    os.replace(unfinished, file)


def main(argv: list[str] | None = None) -> int:
    """Run as the module docstring says; the exit code is 0 when a result was written."""
    arguments = sys.argv[1:] if argv is None else list(argv)
    if len(arguments) < 2:
        sys.stderr.write("usage: python -m photonic_router.ui.child <result file> <circuit> ...\n")
        return 2
    show_reports()
    result = result_of(arguments[1], arguments[2:])
    sys.stdout.flush()
    write_whole(result, Path(arguments[0]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
