"""The router's command line.

    python -m photonic_router route <benchmark> [flags]

`main` is the whole entry point: it has `run_arguments.run_settings` parse
the arguments over the benchmark's own stable block into the two objects
the flow is configured with, a `RoutingConfig` and a `FlowOptions`, says
what was applied, and calls `photonic_router.flow.route_benchmark`.
`run_as_program` turns the end of the run into the exit code. Nothing
else in the flow sees a command line.

`routing_flow.py` in the repository root is a shim over this module, so
`python routing_flow.py <benchmark> [flags]` keeps working unchanged (the
reproduction scripts and the benchmark stable blocks use it).
"""

from __future__ import annotations

import argparse
import sys
import traceback
from collections.abc import Callable

from gdsfactory.component import Component

from photonic_router.circuits import CircuitError, describe, find_circuit
from photonic_router.config_loading import differences_from_defaults
from photonic_router.flow import route_benchmark
from photonic_router.reporting import show_reports
from photonic_router.run_arguments import (
    alias_notes,
    build_arg_parser,
    load_benchmark_defaults,
    run_settings,
)
from photonic_router.run_result import RunEnd, end_of_error

#: The exit codes of a run that is not in order, written here only (decision
#: record 0022). 0 is a run that is in order (`ok=yes`).
EXIT_RESULT_NOT_IN_ORDER = 1  #: the run has a result and it is not in order (`ok=no`)
EXIT_WRONG_INPUT = 2  #: a circuit, a flag or a setting that cannot be taken; argparse's code
EXIT_NO_ROUTE_FOUND = 3  #: a net finds no route
EXIT_INTERNAL_DEFECT = 70  #: an error of no named class (`EX_SOFTWARE` of sysexits.h)

#: the exit code of each end of a run; `run_result.end_of_error` says which
#: end an error is, for the program and for `RunResult.end` alike
EXIT_CODE_OF: dict[RunEnd, int] = {
    RunEnd.IN_ORDER: 0,
    RunEnd.NOT_IN_ORDER: EXIT_RESULT_NOT_IN_ORDER,
    RunEnd.WRONG_INPUT: EXIT_WRONG_INPUT,
    RunEnd.NO_ROUTE: EXIT_NO_ROUTE_FOUND,
    RunEnd.DEFECT: EXIT_INTERNAL_DEFECT,
}


def _benchmark_stable_defaults(argv: list[str] | None) -> tuple[list[str], dict[str, str]]:
    """The selected benchmark's defaults from `benchmarks/<name>.toml`.

    A benchmark may declare the configuration it is known to route cleanly
    with. Those flags become the CLI defaults for that benchmark: they are
    parsed first, so anything given explicitly on the command line still wins
    (argparse keeps the last occurrence). `benchmark_photonic.py` and the
    tests pass their flags explicitly and are unaffected."""
    probe = argparse.ArgumentParser(add_help=False)
    probe.add_argument("benchmark", nargs="?")
    known, _ = probe.parse_known_args(sys.argv[1:] if argv is None else argv)
    if not known.benchmark:
        return [], {}
    return load_benchmark_defaults(known.benchmark)


def main(argv: list[str] | None = None) -> Component:
    """Route the benchmark the command line names and return the routed layout.

    `argv` is the argument list without the program name; None reads
    `sys.argv[1:]`. Three groups of flags are parsed in this order, so that a
    later group overrides an earlier one: the benchmark's stable flags
    (`benchmarks/<name>.toml`, filtered by `stable_flags_for_configuration`),
    the flags `--configuration` expands to, and the caller's own. The
    benchmark's `[config]` table is turned into the `RoutingConfig` by
    `build_config`. Prints one line per group that was applied.

    With `--describe-circuit true` nothing is routed: the command line and
    the configuration are checked as for a run, the report of the circuit is
    printed alone (`circuits.describe`) and the program ends with
    `SystemExit(0)`. The switch is refused in the `[flags]` of a `.toml`.

    Raises `SystemExit` (argparse) on an invalid command line, `SystemExit(2)`
    after `error: <message>` for a setting of `--set` or of the `[config]`
    table that is not known or whose value does not fit, `CircuitError`
    for a circuit that cannot be read as it was given, and whatever
    `route_benchmark` raises.
    """
    show_reports()
    user_argv = sys.argv[1:] if argv is None else list(argv)
    toml_flags, benchmark_settings = _benchmark_stable_defaults(argv)
    try:
        settings = run_settings(user_argv, toml_flags=toml_flags, toml_settings=benchmark_settings)
    except ValueError as error:
        sys.stderr.write(f"error: {error}\n")
        raise SystemExit(EXIT_WRONG_INPUT) from error  # as a wrong flag is
    args, config = settings.args, settings.config
    stable_flags = list(settings.stable_flags)
    configuration_argv = list(settings.configuration_flags)
    if args.describe_circuit:
        if not build_arg_parser().parse_args(user_argv).describe_circuit:
            raise CircuitError(
                "describe-circuit is a switch of the command line: with it in the `[flags]` "
                f"of the `.toml`, '{args.benchmark}' would never be routed"
            )
        print(describe(find_circuit(args.benchmark)))
        raise SystemExit(0)
    if stable_flags:
        print(f"      - Benchmark stable defaults applied: {' '.join(stable_flags)}")
    if benchmark_settings:
        print(f"      - Benchmark settings applied: {' '.join(sorted(benchmark_settings))}")
    for note in alias_notes(stable_flags + user_argv):
        print(f"      - {note}")
    if configuration_argv:
        print(
            f"      - Configuration '{args.configuration}' flags applied: "
            f"{' '.join(configuration_argv)}"
        )
    differences = differences_from_defaults(config)
    if differences:
        print(
            "      - Settings that differ from their defaults: "
            + ", ".join(f"{path}={value!r}" for path, value in differences)
        )
    return route_benchmark(config, settings.options)


def run_as_program(entry: Callable[[], object] = main) -> None:
    """Run `entry` as the program: how the run ends becomes the exit code.

    Which end an error is, is sorted by `run_result.end_of_error`, the
    sorting `RunResult.end` has too; `EXIT_CODE_OF` gives its code.
    The four ends that are not exit code 0 (decision record 0022), the
    first three with one line `error: <message>` on standard error and no
    traceback:

    - `EXIT_RESULT_NOT_IN_ORDER`: the run finished and is `ok=no`
      (`RunNotInOrderError`), its path-length matching failed its
      acceptance (`MatchingFailedError`, with the text of the failure), or
      the verifier refused the result before the GDS was written
      (`ResultRefusedError`).
    - `EXIT_WRONG_INPUT`: a circuit that cannot be read as it was given
      (`CircuitError`) or whose nets name what the layout does not have or
      one port twice (its subclass `CircuitContentError`); the code
      argparse gives a wrong flag and `main` a wrong `--set`.
    - `EXIT_NO_ROUTE_FOUND`: a net finds no route (`NoRouteError`; with
      the cause when one is known, issue 180).
    - `EXIT_INTERNAL_DEFECT`: an error of no named class. It keeps its
      traceback, followed by one line `internal error: <Type>: <message>`.

    The last one is an exception to rule 4.9 of
    `docs/standards/CODING.md` (no blind `except`), the one that ends the
    program (`flow._run` is the other of the package and ends a run): a
    defect is by
    definition the error nobody named, and only the outermost frame of the
    program can give it an exit code of its own. `KeyboardInterrupt` and
    `SystemExit` are not caught. The three entry points (`routing_flow.py`,
    `python -m photonic_router`, `python -m photonic_router.cli`) all go
    through here.
    """
    try:
        entry()
    except Exception as error:  # noqa: BLE001 (the end of a defect; see the docstring)
        end = end_of_error(error)
        if end is RunEnd.DEFECT:
            traceback.print_exc()
            first_line = next(iter(str(error).splitlines()), "")
            sys.stderr.write(f"internal error: {type(error).__name__}: {first_line}\n")
        else:
            sys.stderr.write(f"error: {error}\n")
        raise SystemExit(EXIT_CODE_OF[end]) from None


if __name__ == "__main__":
    run_as_program()
