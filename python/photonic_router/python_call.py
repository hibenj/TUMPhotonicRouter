"""The call from Python: route the circuit in a file.

`run_file` and `route_file` route what `python -m photonic_router route
<file>` routes (decision record 0024): the `[flags]` and `[config]` of the
`.toml` beside the circuit are applied, and what the caller sets in
`config` and `options` goes over them, as a flag on the command line goes
over the `.toml`.
"""

from __future__ import annotations

import logging
from dataclasses import fields, is_dataclass, replace
from pathlib import Path
from typing import Any

from gdsfactory.component import Component

from photonic_router.circuit_error import CircuitError
from photonic_router.circuits import find_circuit
from photonic_router.circuits.reader import CircuitSource
from photonic_router.config import RoutingConfig
from photonic_router.flow import log_error_of_run, route_benchmark, run_benchmark
from photonic_router.flow_options import FlowOptions, LoadingOptions
from photonic_router.run_arguments import FlagError, flags_as_arguments, run_settings
from photonic_router.run_result import RunResult, result_without_a_run

_LOGGER = logging.getLogger(__name__)


def run_file(
    path: str | Path,
    config: RoutingConfig | None = None,
    options: FlowOptions | None = None,
    *,
    circuit_toml: bool = True,
) -> RunResult:
    """Route the circuit in the file `path`, write `build/routed_<name>.gds`, say how the run ended.

    The call from Python that returns in every case: the result holds the
    verdict, the written file and, for a run that ended by an error, its
    end and the text of the error (`run_result.RunResult`). A file that
    is not there, one that is not a circuit, and a `.toml` with a flag or
    a setting that cannot be taken are such ends too (`WRONG_INPUT`),
    with no run begun and no SUMMARY line printed. What is raised is a
    wrong call, not a run.

    The run is the one of the command line for the same file. A field of
    `config` or `options` that differs from the default of its class is
    what the caller set and is used; every other field is what the
    `.toml` beside the circuit says for it (`[config]` and `[flags]`),
    and the default where the `.toml` says nothing or is not there. A
    caller therefore cannot set a field back to its default over a
    `.toml` that sets it; `circuit_toml=False` leaves the `.toml` out, and
    the run is `config` and `options` as given. What was applied is
    logged in one line (`photonic_router.show_reports()` shows it).
    """
    try:
        found = find_circuit(str(path))
        config, options = settings_for(found, config, options, circuit_toml=circuit_toml)
    except CircuitError as unreadable:
        log_error_of_run(unreadable)
        return result_without_a_run(Path(str(path)).stem, unreadable)
    return run_benchmark(config, options)


def route_file(
    path: str | Path,
    config: RoutingConfig | None = None,
    options: FlowOptions | None = None,
    *,
    circuit_toml: bool = True,
) -> Component:
    """Route the circuit in the file `path` and write `build/routed_<name>.gds`.

    The same run as `run_file`, for a caller that wants the layout of a
    run in order and an error for every other run.

    Raises:
        CircuitError: there is no such file, it is not a circuit that
            can be read, or its `.toml` holds a flag or a setting that
            cannot be taken; no run began.
        RunNotInOrderError: the run finished and its verdict is `ok=no`;
            it carries the layout.
        Exception: the error that ended the run, as it was raised.
    """
    found = find_circuit(str(path))
    config, options = settings_for(found, config, options, circuit_toml=circuit_toml)
    return route_benchmark(config, options)


def settings_for(
    found: CircuitSource,
    config: RoutingConfig | None,
    options: FlowOptions | None,
    *,
    circuit_toml: bool = True,
) -> tuple[RoutingConfig, FlowOptions]:
    """The configuration and the options `found` is routed with from Python.

    What the caller set (a field that differs from its default) over what
    the `.toml` of the circuit sets (a field in which the command line
    with the `.toml` differs from the command line without it,
    `run_arguments.run_settings` both times).

    Raises:
        CircuitError: the `.toml` holds a flag or a setting that cannot
            be taken, or `describe-circuit`.
    """
    config = config or RoutingConfig()
    options = options or FlowOptions()
    if circuit_toml and (found.flags or found.settings):
        # the caller's choice of the tile router decides which flags of
        # the .toml apply, as `--preplaced-crossing-grids` does
        grids = options.preplaced_grids.preplaced_crossing_grids
        own = [*(["--preplaced-crossing-grids", "true"] if grids else []), _as_given(found)]
        try:
            with_toml = run_settings(
                own,
                toml_flags=flags_as_arguments(found.flags),
                toml_settings=found.settings,
                for_a_caller=True,
            )
        except FlagError as error:
            raise CircuitError(
                f"the `[flags]` of the `.toml` of '{found.name}': {error}"
            ) from error
        except ValueError as error:
            raise CircuitError(f"the `.toml` of '{found.name}': {error}") from error
        if with_toml.args.describe_circuit:
            raise CircuitError(
                "describe-circuit is a switch of the command line: with it in the `[flags]` "
                f"of the `.toml`, '{found.name}' would never be routed"
            )
        without = run_settings(own, toml_flags=[], toml_settings={}, for_a_caller=True)
        config = _laid_under(config, RoutingConfig(), with_toml.config, without.config)
        options = _laid_under(options, FlowOptions(), with_toml.options, without.options)
        _LOGGER.info(
            f"      - The .toml of '{found.name}' applied: "
            f"flags: {', '.join(found.flags) or 'none'}; "
            f"settings: {', '.join(found.settings) or 'none'}"
        )
    loading = LoadingOptions(benchmark_name=found.name, circuit_file=found.file)
    return config, replace(options, loading=loading)


def _as_given(found: CircuitSource) -> str:
    """The circuit as the command line names it: its file, or its name."""
    return found.name if found.file is None else str(found.file)


def _laid_under(given: Any, default: Any, toml: Any, plain: Any) -> Any:
    """`given` with every field the caller left at `default` taken from `toml` where it sets one.

    The four are values of one dataclass. The `.toml` sets a field when
    `toml` differs from `plain` in it. A field that is a dataclass is gone
    into, also one whose default is None when the caller gave a value for
    it (the configuration of the electrical stage): what the caller left
    at the default of that class is then taken from the `.toml`. Any
    other field is taken whole.
    """
    changes: list[tuple[str, Any]] = []
    for item in fields(given):
        mine, unset = getattr(given, item.name), getattr(default, item.name)
        theirs, bare = getattr(toml, item.name), getattr(plain, item.name)
        given_one = is_dataclass(mine)
        if unset is None and given_one:
            # the command line leaves such a field open where its flags say the default
            unset = type(mine)()
            theirs, bare = theirs or unset, bare or unset
        if all(is_dataclass(value) for value in (mine, unset, theirs, bare)):
            changes.append((item.name, _laid_under(mine, unset, theirs, bare)))
        elif theirs != bare and mine == unset:
            changes.append((item.name, theirs))
    return replace(given, **dict(changes))
