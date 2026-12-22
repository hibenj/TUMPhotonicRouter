"""The result of one run as one value, and how a run ends.

A run ends in one of five ways (decision record 0022): in order, with a
result that is not in order, by a wrong input, by a net without a route,
or by a defect. `end_of_error` is the one place that sorts an error into
them; the command line takes its exit code from it (`cli.EXIT_CODE_OF`)
and `RunResult.end` is the same sorting, so a caller from Python and a
caller of the program read the same answer. The verdict is the one of
decision record 0006: `RunResult.ok` is the field `ok=` of the SUMMARY
line, and `RunResult.summary` holds the fields of that line as it is
printed.

What is in the value is meant as an interface. The counters and timings
of a run are not (decision record 0004) and are not in it.

The value holds no object of the run: no layout, no exception with its
frames, no option. It is frozen, can be hashed and compared, and can be
pickled, so it is what a run in another process sends back
(`RunResult`). The layout of a run is its written file, `gds_file`; a
caller in the same process that wants the layout object calls
`route_benchmark` or `route_file`, which return it.
"""

from __future__ import annotations

import enum
import traceback
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from types import MappingProxyType

from gdsfactory.component import Component

from photonic_router.circuit_error import CircuitError
from photonic_router.flow_stats import (
    RoutingFlowStats,
    parts_not_in_order,
    summary_fields,
    summary_line_of,
)
from photonic_router.flow_verification import ResultRefusedError
from photonic_router.plm.matching_failure import MatchingFailedError
from photonic_router.routing.no_route import NoRouteError


class RunEnd(enum.Enum):
    """How a run ended; the four that are not `IN_ORDER` are the rows of decision record 0022."""

    IN_ORDER = "in order"
    #: the run has a result and it is not in order (`ok=no`)
    NOT_IN_ORDER = "not in order"
    #: a circuit or a setting that cannot be taken
    WRONG_INPUT = "wrong input"
    #: a net finds no route
    NO_ROUTE = "no route"
    #: an error of no named class
    DEFECT = "defect"


class RunNotInOrderError(RuntimeError):
    """A run finished without an error and its verdict is `ok=no`.

    Raised by `route_benchmark` after the SUMMARY line is printed and the
    GDS is written, so that the exit code of a run says what the line says
    (decision record 0006). A run that ends by another error does not get
    this one on top. `routed_layout` is the layout of the run, for a caller
    that wants to look at it all the same.
    """

    def __init__(self, message: str, *, routed_layout: Component) -> None:
        super().__init__(message)
        self.routed_layout = routed_layout


def end_of_error(error: BaseException) -> RunEnd:
    """The end of a run that `error` ended (the table of decision record 0022).

    An error of no named class is a defect. `KeyboardInterrupt` and
    `SystemExit` end no run in this sense; a caller does not pass them.
    """
    if isinstance(error, RunNotInOrderError | MatchingFailedError | ResultRefusedError):
        return RunEnd.NOT_IN_ORDER
    if isinstance(error, CircuitError):
        return RunEnd.WRONG_INPUT
    if isinstance(error, NoRouteError):
        return RunEnd.NO_ROUTE
    return RunEnd.DEFECT


@dataclass(frozen=True)
class RunError:
    """The error that ended a run, as text: nothing of the run is held by it."""

    #: the name of the class of the error (`NoRoomAtChipEdgeError`); it says
    #: more than the end of the run does
    kind: str
    message: str
    #: the traceback as Python prints it, for a report of a defect
    traceback: str

    @classmethod
    def of(cls, error: BaseException) -> RunError:
        """The text of `error`."""
        return cls(
            kind=type(error).__name__,
            message=str(error),
            traceback="".join(traceback.format_exception(error)),
        )


@dataclass(frozen=True)
class RunResult:
    """What one run gave: its end, its verdict and its file.

    A value without an object of the run (see the module): it crosses a
    process boundary as it is.
    """

    #: the name of the circuit, as the outputs of the run are named
    name: str
    #: how the run ended; `IN_ORDER` exactly when `ok`
    end: RunEnd
    #: the parts of the run that are not in order, one phrase each, as the
    #: message of `RunNotInOrderError` lists them; empty exactly when `ok`
    not_in_order: tuple[str, ...]
    #: the fields of the SUMMARY line in its order, name and value as it is
    #: printed (`-` for a stage that did not run); read by name with `summary`
    summary_fields: tuple[tuple[str, str], ...]
    #: the error that ended the run; None when the run finished
    error: RunError | None = None
    #: the GDS the run wrote, as an absolute path; None when none was
    #: written (the run ended before, or the layout was shown in KLayout
    #: instead). The file is the layout of the run.
    gds_file: Path | None = None

    @property
    def ok(self) -> bool:
        """The verdict of the run (decision record 0006): every part asked for is in order."""
        return self.end is RunEnd.IN_ORDER

    @property
    def summary(self) -> Mapping[str, str]:
        """The fields of the SUMMARY line by name; `summary["ok"]` is the verdict. Read only."""
        return MappingProxyType(dict(self.summary_fields))

    @property
    def summary_line(self) -> str:
        """The SUMMARY line of the run, as the run printed it."""
        return summary_line_of(dict(self.summary_fields))

    def not_in_order_message(self) -> str:
        """The message of `RunNotInOrderError` for this run."""
        return f"{self.name}: the run is not in order: " + "; ".join(self.not_in_order)


def result_of_run(stats: RoutingFlowStats, *, error: Exception | None) -> RunResult:
    """The result of the run `stats` was filled by, which finished or ended by `error`.

    Called once per run, when the statistics are complete: the verdict,
    the parts and the SUMMARY line are computed here and nowhere else for
    this run.
    """
    parts = tuple(parts_not_in_order(stats))
    if error is not None:
        end = end_of_error(error)
    elif parts:
        end = RunEnd.NOT_IN_ORDER
    else:
        end = RunEnd.IN_ORDER
    return RunResult(
        name=stats.benchmark_name or "",
        end=end,
        not_in_order=parts,
        summary_fields=tuple(summary_fields(stats).items()),
        error=None if error is None else RunError.of(error),
        gds_file=None if stats.gds_file is None else stats.gds_file.resolve(),
    )


def result_without_a_run(name: str, error: Exception) -> RunResult:
    """The result for a circuit that no run began for, because `error` came first.

    A file that is not there, or one that is not a circuit: the same value
    a run gives, with the fields of a SUMMARY line no stage filled.
    """
    return result_of_run(RoutingFlowStats(benchmark_name=name, run_failed=True), error=error)
