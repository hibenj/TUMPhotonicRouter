"""The checks of the written GDS as a step of the flow (decisions 0015 and 0023).

A run that writes a GDS reads the file back once (`GdsFileView`) and
checks it twice over that one view:

- **The circuit** (`verify.gds_connectivity`, decision 0023), in every
  such run: the nets of the circuit as the run was given it, never a
  record of the routing. The result goes into the run's log in one line,
  into `build/verification/<benchmark>_gds_verification.json` under
  `connectivity`, into `RoutingFlowStats.gds_connectivity_failures` and
  from there into the verdict of the run (`flow_stats.parts_not_in_order`).
  The SUMMARY line has no field for it: `ok=no` and the phrase of the
  verdict say it.
- **The lengths** (`verify.gds_length_check`, decision 0015), in a run
  with path-length matching: into the log in one line, into the same
  report under `lengths`, into the layout's info (`gds_length_check`),
  into two fields of the SUMMARY line (`gds_length_errors`,
  `plm_measured_spread_um`) and into the verdict.

A run that writes no file says in the same place of the log that it was
not checked, once for the circuit and, with matching, once for the lengths.
A run that was stopped after one route for debugging
(`debug_stop_after_route_index`) writes a file that holds only the nets
routed up to it: the check of the circuit is not made on it, and the
log says so (a direction of 2026-12-16; no other setting turns the
check off).
"""

from __future__ import annotations

import json
import logging
import time
from dataclasses import dataclass
from pathlib import Path

from gdsfactory.component import Component
from gdsfactory.schematic import Schematic

from photonic_router.circuits.gds_source import OWN_SHAPES_INSTANCE
from photonic_router.flow_stats import FlowRun
from photonic_router.records.route_types import RouteRustPipelineResult
from photonic_router.routing.products import MatchedLengths
from photonic_router.verify.gds_connectivity import (
    GdsConnectivityCheck,
    check_connectivity,
    not_checked,
)
from photonic_router.verify.gds_length_check import (
    GdsLengthCheck,
    MatchingToCheck,
    check_read_lengths,
)
from photonic_router.verify.gds_lengths import (
    GdsFileView,
    given_top_shapes,
    net_ends_of_schematic,
)

_LOGGER = logging.getLogger(__name__)

#: start of the line a run logs about the check of the circuit in its file
GDS_CONNECTIVITY_CHECK = "gds connectivity check:"
#: start of the line a run with matching logs about the check of the lengths in its file
GDS_LENGTH_CHECK = "gds length check:"

#: why a run that shows its layout has no file to check
SHOWN_NOT_WRITTEN = "the layout was shown in KLayout and no GDS was written"
#: why a run that ended by an error has none
ENDED_BEFORE_THE_GDS = "the run ended before a GDS was written"


@dataclass(frozen=True)
class WrittenFile:
    """The file a run wrote, as far as its checks need to know it."""

    #: None for a run that showed its layout and wrote no file
    path: Path | None
    #: whether the run wrote the centre-line paths (a file that then holds
    #: none fails the check of the lengths)
    paths_written: bool = True
    #: set when the run was stopped after one route for debugging: the
    #: file then holds only the nets routed up to it
    debug_stop_after_route_index: int | None = None


@dataclass(frozen=True)
class WrittenGdsChecks:
    """What `check_written_gds` found; a check that did not run is None."""

    connectivity: GdsConnectivityCheck | None = None
    lengths: GdsLengthCheck | None = None


def report_gds_not_checked(reason: str, *, matching: bool) -> None:
    """Say in the log that the file of a run was not checked, and why.

    One line for the check of the circuit; with `matching` one for the
    check of the lengths as well.
    """
    _LOGGER.info(f"      - {GDS_CONNECTIVITY_CHECK} not run ({reason})")
    if matching:
        _LOGGER.info(f"      - {GDS_LENGTH_CHECK} not run ({reason})")


def _circuit_in_the_file(
    view: GdsFileView | str, given: Schematic, gds_file: Path, read_s: float
) -> GdsConnectivityCheck:
    """The check of the circuit as given on the view, or why it was not made."""
    if isinstance(view, str):
        return not_checked(gds_file, view, read_s)
    try:
        nets = net_ends_of_schematic(given)
    except ValueError as error:
        # the check names a net by its name and its two ports
        return not_checked(gds_file, str(error), read_s)
    return check_connectivity(view, nets, set(given.netlist.instances), gds_file, read_s)


def _lengths_in_the_file(
    view: GdsFileView | str,
    schematic: Schematic,
    route_result: RouteRustPipelineResult,
    matched: MatchedLengths,
    gds_file: Path,
    paths_written: bool,
) -> GdsLengthCheck:
    """The check of the lengths of the circuit as routed on the view, or why it was not made."""
    if isinstance(view, str):
        return GdsLengthCheck(str(gds_file), "path", (), (), True, (view,))
    try:
        nets = net_ends_of_schematic(schematic)
    except ValueError as error:
        # the measure names a net by its name and its two ports
        return GdsLengthCheck(str(gds_file), "path", (), (), True, (str(error),))
    return check_read_lengths(
        view,
        nets,
        {
            str(record.net_name): float(record.total_length_um)
            for record in route_result.debug_artifacts.routed_net_records
        },
        MatchingToCheck(
            analysis=matched.analysis,
            declared_unmatched=frozenset(matched.declared_unmatched_groups),
            output_scope=matched.output_scope,
        ),
        gds_file,
        paths_written=paths_written,
    )


def gds_check_report_file(output_directory: Path, benchmark_name: str) -> Path:
    """Where the run `benchmark_name` writes the report of this check below `output_directory`.

    One name for every run of a circuit. The one place that says it: the
    writer below and a reader of the report (`ui.result_data`) ask here.
    """
    return output_directory / "verification" / f"{benchmark_name.lower()}_gds_verification.json"


def _report(run: FlowRun, routed_layout: Component, checks: WrittenGdsChecks) -> None:
    """Log what the checks found, write their report and fill the statistics of the run."""
    connectivity, lengths = checks.connectivity, checks.lengths
    report = {}
    if connectivity is not None:
        _LOGGER.info(f"      - {connectivity.log_line()}")
        for finding in connectivity.findings:
            _LOGGER.warning(f"{GDS_CONNECTIVITY_CHECK} {finding.kind}: {finding.text}")
        report.update(json.loads(connectivity.report_json()))
    if lengths is not None:
        _LOGGER.info(f"      - {lengths.log_line()}")
        for failure in lengths.failures:
            _LOGGER.warning(f"{GDS_LENGTH_CHECK} {failure}")
        report.update(json.loads(lengths.report_json()))
    file = gds_check_report_file(run.output_directory, run.benchmark_name)
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(json.dumps(report, indent=2, sort_keys=True), encoding="utf-8")
    _LOGGER.info(f"      - GDS check JSON: {file}")
    if lengths is not None:
        routed_layout.info["gds_length_check"] = {**lengths.summary(), "path": str(file)}
    if run.stats is not None and connectivity is not None:
        run.stats.gds_connectivity_failures = tuple(
            f"{finding.kind}: {finding.text}" for finding in connectivity.findings
        )
        run.stats.step_times_s["gds_connectivity_check"] = float(sum(connectivity.times_s.values()))
    if run.stats is not None and lengths is not None:
        run.stats.gds_length_failures = lengths.failures
        run.stats.gds_measured_spread_um = lengths.largest_judged_spread_um
        run.stats.step_times_s["gds_length_check"] = lengths.time_s


def check_written_gds(
    *,
    run: FlowRun,
    given: Schematic,
    schematic: Schematic,
    route_result: RouteRustPipelineResult,
    routed_layout: Component,
    written: WrittenFile,
    given_gds: Path | None = None,
) -> WrittenGdsChecks:
    """Check the file a run wrote; nothing is checked when the run has no file.

    `given` is the circuit as the run was handed it, which the check of
    the circuit reads; `schematic` the circuit as it was routed, which
    the check of the lengths reads (it compares with the booked lengths
    of exactly those nets) and which runs only with matching. The file
    is read once; its time is counted with the check of the circuit. With
    `written.debug_stop_after_route_index` set the check of the circuit
    is not made (module docstring). `given_gds` is the file of a circuit
    read from a GDS: what its top cell draws on the route layer is part
    of the circuit as given and no route (`GdsFileView.read`); when that
    file cannot be read any more, or has no single top cell, the check
    of the circuit is the one finding `not_checked` with the reason. The
    verdict reads `stats.gds_connectivity_failures` and
    `stats.gds_length_failures`, the SUMMARY line the latter and
    `stats.gds_measured_spread_um`; what does not hold is also logged as
    a warning, one line per finding.
    """
    matched = route_result.matched
    with_matching = isinstance(matched, MatchedLengths)
    gds_file = written.path
    debug_stop_after_route_index = written.debug_stop_after_route_index
    if gds_file is None:
        report_gds_not_checked(SHOWN_NOT_WRITTEN, matching=with_matching)
        return WrittenGdsChecks()
    if debug_stop_after_route_index is not None:
        _LOGGER.info(
            f"      - {GDS_CONNECTIVITY_CHECK} not run (debug stop after route index "
            f"{debug_stop_after_route_index}; the file holds only the nets routed up to it)"
        )
        if not with_matching:
            return WrittenGdsChecks()
    started = time.perf_counter()
    view: GdsFileView | str
    # why the given file does not say what its top cell draws; the check of
    # the circuit is then not made, the check of the lengths does not need it
    given_unknown = ""
    given_top = None
    try:
        given_top = None if given_gds is None else given_top_shapes(given_gds, OWN_SHAPES_INSTANCE)
    except ValueError as error:
        given_unknown = str(error)
    try:
        view = GdsFileView.read(gds_file, given_top=given_top)
    except ValueError as error:
        view = str(error)
    read_s = time.perf_counter() - started

    connectivity: GdsConnectivityCheck | None = None
    if debug_stop_after_route_index is None:
        connectivity = _circuit_in_the_file(given_unknown or view, given, gds_file, read_s)
    lengths: GdsLengthCheck | None = None
    if isinstance(matched, MatchedLengths):
        lengths = _lengths_in_the_file(
            view, schematic, route_result, matched, gds_file, written.paths_written
        )
    checks = WrittenGdsChecks(connectivity, lengths)
    _report(run, routed_layout, checks)
    return checks
