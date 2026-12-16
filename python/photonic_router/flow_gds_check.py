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
"""

from __future__ import annotations

import json
import logging
import time
from dataclasses import dataclass
from pathlib import Path

from gdsfactory.component import Component
from gdsfactory.schematic import Schematic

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
from photonic_router.verify.gds_lengths import GdsFileView, net_ends_of_schematic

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


def check_written_gds(
    *,
    run: FlowRun,
    given: Schematic,
    schematic: Schematic,
    route_result: RouteRustPipelineResult,
    routed_layout: Component,
    gds_file: Path | None,
    paths_written: bool = True,
) -> WrittenGdsChecks:
    """Check the file a run wrote; nothing is checked when the run has no file.

    `given` is the circuit as the run was handed it, which the check of
    the circuit reads; `schematic` the circuit as it was routed, which
    the check of the lengths reads (it compares with the booked lengths
    of exactly those nets) and which runs only with matching.
    `paths_written` says whether the run wrote the centre-line paths (a
    file that then holds none fails the check of the lengths). The file
    is read once; its time is counted with the check of the circuit. The
    verdict reads `stats.gds_connectivity_failures` and
    `stats.gds_length_failures`, the SUMMARY line the latter and
    `stats.gds_measured_spread_um`; what does not hold is also logged as
    a warning, one line per finding.
    """
    matched = route_result.matched
    with_matching = isinstance(matched, MatchedLengths)
    if gds_file is None:
        report_gds_not_checked(SHOWN_NOT_WRITTEN, matching=with_matching)
        return WrittenGdsChecks()
    started = time.perf_counter()
    view: GdsFileView | str
    try:
        view = GdsFileView.read(gds_file)
    except ValueError as error:
        view = str(error)
    read_s = time.perf_counter() - started

    connectivity = _circuit_in_the_file(view, given, gds_file, read_s)
    _LOGGER.info(f"      - {connectivity.log_line()}")
    for finding in connectivity.findings:
        _LOGGER.warning(f"{GDS_CONNECTIVITY_CHECK} {finding.kind}: {finding.text}")
    report = json.loads(connectivity.report_json())

    lengths: GdsLengthCheck | None = None
    if isinstance(matched, MatchedLengths):
        lengths = _lengths_in_the_file(
            view, schematic, route_result, matched, gds_file, paths_written
        )
        _LOGGER.info(f"      - {lengths.log_line()}")
        for failure in lengths.failures:
            _LOGGER.warning(f"{GDS_LENGTH_CHECK} {failure}")
        report.update(json.loads(lengths.report_json()))

    file = Path("build") / "verification" / f"{run.benchmark_name.lower()}_gds_verification.json"
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(json.dumps(report, indent=2, sort_keys=True), encoding="utf-8")
    _LOGGER.info(f"      - GDS check JSON: {file}")
    if lengths is not None:
        routed_layout.info["gds_length_check"] = {**lengths.summary(), "path": str(file)}
    if run.stats is not None:
        run.stats.gds_connectivity_failures = tuple(
            f"{finding.kind}: {finding.text}" for finding in connectivity.findings
        )
        run.stats.step_times_s["gds_connectivity_check"] = float(sum(connectivity.times_s.values()))
        if lengths is not None:
            run.stats.gds_length_failures = lengths.failures
            run.stats.gds_measured_spread_um = lengths.largest_judged_spread_um
            run.stats.step_times_s["gds_length_check"] = lengths.time_s
    return WrittenGdsChecks(connectivity, lengths)
