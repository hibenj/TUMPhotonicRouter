"""The check of the written GDS as a step of the flow (decision 0015).

A run with path-length matching that writes a GDS reads the file back and
checks it (`verify.gds_length_check`): the result goes into the run's log
in one line, into `build/verification/<benchmark>_gds_verification.json`
under `lengths`, into the layout's info (`gds_length_check`), into two
fields of the SUMMARY line (`gds_length_errors`, `plm_measured_spread_um`)
and into the verdict of the run (`flow_stats.parts_not_in_order`). A run with matching
that writes no file says in the same place of the log that it was not
checked.
"""

from __future__ import annotations

import logging
from pathlib import Path

from gdsfactory.component import Component
from gdsfactory.schematic import Schematic

from photonic_router.flow_stats import FlowRun
from photonic_router.records.route_types import RouteRustPipelineResult
from photonic_router.routing.products import MatchedLengths
from photonic_router.verify.gds_length_check import (
    GdsLengthCheck,
    MatchingToCheck,
    check_written_lengths,
)
from photonic_router.verify.gds_lengths import net_ends_of_schematic

_LOGGER = logging.getLogger(__name__)

#: start of the line a run with matching logs about the check of its file
GDS_LENGTH_CHECK = "gds length check:"

#: why a run that shows its layout has no file to check
SHOWN_NOT_WRITTEN = "the layout was shown in KLayout and no GDS was written"
#: why a run that ended by an error has none
ENDED_BEFORE_THE_GDS = "the run ended before a GDS was written"


def report_gds_not_checked(reason: str) -> None:
    """Say in the log that a run with matching was not checked, and why."""
    _LOGGER.info(f"      - {GDS_LENGTH_CHECK} not run ({reason})")


def check_written_gds(
    *,
    run: FlowRun,
    schematic: Schematic,
    route_result: RouteRustPipelineResult,
    routed_layout: Component,
    gds_file: Path | None,
    paths_written: bool = True,
) -> GdsLengthCheck | None:
    """Check the file a run with matching wrote; None when the run has no matching or no file.

    `schematic` is the circuit as it was routed; `paths_written` says
    whether the run wrote the centre-line paths (a file that then holds
    none fails the check). The verdict reads
    `stats.gds_length_failures`, the SUMMARY line that and
    `stats.gds_measured_spread_um`; a file that does not hold is also logged
    as a warning, one line per failure.
    """
    matched = route_result.matched
    if not isinstance(matched, MatchedLengths):
        return None
    if gds_file is None:
        report_gds_not_checked(SHOWN_NOT_WRITTEN)
        return None
    try:
        nets = net_ends_of_schematic(schematic)
    except ValueError as error:
        # the measure names a net by its name and its two ports
        check = GdsLengthCheck(str(gds_file), "path", (), (), True, (str(error),))
    else:
        check = check_written_lengths(
            gds_file,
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
            paths_written=paths_written,
        )
    _LOGGER.info(f"      - {check.log_line()}")
    for failure in check.failures:
        _LOGGER.warning(f"{GDS_LENGTH_CHECK} {failure}")
    report = Path("build") / "verification" / f"{run.benchmark_name.lower()}_gds_verification.json"
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text(check.report_json(), encoding="utf-8")
    _LOGGER.info(f"      - GDS length check JSON: {report}")
    routed_layout.info["gds_length_check"] = {**check.summary(), "path": str(report)}
    if run.stats is not None:
        run.stats.gds_length_failures = check.failures
        run.stats.gds_measured_spread_um = check.largest_judged_spread_um
        run.stats.step_times_s["gds_length_check"] = check.time_s
    return check
