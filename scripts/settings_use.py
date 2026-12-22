#!/usr/bin/env python3
"""Who sets each setting: the table of design note 0004, section 4.3.

For every setting of `RoutingConfig`, the script counts the tracked files
that set it, by where they lie: the `[config]` tables of the benchmarks,
the scripts of today, the experiments (records of their day) and the tests.
A file sets a setting by its path, `--set <path>=` or a key of a `[config]`
table. The experiments were run when a setting was set by an environment
variable, so there the name of that variable counts as well
(`FORMER_VARIABLES`, a record that is not added to). From the counts the
script proposes a class: one of the three of the design note, or
`diagnostic` for the settings the note lists apart:

* `user`: a benchmark sets it, or the command line has a flag of its name;
* `expert`: a script or an experiment sets it;
* `diagnostic`: it lies in a group of diagnostics and changes no result;
* `constant?`: nothing but tests sets it. The question mark is meant: the
  class is a proposal, and a setting becomes a constant only by a decision.

Usage: scripts/settings_use.py            prints the table as Markdown
"""

from __future__ import annotations

import contextlib
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "python"))

from photonic_router.config import RoutingConfig
from photonic_router.setting_values import setting_paths

PREFIX = "PHOTONIC_ROUTER_"

#: Where a file that sets a setting lies, in the order of the columns.
PLACES = {
    "benchmarks": ("benchmarks/",),
    "scripts": ("scripts/", ".github/", "docs/reproduction/"),
    "experiments": ("experiments/",),
    "tests": ("tests/",),
}

#: The groups whose settings only trace or dump.
DIAGNOSTIC_GROUPS = (("router", "diagnostics"), ("diagnostics",))

#: The environment variables that set a setting until they were removed,
#: without their prefix `PHOTONIC_ROUTER_`. The records under `experiments/`
#: name them. A setting added since has no entry.
FORMER_VARIABLES: dict[str, tuple[str, ...]] = {
    "router.negotiation.budget_first": ("NEGOTIATED_BUDGET_FIRST",),
    "router.negotiation.budget_first_retry": ("NEGOTIATED_BUDGET_FIRST_RETRY",),
    "router.negotiation.budget_retry": ("NEGOTIATED_BUDGET_RETRY",),
    "router.negotiation.crossing_free_unplanned": ("NEGOTIATED_CROSSING_FREE_UNPLANNED",),
    "router.negotiation.disable_braid_repair": ("DISABLE_BRAID_REPAIR",),
    "router.negotiation.disable_source_column_widening": (
        "NEGOTIATED_DISABLE_SOURCE_COLUMN_WIDENING",
    ),
    "router.negotiation.disable_post_ripup_guidance": ("NEGOTIATED_DISABLE_POST_RIPUP_GUIDANCE",),
    "router.negotiation.disable_simple_route_probe": ("NEGOTIATED_DISABLE_SIMPLE_ROUTE_PROBE",),
    "router.negotiation.history_on_first_attempt": ("NEGOTIATED_HISTORY_ON_FIRST_ATTEMPT",),
    "router.search.astar_timeout_ms": (
        "ASTAR_TIMEOUT_MS",
        "ASTAR_TIMEOUT_S",
    ),
    "router.search.max_dense_states": ("MAX_DENSE_STATES",),
    "router.search.long_straight_congestion_weight": ("LONG_STRAIGHT_CONGESTION_WEIGHT",),
    "router.search.engine": ("SEARCH_ENGINE",),
    "router.diagnostics.native_progress": ("NATIVE_PROGRESS",),
    "router.diagnostics.native_repair_diag": ("NATIVE_REPAIR_DIAG",),
    "router.diagnostics.search_failure_diag": ("SEARCH_FAILURE_DIAG",),
    "router.diagnostics.search_failure_map": ("SEARCH_FAILURE_MAP",),
    "router.diagnostics.chain_diag": ("CHAIN_DIAG",),
    "router.diagnostics.hot_loop_timing": ("HOT_LOOP_TIMING",),
    "router.diagnostics.window_reachability_diag": ("WINDOW_REACHABILITY_DIAG",),
    "router.diagnostics.move_diag": ("MOVE_DIAG",),
    "router.diagnostics.move_diag_cell": ("MOVE_DIAG",),
    "router.diagnostics.pop_diag_below_y": ("POP_DIAG_BELOW_Y",),
    "router.diagnostics.probe_cells": ("PROBE_CELLS",),
    "router.diagnostics.trace_crossing": ("TRACE_CROSSING",),
    "router.diagnostics.trace_crossing_net": ("TRACE_CROSSING_NET",),
    "router.diagnostics.trace_crossing_candidates": ("TRACE_CROSSING_CANDIDATES",),
    "router.diagnostics.trace_crossing_candidate_max": ("TRACE_CROSSING_CANDIDATE_MAX",),
    "router.diagnostics.trace_crossing_level1": ("TRACE_CROSSING_LEVEL1",),
    "router.diagnostics.trace_crossing_pending": ("TRACE_CROSSING_PENDING",),
    "router.diagnostics.trace_crossing_pending_threshold": ("TRACE_CROSSING_PENDING_THRESHOLD",),
    "router.diagnostics.trace_crossing_perp_reject_threshold": (
        "TRACE_CROSSING_PERP_REJECT_THRESHOLD",
    ),
    "router.diagnostics.trace_partner_net": ("TRACE_PARTNER_NET",),
    "router.diagnostics.trace_plain_route_net": ("TRACE_PLAIN_ROUTE_NET",),
    "router.diagnostics.trace_endpoint_bump_nets": ("TRACE_ENDPOINT_BUMP_NETS",),
    "router.diagnostics.trace_endpoint_correction_net": ("TRACE_ENDPOINT_CORRECTION_NET",),
    "router.diagnostics.crossing_mismatch_dump": ("CROSSING_MISMATCH_DUMP",),
    "router.diagnostics.crossing_mismatch_dump_net": ("CROSSING_MISMATCH_DUMP",),
    "router.diagnostics.crossing_mismatch_fatal": ("CROSSING_MISMATCH_FATAL",),
    "router.diagnostics.analysis_crossing_partner_counters": (
        "ANALYSIS_CROSSING_PARTNER_COUNTERS",
    ),
    "crossing_plan.collision_crossing_search_loss_um": ("COLLISION_CROSSING_SEARCH_LOSS_UM",),
    "crossing_plan.planned_crossing_search_loss_um": ("PLANNED_CROSSING_SEARCH_LOSS_UM",),
    "crossing_grid.band_margin_um": ("CROSSING_GRID_BAND_MARGIN_UM",),
    "crossing_grid.bend_radius_um": ("CROSSING_GRID_BEND_RADIUS_UM",),
    "crossing_grid.column_lead_um": ("CROSSING_GRID_COLUMN_LEAD_UM",),
    "crossing_grid.column_pitch_um": ("CROSSING_GRID_COLUMN_PITCH_UM",),
    "crossing_grid.corner_margin_um": ("CROSSING_GRID_CORNER_MARGIN_UM",),
    "crossing_grid.router_layers": ("CROSSING_GRID_ROUTER_LAYERS",),
    "crossing_grid.trace_column_grid": ("TRACE_COLUMN_GRID",),
    "fanout.dense_fanout_instances": ("DENSE_FANOUT_INSTANCES",),
    "fanout.dense_fanout_min_ports": ("DENSE_FANOUT_MIN_PORTS",),
    "fanout.fanout_access_mode": ("FANOUT_ACCESS_MODE",),
    "fanout.fanout_stub_bend_degrees": ("FANOUT_STUB_BEND_DEGREES",),
    "fanout.fanout_stub_forward_cells": ("FANOUT_STUB_FORWARD_CELLS",),
    "fanout.fanout_stub_x_offset_cells": ("FANOUT_STUB_X_OFFSET_CELLS",),
    "fanout.stub_port_lane_half_width_cells": ("STUB_PORT_LANE_HALF_WIDTH_CELLS",),
    "fanout.stub_port_lane_length_cells": ("STUB_PORT_LANE_LENGTH_CELLS",),
    "search.min_bend_weight": ("MIN_BEND_WEIGHT",),
    "search.heap_tie_breaker": ("HEAP_TIE_BREAKER",),
    "search.long_straight_exempt_dense_fanout": ("LONG_STRAIGHT_EXEMPT_DENSE_FANOUT",),
    "search.routing_window_max_expansions": ("ROUTING_WINDOW_MAX_EXPANSIONS",),
    "search.routing_window_fallback_full_grid": ("ROUTING_WINDOW_FALLBACK_FULL_GRID",),
    "diagnostics.debug_execution_limit": ("DEBUG_EXECUTION_LIMIT",),
    "diagnostics.debug_route_first_instance": ("DEBUG_ROUTE_FIRST_INSTANCE",),
    "diagnostics.debug_route_first_nets": ("DEBUG_ROUTE_FIRST_NETS",),
    "diagnostics.trace_endpoint_correction_nets": ("TRACE_ENDPOINT_CORRECTION_NETS",),
    "diagnostics.trace_fanout_stubs": ("TRACE_FANOUT_STUBS",),
    "diagnostics.trace_grid": ("TRACE_GRID",),
    "diagnostics.trace_runway_instance": ("TRACE_RUNWAY_INSTANCE",),
    "diagnostics.trace_terminal_bump_distance_checks": ("TRACE_TERMINAL_BUMP_DISTANCE_CHECKS",),
    "write_gds_on_photonic_verification_failure": ("WRITE_GDS_ON_PHOTONIC_VERIFICATION_FAILURE",),
}


def _texts() -> dict[str, list[str]]:
    """The text of every tracked file, by the place it lies in."""
    tracked = subprocess.run(
        ["git", "ls-files"], cwd=REPO, capture_output=True, text=True, check=True
    ).stdout.splitlines()
    own = "scripts/settings_use.py"
    texts: dict[str, list[str]] = {place: [] for place in PLACES}
    for name in tracked:
        for place, folders in PLACES.items():
            if name.startswith(folders) and name != own:
                with contextlib.suppress(UnicodeDecodeError, OSError):
                    texts[place].append((REPO / name).read_text(encoding="utf-8"))
    return texts


def _files_that_set(path: str, texts: list[str], *, place: str) -> int:
    """How many of `texts` set the setting at `path`: by `--set`, as the key
    of a `[config]` table, in a test as a quoted assignment, and in an
    experiment's record also by the variable of its day."""
    forms = [rf"--set[ =]\"?{re.escape(path)}=", rf"^{re.escape(path)} *="]
    if place == "tests":
        forms.append(rf"[\"']{re.escape(path)}=")
    if place == "experiments":
        forms += [
            rf"(?<![A-Z0-9_]){PREFIX}{re.escape(name)}(?![A-Z0-9_])"
            for name in FORMER_VARIABLES.get(path, ())
        ]
    pattern = re.compile("|".join(forms), re.MULTILINE)
    return sum(1 for text in texts if pattern.search(text))


def _default(path: tuple[str, ...]) -> object:
    value: object = RoutingConfig()
    for part in path:
        value = getattr(value, part)
    return value


def _proposed(path: tuple[str, ...], counts: dict[str, int], has_flag: bool) -> str:
    if any(path[: len(group)] == group for group in DIAGNOSTIC_GROUPS):
        return "diagnostic"
    if counts["benchmarks"] or has_flag:
        return "user"
    if counts["scripts"] or counts["experiments"]:
        return "expert"
    return "constant?"


def rows() -> list[tuple[str, str, dict[str, int], bool, str]]:
    """One row per setting: path, default, counts, flag, class."""
    texts = _texts()
    cli = (REPO / "python/photonic_router/run_arguments.py").read_text(encoding="utf-8")
    table = []
    for name in setting_paths():
        path = tuple(name.split("."))
        counts = {place: _files_that_set(name, texts[place], place=place) for place in PLACES}
        has_flag = f'"--{path[-1].replace("_", "-")}"' in cli
        table.append(
            (name, repr(_default(path)), counts, has_flag, _proposed(path, counts, has_flag))
        )
    return sorted(table, key=lambda row: (row[4], row[0]))


def main() -> int:
    table = rows()
    print("| Setting | Default | Flag | " + " | ".join(PLACES) + " | Proposed class |")
    print("| --- | --- | --- | " + " | ".join("---" for _ in PLACES) + " | --- |")
    for setting, default, counts, has_flag, proposed in table:
        cells = " | ".join(str(counts[place]) for place in PLACES)
        flag = "yes" if has_flag else ""
        print(f"| `{setting}` | `{default}` | {flag} | {cells} | {proposed} |")
    print()
    for proposed, number in sorted(Counter(row[4] for row in table).items()):
        print(f"{proposed}: {number}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
