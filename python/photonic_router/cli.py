"""The router's command line.

    python -m photonic_router route <benchmark> [flags]

`main` is the whole entry point: it parses the arguments, merges them with the
benchmark's own stable block, builds the two objects the flow is configured
with - a `RoutingConfig` (through `photonic_router.config_loading.build_config`)
and a `FlowOptions` - and calls `photonic_router.flow.route_benchmark`. Nothing
else in the flow sees a command line.

`--configuration {discover,guided,tiles}` names the three
configurations (owner rule 2026-09-04:
exactly one of them runs at a time). It expands to exactly the flags
`scripts/results/reproduce_paper.sh` passes, inserted before the user's own
flags so that an explicit flag always wins.

`routing_flow.py` in the repository root is a shim over this module, so
`python routing_flow.py <benchmark> [flags]` keeps working unchanged (the
reproduction scripts and the benchmark stable blocks use it).
"""

from __future__ import annotations

import argparse
import contextlib
import io
import sys
import traceback
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path

from gdsfactory.component import Component

from photonic_router.circuits import CircuitError, CircuitSource, describe, find_circuit
from photonic_router.config import RoutingConfig
from photonic_router.config_loading import build_config, differences_from_defaults
from photonic_router.crossings.crossing_modes import (
    CROSSING_MODES,
    crossing_mode_alias_note,
    crossing_mode_from_name,
)
from photonic_router.electrical import ElectricalRoutingConfig
from photonic_router.flow import route_benchmark
from photonic_router.flow_config import (
    SCRIPT_ALLOW_45_DEGREE_TURNS,
    SCRIPT_ATTEMPT_DIAGNOSTICS,
    SCRIPT_BENCHMARK,
    SCRIPT_BEND_RADIUS_UM,
    SCRIPT_CHIP_ADD_X_UM,
    SCRIPT_CHIP_ADD_Y_UM,
    SCRIPT_CLEAR_PORT_OPEN_CELLS_FROM_STATIC,
    SCRIPT_CROSSING_MODE,
    SCRIPT_DEBUG_MEANDERS,
    SCRIPT_DEBUG_SVGS,
    SCRIPT_DEBUG_TIMING,
    SCRIPT_ELECTRICAL_BUS_WIDTH_UM,
    SCRIPT_ELECTRICAL_GRID_PITCH_UM,
    SCRIPT_ELECTRICAL_OBSTACLE_CLEARANCE_UM,
    SCRIPT_ELECTRICAL_PAD_PITCH_UM,
    SCRIPT_ELECTRICAL_PAD_SIDE,
    SCRIPT_ELECTRICAL_TERMINAL_CONTACT_WIDTH_UM,
    SCRIPT_ELECTRICAL_WIRE_WIDTH_UM,
    SCRIPT_ENABLE_CROSSINGS,
    SCRIPT_ENABLE_ELECTRICAL_ROUTING,
    SCRIPT_ENABLE_PATH_LENGTH_MATCHING,
    SCRIPT_ENABLE_RIPUP_REROUTE,
    SCRIPT_FANOUT_ACCESS_MODE,
    SCRIPT_GRID_SIZE_UM,
    SCRIPT_HEATER_CLEARANCE_UM,
    SCRIPT_INCLUDE_HEATER_OBSTACLES,
    SCRIPT_MAX_ITERATIONS,
    SCRIPT_OBSTACLE_MODE,
    SCRIPT_PATH_LENGTH_CLAIM_ROUNDS,
    SCRIPT_PATH_LENGTH_MATCH_OUTPUTS,
    SCRIPT_PATH_LENGTH_MEANDER_HEIGHT_UM,
    SCRIPT_PROACTIVE_CONGESTION_RADIUS_CELLS,
    SCRIPT_PROACTIVE_CONGESTION_WEIGHT,
    SCRIPT_RIPUP_HISTORY_INCREMENT,
    SCRIPT_RIPUP_HISTORY_WEIGHT,
    SCRIPT_ROUTING_WINDOW_SCALE,
    SCRIPT_SHOW_KLAYOUT,
    SCRIPT_VERBOSE_ROUTES,
    SCRIPT_WAVEGUIDE_CLEARANCE_UM,
)
from photonic_router.flow_options import (
    DebugArtifactOptions,
    ElectricalOptions,
    FlowOptions,
    LayoutOptions,
    LoadingOptions,
    ObstacleOptions,
    OpticalStageOptions,
    OutputOptions,
    PathLengthMatchingOptions,
    PreplacedCrossingGridOptions,
)
from photonic_router.records.route_order import NET_ORDERS
from photonic_router.records.route_types import (
    MAX_PATH_LENGTH_CLAIM_ROUNDS,
    RipupRerouteConfig,
)
from photonic_router.reporting import show_reports
from photonic_router.run_result import RunEnd, end_of_error
from photonic_router.setting_values import SWITCH_OFF_WORDS, SWITCH_ON_WORDS
from photonic_router.static_obstacle_builder import StaticObstacleMapConfig

_CONFIGURATION_FLAGS: dict[str, tuple[str, ...]] = {
    # Exactly the flags scripts/results/reproduce_paper.sh passes for each
    # variant. Changing one of these changes what the pinned numbers of
    # docs/routed_results.json mean, so they are pinned here and nowhere else.
    "discover": ("--crossing-mode", "discover"),
    "guided": ("--crossing-mode", "guided"),
    "tiles": ("--preplaced-crossing-grids", "true", "--verbose-routes"),
}

#: The older names of the configurations, accepted as aliases (design note
#: 0002; `docs/reproduction/PAPER.md` sets them beside the paper's terms).
_CONFIGURATION_ALIASES: dict[str, str] = {
    "baseline": "discover",
    "contribution1": "guided",
    "contribution2": "tiles",
}
_CONFIGURATION_CHOICES: tuple[str, ...] = (*_CONFIGURATION_FLAGS, *_CONFIGURATION_ALIASES)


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


def _crossing_mode_argument(value: str) -> str:
    try:
        return crossing_mode_from_name(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from error


def alias_notes(argv: list[str]) -> list[str]:
    """One line per older alias in `argv` (`--configuration`, `--crossing-mode`), naming the new value."""
    probe = argparse.ArgumentParser(add_help=False)
    probe.add_argument("--configuration", default=None)
    probe.add_argument("--crossing-mode", default=None)
    known, _ = probe.parse_known_args(argv)
    notes: list[str] = []
    if known.configuration in _CONFIGURATION_ALIASES:
        notes.append(
            f"'--configuration {known.configuration}' is an alias of "
            f"'--configuration {_CONFIGURATION_ALIASES[known.configuration]}'"
        )
    if known.crossing_mode is not None:
        note = crossing_mode_alias_note(known.crossing_mode)
        if note is not None:
            notes.append(note)
    return notes


def configuration_flags(argv: list[str]) -> list[str]:
    """The flags `--configuration <name>` in `argv` expands to (empty if absent).

    They are parsed before the caller's own flags, which therefore win: a
    `--configuration guided --crossing-mode discover` run is the guided
    configuration with the crossing mode overridden. An older name of a
    configuration expands to the same flags as its new name.
    """
    probe = argparse.ArgumentParser(add_help=False)
    probe.add_argument("--configuration", choices=_CONFIGURATION_CHOICES, default=None)
    known, _ = probe.parse_known_args(argv)
    if known.configuration is None:
        return []
    name = _CONFIGURATION_ALIASES.get(known.configuration, known.configuration)
    return list(_CONFIGURATION_FLAGS[name])


def _parse_bool_flag(value: str) -> bool:
    normalized = value.strip().lower()
    if normalized in SWITCH_ON_WORDS:
        return True
    if normalized in SWITCH_OFF_WORDS:
        return False
    raise argparse.ArgumentTypeError(f"expected boolean value, got {value!r}")


def _add_setting_argument(parser: argparse.ArgumentParser) -> None:
    """`--set`: one setting of the routing configuration by its path."""
    parser.add_argument(
        "--set",
        action="append",
        default=[],
        metavar="GROUP.FIELD=VALUE",
        help=(
            "Set one setting of the routing configuration by its path in "
            "docs/CONFIGURATION.md, for example "
            "--set router.negotiation.budget_first=500000. May be given several "
            "times; a later one wins, and all of them win over the benchmark's "
            "[config] table. A switch takes true or false; none unsets a "
            "setting that may be unset."
        ),
    )


def _add_run_and_debug_arguments(parser: argparse.ArgumentParser) -> None:
    """The benchmark, the named configuration and the debug and output switches."""
    parser.add_argument(
        "benchmark",
        nargs="?",
        default=SCRIPT_BENCHMARK,
        help=(
            "The circuit: a module name from benchmarks/, the path of a Python "
            "file with build_schematic(), or the path of a GDS written by gdsfactory "
            f"with its nets in a SPICE netlist <name>.cir beside it (default: {SCRIPT_BENCHMARK})."
        ),
    )
    parser.add_argument(
        "--describe-circuit",
        type=_parse_bool_flag,
        default=False,
        metavar="BOOL",
        help=(
            "Print what was read of a GDS circuit and derived for it - the kinds with "
            "their input ports and internal delays and what says each, the inputs and "
            "outputs, the technology, what is missing for path-length matching - and "
            "route nothing. A GDS without a netlist beside it gets one printed to fill "
            "in (default: false)."
        ),
    )
    parser.add_argument(
        "--configuration",
        choices=_CONFIGURATION_CHOICES,
        default=None,
        help=(
            "One of the three named configurations "
            "(owner rule 2026-09-04: exactly one of them runs at a time): "
            "'discover' = --crossing-mode discover (crossings are discovered "
            "during the search); 'guided' = --crossing-mode guided (the "
            "crossing plan guides the search); 'tiles' = "
            "--preplaced-crossing-grids true --verbose-routes (crossing tiles "
            "are placed first; a design that is not band-layered is routed "
            "with the standard router, with a warning). The flags are "
            "inserted before the ones given here, so an explicit flag wins. "
            "'baseline', 'contribution1' and 'contribution2' are aliases of "
            "the three, in this order."
        ),
    )
    parser.add_argument(
        "--debug-svgs",
        default=SCRIPT_DEBUG_SVGS,
        metavar="SELECTOR",
        help=(
            "Generate debug SVGs for the selected routes only: 1-based route "
            "selectors like '5', '5-10', or '2,5-10'. Pass 'all' explicitly for "
            "every route (large benchmarks then write hundreds of multi-MB "
            "files; a bare --debug-svgs is deliberately not accepted). The "
            "files are written into the output directory (--output-dir, by default "
            "build) and not opened."
        ),
    )
    parser.add_argument(
        "--open-debug-svgs",
        action="store_true",
        default=False,
        help=(
            "Also open the obstacle, route and electrical SVGs that "
            "--debug-svgs wrote in the browser, one tab each (the routes "
            "overview is not opened). Without this flag the SVGs are only "
            "written."
        ),
    )
    parser.add_argument(
        "--debug-timing",
        type=_parse_bool_flag,
        default=SCRIPT_DEBUG_TIMING,
        metavar="BOOL",
        help=f"Print timing details (default: {str(SCRIPT_DEBUG_TIMING).lower()}).",
    )
    parser.add_argument(
        "--debug-stop-after-route",
        type=int,
        default=None,
        metavar="N",
        help=(
            "Debug helper: build full-netlist obstacle/crossing context, but "
            "route only through 1-based route index N."
        ),
    )
    parser.add_argument(
        "--debug-meanders",
        action="store_true",
        default=SCRIPT_DEBUG_MEANDERS,
        help="Print verbose path-length and meander details.",
    )
    parser.add_argument(
        "--verbose-routes",
        action="store_true",
        default=SCRIPT_VERBOSE_ROUTES,
        help="Print per-net routing details, including simple vs A* route type.",
    )
    parser.add_argument(
        "--verify-stages",
        action="store_true",
        default=False,
        help=(
            "Check what every stage hands on against the statements of the logic "
            "harness (photonic_router.logic_checks); a stage with an error ends the run."
        ),
    )
    parser.add_argument(
        "--show-klayout",
        action="store_true",
        default=SCRIPT_SHOW_KLAYOUT,
        help="Open the routed layout in KLayout instead of only writing GDS.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=OutputOptions().directory,
        metavar="DIRECTORY",
        help=(
            "The directory the run writes into: routed_<name>.gds, the reports under "
            "verification/ and crossings/, the debug artefacts. Relative to where the "
            f"run is started unless it is absolute (default: {OutputOptions().directory})."
        ),
    )
    parser.add_argument(
        "--centerline-paths",
        type=_parse_bool_flag,
        default=OutputOptions().write_centerline_paths,
        metavar="BOOL",
        help=(
            "Write each net's centre line into the GDS as a path on layer 201/0, beside "
            "its polygon: the points are whole database units, the width is the route "
            "width, property 0 is the net's name. The length of a path is the length "
            "the run reports for the net "
            f"(default: {str(OutputOptions().write_centerline_paths).lower()})."
        ),
    )


def _add_layout_and_matching_arguments(parser: argparse.ArgumentParser) -> None:
    """The turn and bend settings and the path-length matching options."""
    parser.add_argument(
        "--allow-45-degree-turns",
        type=_parse_bool_flag,
        default=SCRIPT_ALLOW_45_DEGREE_TURNS,
        metavar="BOOL",
        help=(
            "Allow 45-degree routing primitives "
            f"(default: {str(SCRIPT_ALLOW_45_DEGREE_TURNS).lower()})."
        ),
    )
    parser.add_argument(
        "--bend-radius-um",
        type=float,
        default=SCRIPT_BEND_RADIUS_UM,
        metavar="UM",
        help=(
            "Minimum optical waveguide bend radius in micrometers. The router "
            "rounds this up to an integer number of grid cells "
            f"(default: {SCRIPT_BEND_RADIUS_UM})."
        ),
    )
    parser.add_argument(
        "--path-length-matching",
        type=_parse_bool_flag,
        default=SCRIPT_ENABLE_PATH_LENGTH_MATCHING,
        metavar="BOOL",
        help=(
            "Enable path-length matching analysis and realization "
            f"(default: {str(SCRIPT_ENABLE_PATH_LENGTH_MATCHING).lower()})."
        ),
    )
    parser.add_argument(
        "--path-length-match-outputs",
        type=_parse_bool_flag,
        default=SCRIPT_PATH_LENGTH_MATCH_OUTPUTS,
        metavar="BOOL",
        help=(
            "Also require all output nodes to have equal arrival delay when "
            "path-length matching is enabled "
            f"(default: {str(SCRIPT_PATH_LENGTH_MATCH_OUTPUTS).lower()})."
        ),
    )
    parser.add_argument(
        "--path-length-declared-unmatched-groups",
        type=str,
        default="",
        metavar="NAMES",
        help=(
            "Comma-separated node names of groups the design leaves unmatched on "
            "purpose: a residual there is reported (SUMMARY plm_over_tolerance) "
            "instead of failing the run; a residual in any other group fails it "
            "(default: none; replaces --path-length-allow-residual)."
        ),
    )
    parser.add_argument(
        "--path-length-output-scope",
        choices=("all", "depth"),
        default="all",
        help=(
            "Which outputs --path-length-match-outputs aligns with each other: "
            "all (every output to the latest) or depth (only outputs of the same "
            "depth, the number of components behind them; default: all)."
        ),
    )
    parser.add_argument(
        "--path-length-meander-height-um",
        type=float,
        default=SCRIPT_PATH_LENGTH_MEANDER_HEIGHT_UM,
        metavar="UM",
        help=(
            "Maximum meander height used for path-length matching "
            f"(default: {SCRIPT_PATH_LENGTH_MEANDER_HEIGHT_UM})."
        ),
    )
    parser.add_argument(
        "--path-length-claim-rounds",
        type=int,
        choices=range(MAX_PATH_LENGTH_CLAIM_ROUNDS + 1),
        default=SCRIPT_PATH_LENGTH_CLAIM_ROUNDS,
        metavar="N",
        help=(
            "How many rounds path-length matching may rip up and route again the nets "
            "of a claim when a net has no room for a comb: the net itself, the nets that "
            "hold the room beside it and the other nets into the same node. A round must lower the "
            f"number of unmet requirements. 0 to {MAX_PATH_LENGTH_CLAIM_ROUNDS}; 0 makes "
            f"no round (default: {SCRIPT_PATH_LENGTH_CLAIM_ROUNDS})."
        ),
    )


def _add_crossing_and_search_arguments(parser: argparse.ArgumentParser) -> None:
    """The crossing options, port access and the search limits."""
    parser.add_argument(
        "--crossings",
        type=_parse_bool_flag,
        default=None,
        metavar="BOOL",
        help=(
            "Build and pass topology-derived crossing constraints to the Rust "
            "router (default: "
            f"{str(SCRIPT_ENABLE_CROSSINGS).lower()}; false when "
            "--preplaced-crossing-grids is on, whose grids resolve every crossing)."
        ),
    )
    parser.add_argument(
        "--preplaced-crossing-grids",
        type=_parse_bool_flag,
        default=False,
        metavar="BOOL",
        help=(
            "Place topology-derived, pre-wired crossing grids into every "
            "interstage layer before routing and route only crossing-free stubs "
            "to/from them; forces crossings off in the router. Benes benchmarks "
            "only (default: false)."
        ),
    )
    parser.add_argument(
        "--crossing-mode",
        type=_crossing_mode_argument,
        metavar="{" + ",".join(CROSSING_MODES) + "}",
        default=SCRIPT_CROSSING_MODE,
        help=(
            "Crossing search mode. 'discover' enables collision-driven crossing "
            "legalization against any committed route, with no topology pair "
            "permissions; 'guided' is the same mechanics plus the precomputed "
            "topology crossings as soft search guidance (planned crossings cost "
            "crossing_plan.planned_crossing_search_loss_um, default 0, in the "
            "search; unplanned ones keep the collision price). 'lidar-pure' and "
            "'lidar-guided' are aliases of the two, in this order "
            f"(default: {SCRIPT_CROSSING_MODE})."
        ),
    )
    parser.add_argument(
        "--fanout-access-mode",
        choices=(
            "off",
            "static-stubs",
            "anchor-pre-spread",
            "virtual-ports",
        ),
        default=SCRIPT_FANOUT_ACCESS_MODE,
        help=(
            "Dense multi-port access strategy. 'static-stubs' pre-routes "
            "fixed breakout stubs and routes from virtual anchor ports; "
            "'off' builds no stubs and reserves no source runways (the "
            "staggered runways at dense target ports stay) "
            f"(default: {SCRIPT_FANOUT_ACCESS_MODE})."
        ),
    )
    parser.add_argument(
        "--proactive-congestion-weight",
        type=float,
        default=SCRIPT_PROACTIVE_CONGESTION_WEIGHT,
        metavar="COST",
        help=(
            "Soft A* cost per nearby blocked cell beside straight moves "
            f"(default: {SCRIPT_PROACTIVE_CONGESTION_WEIGHT})."
        ),
    )
    parser.add_argument(
        "--proactive-congestion-radius-cells",
        type=int,
        default=SCRIPT_PROACTIVE_CONGESTION_RADIUS_CELLS,
        metavar="N",
        help=(
            "Sideways grid radius used for proactive congestion counting "
            f"(default: {SCRIPT_PROACTIVE_CONGESTION_RADIUS_CELLS})."
        ),
    )
    parser.add_argument(
        "--max-iterations",
        type=int,
        default=SCRIPT_MAX_ITERATIONS,
        metavar="N",
        help=f"Maximum A* state expansions per route attempt (default: {SCRIPT_MAX_ITERATIONS}).",
    )
    parser.add_argument(
        "--routing-window-scale",
        type=float,
        default=SCRIPT_ROUTING_WINDOW_SCALE,
        metavar="SCALE",
        help=(
            "Routing-window margin scale relative to source-target span "
            f"(default: {SCRIPT_ROUTING_WINDOW_SCALE})."
        ),
    )


def _add_obstacle_arguments(parser: argparse.ArgumentParser) -> None:
    """The obstacle map: grid size, clearances and the chip margin."""
    parser.add_argument(
        "--include-heater-obstacles",
        type=_parse_bool_flag,
        default=SCRIPT_INCLUDE_HEATER_OBSTACLES,
        metavar="BOOL",
        help=(
            "Include heater/metal layers as routing obstacles "
            f"(default: {str(SCRIPT_INCLUDE_HEATER_OBSTACLES).lower()})."
        ),
    )
    parser.add_argument(
        "--obstacle-mode",
        default=SCRIPT_OBSTACLE_MODE,
        help="Static obstacle mode passed to StaticObstacleMapConfig.",
    )
    parser.add_argument(
        "--grid-size-um",
        type=float,
        default=SCRIPT_GRID_SIZE_UM,
        metavar="UM",
        help=f"Optical routing grid resolution in micrometers (default: {SCRIPT_GRID_SIZE_UM}).",
    )
    parser.add_argument(
        "--waveguide-clearance-um",
        type=float,
        default=SCRIPT_WAVEGUIDE_CLEARANCE_UM,
        metavar="UM",
        help=(
            "Clearance in micrometers for existing optical/waveguide obstacles "
            f"(default: {SCRIPT_WAVEGUIDE_CLEARANCE_UM})."
        ),
    )
    parser.add_argument(
        "--obstacle-clearance-um",
        dest="waveguide_clearance_um",
        type=float,
        default=argparse.SUPPRESS,
        metavar="UM",
        help="Deprecated alias for --waveguide-clearance-um.",
    )
    parser.add_argument(
        "--heater-clearance-um",
        type=float,
        default=SCRIPT_HEATER_CLEARANCE_UM,
        metavar="UM",
        help=(
            "Clearance in micrometers for heater/metal obstacles when "
            "--include-heater-obstacles is true "
            f"(default: {SCRIPT_HEATER_CLEARANCE_UM})."
        ),
    )
    parser.add_argument(
        "--chip-add-x-um",
        type=float,
        default=SCRIPT_CHIP_ADD_X_UM,
        metavar="UM",
        help=(
            "Extra horizontal chip margin added to both left and right when "
            "the die bbox is computed automatically "
            f"(default: {SCRIPT_CHIP_ADD_X_UM})."
        ),
    )
    parser.add_argument(
        "--chip-add-y-um",
        type=float,
        default=SCRIPT_CHIP_ADD_Y_UM,
        metavar="UM",
        help=(
            "Extra vertical chip margin added to both bottom and top when "
            "the die bbox is computed automatically "
            f"(default: {SCRIPT_CHIP_ADD_Y_UM})."
        ),
    )
    parser.add_argument(
        "--clear-port-open-cells-from-static",
        type=_parse_bool_flag,
        default=SCRIPT_CLEAR_PORT_OPEN_CELLS_FROM_STATIC,
        metavar="BOOL",
        help=(
            "Clear port-open cells from static obstacles "
            f"(default: {str(SCRIPT_CLEAR_PORT_OPEN_CELLS_FROM_STATIC).lower()})."
        ),
    )


def _add_ripup_and_electrical_arguments(parser: argparse.ArgumentParser) -> None:
    """Rip-up and reroute, attempt diagnostics and the electrical router."""
    parser.add_argument(
        "--ripup-reroute",
        type=_parse_bool_flag,
        default=SCRIPT_ENABLE_RIPUP_REROUTE,
        metavar="BOOL",
        help=(
            "Enable conflict-probe rip-up and reroute "
            f"(default: {str(SCRIPT_ENABLE_RIPUP_REROUTE).lower()})."
        ),
    )
    parser.add_argument(
        "--ripup-history-weight",
        type=float,
        default=SCRIPT_RIPUP_HISTORY_WEIGHT,
        metavar="W",
        help=f"A* history penalty weight during repair (default: {SCRIPT_RIPUP_HISTORY_WEIGHT}).",
    )
    parser.add_argument(
        "--ripup-history-increment",
        type=int,
        default=SCRIPT_RIPUP_HISTORY_INCREMENT,
        metavar="N",
        help=(
            "History penalty increment for probed/ripped route cells "
            f"(default: {SCRIPT_RIPUP_HISTORY_INCREMENT})."
        ),
    )
    parser.add_argument(
        "--attempt-diagnostics",
        action="store_true",
        default=SCRIPT_ATTEMPT_DIAGNOSTICS,
        help=(
            "Collect extra per-attempt window, obstacle-density, and rip-up "
            "diagnostics for slow or failed route attempts."
        ),
    )
    parser.add_argument(
        "--electrical-routing",
        type=_parse_bool_flag,
        default=SCRIPT_ENABLE_ELECTRICAL_ROUTING,
        metavar="BOOL",
        help=(
            "Route heater electrical metal after optical routing "
            f"(default: {str(SCRIPT_ENABLE_ELECTRICAL_ROUTING).lower()})."
        ),
    )
    parser.add_argument(
        "--electrical-pad-side",
        choices=("top", "bottom"),
        default=SCRIPT_ELECTRICAL_PAD_SIDE,
        help=(
            f"Side used for electrical bondpad placement (default: {SCRIPT_ELECTRICAL_PAD_SIDE})."
        ),
    )
    parser.add_argument(
        "--electrical-grid-pitch-um",
        type=float,
        default=SCRIPT_ELECTRICAL_GRID_PITCH_UM,
        metavar="UM",
        help=(f"Electrical routing grid pitch (default: {SCRIPT_ELECTRICAL_GRID_PITCH_UM})."),
    )
    parser.add_argument(
        "--electrical-obstacle-clearance-um",
        type=float,
        default=SCRIPT_ELECTRICAL_OBSTACLE_CLEARANCE_UM,
        metavar="UM",
        help=(
            "Electrical routing obstacle clearance "
            f"(default: {SCRIPT_ELECTRICAL_OBSTACLE_CLEARANCE_UM})."
        ),
    )
    parser.add_argument(
        "--electrical-wire-width-um",
        type=float,
        default=SCRIPT_ELECTRICAL_WIRE_WIDTH_UM,
        metavar="UM",
        help=(
            f"Electrical individual route wire width (default: {SCRIPT_ELECTRICAL_WIRE_WIDTH_UM})."
        ),
    )
    parser.add_argument(
        "--electrical-bus-width-um",
        type=float,
        default=SCRIPT_ELECTRICAL_BUS_WIDTH_UM,
        metavar="UM",
        help=(f"Electrical common bus route width (default: {SCRIPT_ELECTRICAL_BUS_WIDTH_UM})."),
    )
    parser.add_argument(
        "--electrical-terminal-contact-width-um",
        type=float,
        default=SCRIPT_ELECTRICAL_TERMINAL_CONTACT_WIDTH_UM,
        metavar="UM",
        help=(
            "Minimum electrical terminal contact width "
            f"(default: {SCRIPT_ELECTRICAL_TERMINAL_CONTACT_WIDTH_UM})."
        ),
    )
    parser.add_argument(
        "--electrical-pad-pitch-um",
        type=float,
        default=SCRIPT_ELECTRICAL_PAD_PITCH_UM,
        metavar="UM",
        help=(f"Electrical bondpad pitch (default: {SCRIPT_ELECTRICAL_PAD_PITCH_UM})."),
    )


def _add_search_engine_arguments(parser: argparse.ArgumentParser) -> None:
    """The search engine's internals: heap, primitives, heuristic and net order."""
    parser.add_argument(
        "--use-indexed-heap",
        type=_parse_bool_flag,
        default=False,
        metavar="BOOL",
        help=(
            "Use the experimental decrease-key indexed heap for dense A* "
            "instead of duplicate-entry BinaryHeap queueing (default: false)."
        ),
    )
    parser.add_argument(
        "--enable-simple-routes",
        type=_parse_bool_flag,
        default=True,
        metavar="BOOL",
        help=(
            "Enable straight/L/Z simple-route candidates before dense A* "
            "(default: true). Pass false for A*-only regression runs."
        ),
    )
    parser.add_argument(
        "--primitive-ordering",
        choices=("library", "long_straight_first", "target_biased"),
        default="library",
        help="Dense A* primitive iteration order experiment (default: library).",
    )
    parser.add_argument(
        "--heuristic-mode",
        choices=("distance", "heading_aware"),
        default="heading_aware",
        help="Dense A* heuristic mode (default: heading_aware).",
    )
    parser.add_argument(
        "--detour-pass-factor",
        type=float,
        default=0.0,
        metavar="FACTOR",
        help=(
            "After routing, rip up every net whose route is longer than FACTOR times "
            "its free-space lower bound (Manhattan distance plus two bends) and route "
            "those nets again together, shortest first, against the rest "
            "(the detour-aware routing plan, 2026-10-06); 0 = off (default)."
        ),
    )
    parser.add_argument(
        "--net-order",
        choices=NET_ORDERS,
        default=None,
        help=(
            "Net routing order within the topological layers: 'topological' = "
            "declaration order (default for the discover configuration); "
            "'span' = shortest grid span first across the depth layers (nearest "
            "ports first; the detour-aware routing plan, 2026-10-06); "
            "'topological-span' = shortest grid span first (LiDAR-like; default "
            "for --preplaced-crossing-grids, whose planar stubs need it); "
            "'plan-crossings-desc' / 'plan-crossings-asc' = most / fewest "
            "planned crossings first (needs --crossing-mode "
            "guided); 'plan-crossings-hybrid' = most planned crossings "
            "first inside small layers (default for the guided configuration). Applied "
            "only with --ripup-reroute true (the default); without repair the "
            "nets keep the order of their declaration."
        ),
    )
    parser.add_argument(
        "--heap-tie-breaker",
        choices=("smaller_g", "larger_g"),
        default="smaller_g",
        help=(
            "Dense A* heap tie-breaker experiment. Default preserves the "
            "historical smaller-g behavior."
        ),
    )


def _build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Run the photonic routing flow for a benchmark.")
    _add_run_and_debug_arguments(parser)
    _add_layout_and_matching_arguments(parser)
    _add_crossing_and_search_arguments(parser)
    _add_obstacle_arguments(parser)
    _add_ripup_and_electrical_arguments(parser)
    _add_search_engine_arguments(parser)
    _add_setting_argument(parser)
    return parser


def load_benchmark_defaults(name: str) -> tuple[list[str], dict[str, str]]:
    """The default flags and the settings of benchmark `name`.

    Read from `benchmarks/<name>.toml`: `[flags]` (keys are flag names without
    `--`, in file order) become `--<key> <value>` argv tokens, `[config]`
    (keys are paths of settings, `<group>.<field>`) becomes a mapping from
    the path to the value as text. A benchmark without a file has no
    defaults: `([], {})`."""
    source = find_circuit(name)
    flags: list[str] = []
    for key, value in source.flags.items():
        flags += [f"--{key}", value]
    return flags, dict(source.settings)


def circuit_defaults(
    source: CircuitSource, *, preplaced_crossing_grids: bool = False
) -> tuple[RoutingConfig, FlowOptions]:
    """What the command line routes `source` with when it is given no flag of its own.

    The `[flags]` of the `.toml` beside the circuit, parsed as `main`
    parses them (under pre-placed crossing grids without the flags
    `stable_flags_for_configuration` drops), and its `[config]` table as a
    `RoutingConfig`. For the call from Python (`python_call.run_file`,
    decision record 0024), which lays them under what its caller set.

    Raises:
        CircuitError: the `[flags]` hold `describe-circuit`, a flag that
            is not known or a value that does not fit, or the `[config]`
            table holds a setting that is not known or does not fit.
    """
    flags: list[str] = []
    for key, value in source.flags.items():
        flags += [f"--{key}", value]
    stable_flags = stable_flags_for_configuration(
        flags, preplaced_crossing_grids=preplaced_crossing_grids
    )
    said = io.StringIO()
    try:
        with contextlib.redirect_stderr(said):
            args = _build_arg_parser().parse_args([*stable_flags, source.name])
    except SystemExit:
        # argparse ends the program for a flag it cannot take; here the
        # flag is the circuit's, and a caller from Python gets the error
        last = (said.getvalue().strip().splitlines() or ["a flag that cannot be taken"])[-1]
        reason = last.partition("error: ")[2] or last
        raise CircuitError(f"the `[flags]` of the `.toml` of '{source.name}': {reason}") from None
    if args.describe_circuit:
        raise CircuitError(
            "describe-circuit is a switch of the command line: with it in the `[flags]` "
            f"of the `.toml`, '{source.name}' would never be routed"
        )
    try:
        config = build_config(dict(source.settings))
    except ValueError as error:
        raise CircuitError(f"the `[config]` of the `.toml` of '{source.name}': {error}") from error
    options = _flow_options(args)
    preplaced_grids = replace(
        options.preplaced_grids, standard_router_crossings=_standard_router_crossings(flags)
    )
    return config, replace(options, preplaced_grids=preplaced_grids)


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


_CROSSING_DISCOVERY_FLAGS: frozenset[str] = frozenset({"--crossings", "--crossing-mode"})


def stable_flags_for_configuration(
    stable_flags: list[str], *, preplaced_crossing_grids: bool
) -> list[str]:
    """A benchmark's stable block describes its discover configuration; under
    the tile router (pre-placed crossing grids) the crossing-discovery flags
    of that block (`--crossings`, `--crossing-mode`) are dropped and every
    other stable flag (fan-out access, congestion, iteration caps) stays.
    Without this, `--preplaced-crossing-grids true` alone would inherit
    `--crossings true` and be rejected as a contradictory configuration."""
    if not preplaced_crossing_grids:
        return list(stable_flags)
    kept: list[str] = []
    skip_value = False
    for flag in stable_flags:
        if skip_value:
            skip_value = False
            continue
        if flag in _CROSSING_DISCOVERY_FLAGS:
            skip_value = True
            continue
        kept.append(flag)
    return kept


def _standard_router_crossings(stable_flags: list[str]) -> bool:
    """`--crossings` of the benchmark's standard-router run: its stable flag, else the default.

    The tile router drops the flag from the stable block
    (`stable_flags_for_configuration`); the flow needs it back when it
    routes a design that is not band-layered with the standard router.
    """
    probe = argparse.ArgumentParser(add_help=False)
    probe.add_argument("--crossings", type=_parse_bool_flag, default=None)
    known, _ = probe.parse_known_args(stable_flags)
    return SCRIPT_ENABLE_CROSSINGS if known.crossings is None else bool(known.crossings)


def _requests_preplaced_crossing_grids(argv: list[str]) -> bool:
    probe = argparse.ArgumentParser(add_help=False)
    probe.add_argument("--preplaced-crossing-grids", type=_parse_bool_flag, default=False)
    known, _ = probe.parse_known_args(argv)
    return bool(known.preplaced_crossing_grids)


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
    configuration_argv = configuration_flags(user_argv)
    stable_flags, benchmark_settings = _benchmark_stable_defaults(argv)
    standard_router_crossings = _standard_router_crossings(stable_flags)
    stable_flags = stable_flags_for_configuration(
        stable_flags,
        preplaced_crossing_grids=_requests_preplaced_crossing_grids(configuration_argv + user_argv),
    )
    # The benchmark's [config] table and the assignments of --set make one
    # configuration object; the process environment is not read.
    args = _build_arg_parser().parse_args(stable_flags + configuration_argv + user_argv)
    try:
        config = build_config(benchmark_settings, assignments=args.set)
    except ValueError as error:
        sys.stderr.write(f"error: {error}\n")
        raise SystemExit(EXIT_WRONG_INPUT) from error  # as a wrong flag is
    if args.describe_circuit:
        if not _build_arg_parser().parse_args(user_argv).describe_circuit:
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
    options = _flow_options(args)
    preplaced_grids = replace(
        options.preplaced_grids, standard_router_crossings=standard_router_crossings
    )
    return route_benchmark(config, replace(options, preplaced_grids=preplaced_grids))


def _loading_options(source: str) -> LoadingOptions:
    """The circuit the command line names, as its name and, for a path, its file."""
    found = find_circuit(source)
    return LoadingOptions(benchmark_name=found.name, circuit_file=found.file)


def _flow_options(args: argparse.Namespace) -> FlowOptions:
    """The parsed command line as the flow's option tree.

    `preplaced_grids.standard_router_crossings` is not on the command line;
    `main` sets it from the benchmark's stable block.
    """
    return FlowOptions(
        loading=_loading_options(args.benchmark),
        layout=LayoutOptions(
            allow_45_degree_turns=args.allow_45_degree_turns,
            bend_radius_um=args.bend_radius_um,
        ),
        obstacles=ObstacleOptions(
            static_obstacle_config=StaticObstacleMapConfig(
                grid_size_um=args.grid_size_um,
                obstacle_mode=args.obstacle_mode,
                clearance_um=args.waveguide_clearance_um,
                heater_clearance_um=args.heater_clearance_um,
                chip_add_x_um=args.chip_add_x_um,
                chip_add_y_um=args.chip_add_y_um,
                clear_port_open_cells_from_static=args.clear_port_open_cells_from_static,
            ),
            grid_size_um=args.grid_size_um,
            waveguide_clearance_um=args.waveguide_clearance_um,
            heater_clearance_um=args.heater_clearance_um,
            chip_add_x_um=args.chip_add_x_um,
            chip_add_y_um=args.chip_add_y_um,
            include_heater_obstacles=args.include_heater_obstacles,
        ),
        preplaced_grids=PreplacedCrossingGridOptions(
            preplaced_crossing_grids=args.preplaced_crossing_grids,
        ),
        optical=OpticalStageOptions(
            enable_crossings=args.crossings,
            crossing_mode=args.crossing_mode,
            fanout_access_mode=args.fanout_access_mode,
            proactive_congestion_weight=args.proactive_congestion_weight,
            proactive_congestion_radius_cells=args.proactive_congestion_radius_cells,
            use_indexed_heap=args.use_indexed_heap,
            enable_simple_routes=args.enable_simple_routes,
            primitive_ordering=args.primitive_ordering,
            heuristic_mode=args.heuristic_mode,
            net_order=args.net_order,
            detour_pass_factor=args.detour_pass_factor,
            heap_tie_breaker=args.heap_tie_breaker,
            max_iterations=args.max_iterations,
            routing_window_scale=args.routing_window_scale,
            ripup_reroute_config=RipupRerouteConfig(
                enabled=args.ripup_reroute,
                history_weight=args.ripup_history_weight,
                history_increment=args.ripup_history_increment,
            ),
        ),
        path_length=PathLengthMatchingOptions(
            enable_path_length_matching=args.path_length_matching,
            path_length_match_outputs=args.path_length_match_outputs,
            path_length_declared_unmatched_groups=tuple(
                name.strip()
                for name in str(args.path_length_declared_unmatched_groups).split(",")
                if name.strip()
            ),
            path_length_output_scope=args.path_length_output_scope,
            path_length_meander_height_um=args.path_length_meander_height_um,
            path_length_claim_rounds=args.path_length_claim_rounds,
        ),
        electrical=ElectricalOptions(
            enable_electrical_routing=args.electrical_routing,
            electrical_config=ElectricalRoutingConfig(
                pad_side=args.electrical_pad_side,
                routing_grid_pitch_um=args.electrical_grid_pitch_um,
                obstacle_clearance_um=args.electrical_obstacle_clearance_um,
                wire_width_um=args.electrical_wire_width_um,
                bus_width_um=args.electrical_bus_width_um,
                terminal_contact_width_um=args.electrical_terminal_contact_width_um,
                pad_pitch_um=args.electrical_pad_pitch_um,
            ),
        ),
        debug=DebugArtifactOptions(
            debug_svgs=args.debug_svgs,
            open_debug_svgs=args.open_debug_svgs,
            debug_timing=args.debug_timing,
            debug_stop_after_route_index=args.debug_stop_after_route,
            debug_meanders=args.debug_meanders,
            verbose_routes=args.verbose_routes,
            collect_attempt_diagnostics=args.attempt_diagnostics,
            verify_stages=args.verify_stages,
        ),
        output=OutputOptions(
            show_klayout=args.show_klayout,
            write_centerline_paths=args.centerline_paths,
            directory=args.output_dir,
        ),
    )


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
