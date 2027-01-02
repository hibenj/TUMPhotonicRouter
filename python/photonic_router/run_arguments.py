"""The flags of a run, and what a run is routed with.

The parser of the flags (`build_arg_parser`), the parsed flags as the
option tree of the flow (`flow_options_of`), the defaults of a circuit
from its `.toml` (`load_benchmark_defaults`) and the three
configurations `--configuration` names, which expand to exactly the
flags `scripts/results/reproduce_paper.sh` passes, inserted before the
caller's own flags so that an explicit flag always wins (owner rule
2026-09-04: exactly one of them runs at a time).

`run_settings` puts them together: one function says what a run is
routed with, for the command line (`cli.main`) and for the call from
Python (`python_call`). Nothing here starts a run, prints or ends the
program.
"""

from __future__ import annotations

import argparse
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, replace
from pathlib import Path
from typing import NoReturn, TypeVar

from photonic_router.circuits import find_circuit
from photonic_router.config import RoutingConfig
from photonic_router.config_loading import build_config, differences_from_defaults
from photonic_router.crossings.crossing_modes import (
    CROSSING_MODES,
    crossing_mode_alias_note,
    crossing_mode_from_name,
    is_guided_mode,
)
from photonic_router.electrical import ElectricalRoutingConfig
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
from photonic_router.records.route_order import NET_ORDERS, PLAN_ORDER_PREFIX
from photonic_router.records.route_types import (
    MAX_PATH_LENGTH_CLAIM_ROUNDS,
    RipupRerouteConfig,
)
from photonic_router.setting_values import SWITCH_OFF_WORDS, SWITCH_ON_WORDS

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


def configurations() -> tuple[str, ...]:
    """The names `--configuration` takes, without the older names it still accepts."""
    return tuple(_CONFIGURATION_FLAGS)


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


def configuration_flags(argv: list[str], *, for_a_caller: bool = False) -> list[str]:
    """The flags `--configuration <name>` in `argv` expands to (empty if absent).

    They are parsed before the caller's own flags, which therefore win: a
    `--configuration guided --crossing-mode discover` run is the guided
    configuration with the crossing mode overridden. An older name of a
    configuration expands to the same flags as its new name.

    Raises:
        SystemExit: a name that is no configuration, or the flag without a
            name: argparse ends the program with the short usage of this
            one flag; not with `for_a_caller`.
        FlagError: the same, with `for_a_caller`.
    """
    # `_ParserOfACaller` is defined below; it is looked up when this is called.
    kind = _ParserOfACaller if for_a_caller else argparse.ArgumentParser
    probe = kind(add_help=False)
    probe.add_argument("--configuration", choices=_CONFIGURATION_CHOICES, default=None)
    known, _ = probe.parse_known_args(argv)
    if known.configuration is None:
        return []
    return list(
        _CONFIGURATION_FLAGS[_CONFIGURATION_ALIASES.get(known.configuration, known.configuration)]
    )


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
            "file with build_schematic(), the path of a GDS written by gdsfactory "
            "with its nets in a SPICE netlist <name>.cir beside it, or the path of a "
            "placement file (a .toml that names a circuit and holds places for its "
            f"instances) (default: {SCRIPT_BENCHMARK})."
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


class FlagError(ValueError):
    """A flag the parser cannot take, with the text argparse has for it."""


class _ParserOfACaller(argparse.ArgumentParser):
    """A parser that raises `FlagError` where argparse ends the program."""

    def error(self, message: str) -> NoReturn:
        """Raise `message` in place of printing the usage and exiting."""
        raise FlagError(message)


def build_arg_parser(*, for_a_caller: bool = False) -> argparse.ArgumentParser:
    """The parser of the flags of a run.

    `for_a_caller` is the parser for flags that do not come from the
    command line of this program (the `[flags]` of a `.toml`, read for a
    call from Python): a flag it cannot take is a `FlagError` and nothing
    is printed, and `--help` is no flag of it.
    """
    description = "Run the photonic routing flow for a benchmark."
    parser: argparse.ArgumentParser = (
        _ParserOfACaller(description=description, add_help=False)
        if for_a_caller
        else argparse.ArgumentParser(description=description)
    )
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
    return flags_as_arguments(source.flags), dict(source.settings)


def flags_as_arguments(flags: Mapping[str, str]) -> list[str]:
    """The `[flags]` table of a `.toml` as argv tokens: `--<key> <value>` in the order of the file."""
    arguments: list[str] = []
    for key, value in flags.items():
        arguments += [f"--{key}", value]
    return arguments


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


def loading_options(source: str) -> LoadingOptions:
    """The circuit the command line names, as its name and, for a path, its file."""
    found = find_circuit(source)
    return LoadingOptions(benchmark_name=found.name, circuit_file=found.file)


def flow_options_of(args: argparse.Namespace) -> FlowOptions:
    """The parsed command line as the flow's option tree.

    `preplaced_grids.standard_router_crossings` is not on the command line;
    `run_settings` sets it from the benchmark's stable block. Each value
    of the command line is in one field: the obstacle map is built from
    the fields of `obstacles` by the flow, not here.

    A command line without flags gives `FlowOptions()` with the circuit
    put in, but for `debug_timing` (issue 254): a field that `FlowOptions`
    leaves open (None, which the flow resolves to the default) is left
    open here too when its flags say that default, and not filled with
    an object that equals it (`_open_at_the_default`). The constructors
    stay inside the one `FlowOptions(...)` below: the reference of the
    configuration reads the flag of every field from it.
    """
    return FlowOptions(
        loading=loading_options(args.benchmark),
        layout=LayoutOptions(
            allow_45_degree_turns=args.allow_45_degree_turns,
            bend_radius_um=args.bend_radius_um,
        ),
        obstacles=ObstacleOptions(
            obstacle_mode=args.obstacle_mode,
            clear_port_open_cells_from_static=args.clear_port_open_cells_from_static,
            grid_size_um=args.grid_size_um,
            waveguide_clearance_um=(
                None
                if args.waveguide_clearance_um == SCRIPT_WAVEGUIDE_CLEARANCE_UM
                else args.waveguide_clearance_um
            ),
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
            ripup_reroute_config=_open_at_the_default(
                RipupRerouteConfig(
                    enabled=args.ripup_reroute,
                    history_weight=args.ripup_history_weight,
                    history_increment=args.ripup_history_increment,
                )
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
            electrical_config=_open_at_the_default(
                ElectricalRoutingConfig(
                    pad_side=args.electrical_pad_side,
                    routing_grid_pitch_um=args.electrical_grid_pitch_um,
                    obstacle_clearance_um=args.electrical_obstacle_clearance_um,
                    wire_width_um=args.electrical_wire_width_um,
                    bus_width_um=args.electrical_bus_width_um,
                    terminal_contact_width_um=args.electrical_terminal_contact_width_um,
                    pad_pitch_um=args.electrical_pad_pitch_um,
                )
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


_Config = TypeVar("_Config")


def _open_at_the_default(config: _Config) -> _Config | None:
    """`config`, or None when it equals the default of its class: the flow resolves None to
    that default, and `FlowOptions()` says None (issue 254)."""
    return None if config == type(config)() else config


@dataclass(frozen=True)
class RunSettings:
    """What a run is routed with, as its flags and the `.toml` of its circuit say."""

    #: the parsed flags: the ones of the `.toml` that apply, the ones
    #: `--configuration` expands to and the caller's own, a later group
    #: over an earlier one
    args: argparse.Namespace
    #: the `[config]` table of the `.toml` and the assignments of `--set`
    config: RoutingConfig
    options: FlowOptions
    #: the flags of the `.toml` that were applied (without the ones
    #: `stable_flags_for_configuration` drops)
    stable_flags: tuple[str, ...]
    #: the flags `--configuration` expanded to
    configuration_flags: tuple[str, ...]


def _check_the_net_order(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    """End as a flag that cannot be taken when the net order needs a plan no run of these
    flags makes.

    The orders by planned crossings read the topology plan, which the
    guided crossing mode makes and no other; without crossings there is
    no plan either. Both are known when the flags are read, before a
    circuit is built (issue 297: the run ended as an internal error
    after the circuit was built and placed).
    """
    if args.net_order is None or not args.net_order.startswith(PLAN_ORDER_PREFIX):
        return
    if args.crossings is False:  # not given: on, unless the tile router takes the crossings
        why = "--crossings is false"
    elif not is_guided_mode(args.crossing_mode):
        why = f"--crossing-mode is {args.crossing_mode}"
    else:
        return
    parser.error(
        f"--net-order {args.net_order} needs the topology plan: run with --crossing-mode "
        f"guided and crossings on ({why})"
    )


def run_settings(
    own: list[str],
    *,
    toml_flags: list[str],
    toml_settings: Mapping[str, str],
    for_a_caller: bool = False,
) -> RunSettings:
    """The settings of the run `own` asks for, over the `.toml` of its circuit.

    `own` is the argument list of the caller, with the circuit in it;
    `toml_flags` are the `[flags]` of the circuit's `.toml` as argv tokens
    and `toml_settings` its `[config]` table (`load_benchmark_defaults`).
    The one place where the three groups of flags are put in their order
    and parsed, for the command line (`cli.main`) and for the call from
    Python (`python_call`): what one of them routes with, the other does.

    Raises:
        SystemExit: argparse, for a flag that cannot be taken or for
            `--help`; not with `for_a_caller`.
        FlagError: with `for_a_caller`, a flag that cannot be taken.
        ValueError: a setting of `--set` or of the `[config]` table that
            is not known or whose value does not fit.
    """
    configuration_argv = configuration_flags(own, for_a_caller=for_a_caller)
    standard_router_crossings = _standard_router_crossings(toml_flags)
    stable_flags = stable_flags_for_configuration(
        toml_flags,
        preplaced_crossing_grids=_requests_preplaced_crossing_grids(configuration_argv + own),
    )
    parser = build_arg_parser(for_a_caller=for_a_caller)
    args = parser.parse_args(stable_flags + configuration_argv + own)
    _check_the_net_order(parser, args)
    # The [config] table and the assignments of --set (the ones of the
    # .toml's flags too) make one configuration object; the process
    # environment is not read.
    config = build_config(dict(toml_settings), assignments=args.set)
    options = flow_options_of(args)
    preplaced_grids = replace(
        options.preplaced_grids, standard_router_crossings=standard_router_crossings
    )
    return RunSettings(
        args=args,
        config=config,
        options=replace(options, preplaced_grids=preplaced_grids),
        stable_flags=tuple(stable_flags),
        configuration_flags=tuple(configuration_argv),
    )


def what_was_applied(
    settings: RunSettings, own: Sequence[str], toml_settings: Iterable[str]
) -> list[str]:
    """The lines a run begins with: what was applied beside the caller's own flags.

    One line each for the stable flags of the `.toml`, its settings, an
    older name among the flags, the flags of the configuration, and the
    settings that differ from their defaults; none for what is empty. The
    command line prints them and the process of the page logs them.
    `toml_settings` is the paths of the settings the `.toml` sets.
    """
    stable_flags = list(settings.stable_flags)
    lines = []
    if stable_flags:
        lines.append(f"      - Benchmark stable defaults applied: {' '.join(stable_flags)}")
    paths = sorted(toml_settings)
    if paths:
        lines.append(f"      - Benchmark settings applied: {' '.join(paths)}")
    lines += [f"      - {note}" for note in alias_notes(stable_flags + list(own))]
    if settings.configuration_flags:
        lines.append(
            f"      - Configuration '{settings.args.configuration}' flags applied: "
            f"{' '.join(settings.configuration_flags)}"
        )
    differences = differences_from_defaults(settings.config)
    if differences:
        lines.append(
            "      - Settings that differ from their defaults: "
            + ", ".join(f"{path}={value!r}" for path, value in differences)
        )
    return lines
