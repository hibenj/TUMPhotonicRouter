"""The call from Python routes what the command line routes (decision record 0024).

The `.toml` beside a circuit is applied; what the caller sets goes over it.
"""

from __future__ import annotations

import dataclasses
import re
from dataclasses import replace
from pathlib import Path

import klayout.db as kdb
import photonic_router
import pytest
from photonic_router import cli, python_call, run_arguments
from photonic_router.circuits import find_circuit
from photonic_router.config import RoutingConfig
from photonic_router.electrical import ElectricalRoutingConfig
from photonic_router.flow_options import FlowOptions
from photonic_router.python_call import settings_for
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.stage_observer import observe_stages
from photonic_router.routing_layers import CENTERLINE_LAYER
from photonic_router.run_arguments import build_arg_parser, flow_options_of

from tests.test_route_file import _CIRCUIT

_TOML = """
[flags]
crossings = false
bend-radius-um = 8.0
chip-add-x-um = 40

[config]
router.search.long_straight_congestion_weight = 0.05
"""


@pytest.fixture
def circuit(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    Path("mine.toml").write_text(_TOML)
    return Path("mine.py")


def test_the_toml_beside_the_circuit_is_applied(circuit):
    config, options = settings_for(find_circuit(str(circuit)), None, None)

    assert options.optical.enable_crossings is False
    assert options.layout.bend_radius_um == 8.0
    assert options.obstacles.chip_add_x_um == 40.0
    assert config.router.search.long_straight_congestion_weight == 0.05
    assert options.loading.benchmark_name == "mine"
    assert options.loading.circuit_file == Path("mine.py").resolve()


def test_what_the_caller_sets_goes_over_the_toml_and_the_rest_of_the_toml_stays(circuit):
    mine = RoutingConfig()
    mine = replace(
        mine,
        router=replace(
            mine.router, search=replace(mine.router.search, long_straight_congestion_weight=0.5)
        ),
    )

    config, options = settings_for(
        find_circuit(str(circuit)),
        mine,
        FlowOptions.from_names(bend_radius_um=12.0, directory=Path("out")),
    )

    assert options.layout.bend_radius_um == 12.0  # the caller's
    assert options.output.directory == Path("out")  # the caller's, the .toml is silent
    assert options.optical.enable_crossings is False  # the .toml's
    assert config.router.search.long_straight_congestion_weight == 0.5


def test_a_field_the_toml_does_not_set_keeps_the_default_of_the_call_from_python(circuit):
    """The command line has defaults of its own (`debug_timing`); they are not the .toml's."""
    _config, options = settings_for(find_circuit(str(circuit)), None, None)
    plain = FlowOptions()

    assert options.debug == plain.debug
    assert options.electrical == plain.electrical
    assert options.path_length == plain.path_length


def test_the_toml_can_be_left_out(circuit):
    config, options = settings_for(find_circuit(str(circuit)), None, None, circuit_toml=False)

    assert config == RoutingConfig()
    assert replace(options, loading=FlowOptions().loading) == FlowOptions()


def test_a_circuit_without_a_toml_is_routed_with_what_was_given(circuit):
    Path("mine.toml").unlink()
    given = FlowOptions.from_names(bend_radius_um=12.0)

    config, options = settings_for(find_circuit(str(circuit)), None, given)

    assert config == RoutingConfig()
    assert replace(options, loading=given.loading) == given


def test_the_settings_are_the_ones_of_the_command_line_for_the_same_file(circuit, monkeypatch):
    """What the .toml changes is the same from both entries, field by field."""
    command_config, command_options = _command_line(monkeypatch, ["mine.py"])
    bare_options = run_arguments.run_settings(["mine.py"], toml_flags=[], toml_settings={}).options

    config, options = settings_for(find_circuit("mine.py"), None, None)

    assert config == command_config
    plain = FlowOptions()
    for group in ("optical", "layout", "obstacles", "path_length", "preplaced_grids", "output"):
        changed = getattr(command_options, group) != getattr(bare_options, group)
        assert (getattr(options, group) != getattr(plain, group)) == changed, group
    assert options.optical.enable_crossings == command_options.optical.enable_crossings
    assert options.layout == command_options.layout
    assert options.obstacles.chip_add_x_um == command_options.obstacles.chip_add_x_um


def _command_line(monkeypatch, argv: list[str]) -> tuple[RoutingConfig, FlowOptions]:
    """What `cli.main(argv)` hands to the run."""
    seen: list[tuple[RoutingConfig, FlowOptions]] = []
    monkeypatch.setattr(cli, "route_benchmark", lambda c, o: seen.append((c, o)))
    cli.main(argv)
    return seen[0]


@pytest.mark.parametrize(
    ("flag", "in_toml", "field", "of_caller", "in_map"),
    [
        ("grid-size-um", "2.0", "grid_size_um", 1.0, "grid_size_um"),
        ("waveguide-clearance-um", "3.0", "waveguide_clearance_um", 5.0, "clearance_um"),
        ("heater-clearance-um", "12.0", "heater_clearance_um", 7.0, "heater_clearance_um"),
        ("chip-add-x-um", "40", "chip_add_x_um", 77.0, "chip_add_x_um"),
        ("chip-add-y-um", "40", "chip_add_y_um", 77.0, "chip_add_y_um"),
        # the older name of the clearance: one value, taken into the one field
        ("waveguide-clearance-um", "3.0", "obstacle_clearance_um", 5.0, "clearance_um"),
        ("obstacle-mode", "bounding_boxes", "obstacle_mode", "polygons", "obstacle_mode"),
        (
            "clear-port-open-cells-from-static",
            "false",
            "clear_port_open_cells_from_static",
            True,
            "clear_port_open_cells_from_static",
        ),
        ("include-heater-obstacles", "true", "include_heater_obstacles", False, None),
    ],
)
def test_a_field_of_the_obstacles_the_caller_sets_goes_over_the_toml_into_the_map(
    circuit, flag, in_toml, field, of_caller, in_map
):
    """The map and the rest of the run are built from the same value (review of 253, point 1)."""
    Path("mine.toml").write_text(f"[flags]\n{flag} = '{in_toml}'\nbend-radius-um = 8.0\n")

    _config, options = settings_for(
        find_circuit("mine.py"), None, FlowOptions.from_names(**{field: of_caller})
    )

    held_in = "waveguide_clearance_um" if field == "obstacle_clearance_um" else field
    assert getattr(options.obstacles, held_in) == of_caller
    assert options.obstacles.static_obstacle_config is None  # built from the fields, by the flow
    if in_map is not None:
        assert getattr(options.obstacles.map_config()[0], in_map) == of_caller
    assert options.layout.bend_radius_um == 8.0  # the rest of the .toml stays


def test_the_map_of_a_run_from_python_is_the_one_of_the_command_line(circuit, monkeypatch):
    Path("mine.toml").write_text(
        "[flags]\ngrid-size-um = 1.0\nwaveguide-clearance-um = 3.0\nchip-add-y-um = 12\n"
    )
    _config, command_options = _command_line(monkeypatch, ["mine.py"])

    _config, options = settings_for(find_circuit("mine.py"), None, None)

    assert options.obstacles.map_config() == command_options.obstacles.map_config()
    assert options.obstacles.map_config()[0].grid_size_um == 1.0


def test_a_set_in_the_flags_of_the_toml_is_applied_as_on_the_command_line(circuit, monkeypatch):
    """Review of 253, point 2: one function says what a run is routed with."""
    Path("mine.toml").write_text(
        "[flags]\nset = 'router.search.long_straight_congestion_weight=0.07'\n"
        "[config]\nrouter.search.long_straight_congestion_weight = 0.05\n"
    )
    command_config, _options = _command_line(monkeypatch, ["mine.py"])

    config, _options = settings_for(find_circuit("mine.py"), None, None)

    assert config.router.search.long_straight_congestion_weight == 0.07  # --set over [config]
    assert config == command_config


def test_a_field_the_caller_sets_to_its_default_is_not_seen_as_set(circuit):
    """The loss the docstring of `run_file` names: the .toml wins, `circuit_toml=False` is the way."""
    at_default = FlowOptions.from_names(bend_radius_um=FlowOptions().layout.bend_radius_um)

    _config, options = settings_for(find_circuit("mine.py"), None, at_default)
    _config, without = settings_for(find_circuit("mine.py"), None, at_default, circuit_toml=False)

    assert options.layout.bend_radius_um == 8.0  # the .toml's
    assert without.layout.bend_radius_um == at_default.layout.bend_radius_um


def test_a_command_line_without_flags_has_the_defaults_of_the_call_from_python():
    """One set of defaults (issue 254): every field of the options of a bare command line
    is the field of `FlowOptions()`, the fields the flow resolves later included. The one
    exception is named: `debug_timing` is on on the command line and off in the call from
    Python, which is a default a user sees and not yet chosen."""
    bare = flow_options_of(build_arg_parser().parse_args(["benes_4x4_flat"]))
    plain = FlowOptions()

    differs = [
        f"{group.name}.{leaf.name}"
        for group in dataclasses.fields(plain)
        for leaf in dataclasses.fields(getattr(plain, group.name))
        if getattr(getattr(bare, group.name), leaf.name)
        != getattr(getattr(plain, group.name), leaf.name)
    ]

    assert differs == ["loading.benchmark_name", "debug.debug_timing"]
    assert (bare.debug.debug_timing, plain.debug.debug_timing) == (True, False)


@pytest.mark.parametrize(
    ("flags", "field"),
    [
        (["--ripup-history-weight", "3.5"], "optical.ripup_reroute_config.history_weight"),
        (["--electrical-pad-side", "bottom"], "electrical.electrical_config.pad_side"),
        (["--waveguide-clearance-um", "1.5"], "obstacles.waveguide_clearance_um"),
    ],
)
def test_a_flag_that_is_given_fills_the_field_a_bare_command_line_leaves_open(flags, field):
    bare = flow_options_of(build_arg_parser().parse_args(["benes_4x4_flat"]))
    given = flow_options_of(build_arg_parser().parse_args(["benes_4x4_flat", *flags]))

    def of(options: object) -> object:
        for name in field.split("."):
            options = getattr(options, name, None)
        return options

    assert of(bare) is None
    assert str(of(given)) == flags[1]


def test_a_flag_of_the_toml_at_the_default_of_the_command_line_is_not_seen_as_set(circuit):
    """`debug-timing` is on on the command line and off in `FlowOptions()` (issue 254)."""
    Path("mine.toml").write_text("[flags]\ndebug-timing = true\n")

    _config, options = settings_for(find_circuit("mine.py"), None, None)

    assert options.debug.debug_timing is False


def test_the_tile_router_of_the_caller_drops_the_crossing_flags_of_the_toml(circuit, monkeypatch):
    """As `--preplaced-crossing-grids true` does on the command line."""
    Path("mine.toml").write_text("[flags]\ncrossings = true\nbend-radius-um = 8.0\n")
    _config, command_options = _command_line(
        monkeypatch, ["mine.py", "--preplaced-crossing-grids", "true"]
    )

    _config, options = settings_for(
        find_circuit("mine.py"), None, FlowOptions.from_names(preplaced_crossing_grids=True)
    )

    assert options.optical.enable_crossings is None  # dropped, not True
    assert options.preplaced_grids == command_options.preplaced_grids
    assert options.preplaced_grids.standard_router_crossings is True  # kept for the fallback
    assert options.layout.bend_radius_um == 8.0
    assert options.crossings_enabled() is command_options.crossings_enabled() is False


def test_a_configuration_of_the_electrical_stage_is_laid_over_the_toml_field_by_field(circuit):
    Path("mine.toml").write_text("[flags]\nelectrical-pad-pitch-um = 150\n")
    mine = ElectricalRoutingConfig(pad_side="bottom")

    _config, options = settings_for(
        find_circuit("mine.py"), None, FlowOptions.from_names(electrical_config=mine)
    )

    assert options.electrical.electrical_config is not None
    assert options.electrical.electrical_config.pad_side == "bottom"  # the caller's
    assert options.electrical.electrical_config.pad_pitch_um == 150.0  # the .toml's


def test_a_circuit_given_by_its_name_gets_its_toml(monkeypatch):
    """`heater_s_mod` is a module of `benchmarks` with a `.toml` beside it."""
    command_config, command_options = _command_line(monkeypatch, ["heater_s_mod"])
    found = find_circuit("heater_s_mod")
    assert found.file is None and found.flags

    config, options = settings_for(found, None, None)

    assert config == command_config
    assert options.obstacles.map_config() == command_options.obstacles.map_config()
    assert options.layout == command_options.layout
    assert options.loading == command_options.loading


def test_a_circuit_outside_the_working_directory_gets_the_toml_beside_it(
    circuit, tmp_path, monkeypatch
):
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    monkeypatch.chdir(elsewhere)

    _config, options = settings_for(find_circuit(str(tmp_path / "mine.py")), None, None)

    assert options.layout.bend_radius_um == 8.0
    assert options.loading.circuit_file == tmp_path / "mine.py"


def test_a_gds_circuit_gets_the_flags_of_its_toml(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    layout = kdb.Layout()
    layout.create_cell("top")
    layout.write("chip.gds")
    Path("chip.toml").write_text("[flags]\nbend-radius-um = 8.0\n")
    _config, command_options = _command_line(monkeypatch, ["chip.gds"])

    _config, options = settings_for(find_circuit("chip.gds"), None, None)

    assert options.layout.bend_radius_um == 8.0
    assert options.layout == command_options.layout
    assert options.loading == command_options.loading


@pytest.mark.parametrize(
    ("toml", "says"),
    [
        ("[flags]\nno-such-flag = 1\n", r"the `\[flags\]` of the `.toml` of 'mine'"),
        ("[flags]\nbend-radius-um = 'wide'\n", r"the `\[flags\]` of the `.toml` of 'mine'"),
        ("[flags]\ndescribe-circuit = true\n", "describe-circuit is a switch of the command line"),
        ("[flags]\nhelp = 1\n", r"the `\[flags\]` of the `.toml` of 'mine'"),
        ("[flags]\nconfiguration = 'bogus'\n", r"the `\[flags\]` of the `.toml` of 'mine'"),
        ("[flags]\nset = 'router.search.no_such=1'\n", r"the `.toml` of 'mine': --set"),
        ("[config]\nrouter.search.no_such = 1\n", r"the `.toml` of 'mine': \[config\]"),
    ],
)
def test_a_toml_that_cannot_be_taken_is_wrong_input_and_ends_no_program(circuit, toml, says):
    Path("mine.toml").write_text(toml)

    result = photonic_router.run_file("mine.py")

    assert result.end is photonic_router.RunEnd.WRONG_INPUT and result.name == "mine"
    assert result.error is not None and result.error.kind == "CircuitError"
    assert re.search(says, result.error.message)
    with pytest.raises(photonic_router.CircuitError, match=says):
        photonic_router.route_file("mine.py")


def test_what_was_applied_is_logged_in_one_line(circuit, monkeypatch, caplog):
    monkeypatch.setattr(python_call, "run_benchmark", lambda *_: None)

    with caplog.at_level("INFO", logger="photonic_router.python_call"):
        photonic_router.run_file("mine.py")

    assert [record.getMessage().strip() for record in caplog.records] == [
        (
            "- The .toml of 'mine' applied: flags: crossings, bend-radius-um, chip-add-x-um; "
            "settings: router.search.long_straight_congestion_weight"
        )
    ]


def _has_centre_lines(gds_file: Path) -> bool:
    layout = kdb.Layout()
    layout.read(str(gds_file))
    index = layout.find_layer(*CENTERLINE_LAYER)
    return index is not None and not layout.top_cell().begin_shapes_rec(index).at_end()


@pytest.mark.e2e
def test_a_run_from_python_is_routed_with_the_toml(circuit):
    """The .toml switches the centre-line paths off; the written file shows which run it was."""
    Path("mine.toml").write_text("[flags]\ncenterline-paths = false\n")

    with_toml = photonic_router.run_file("mine.py")
    without = photonic_router.run_file(
        "mine.py", options=FlowOptions.from_names(directory=Path("b")), circuit_toml=False
    )

    assert with_toml.ok and without.ok
    assert with_toml.gds_file is not None and without.gds_file is not None
    assert not _has_centre_lines(with_toml.gds_file)
    assert _has_centre_lines(without.gds_file)


def _area(gds_file: Path, layer: tuple[int, int] = (1, 0)) -> int:
    layout = kdb.Layout()
    layout.read(str(gds_file))
    return int(kdb.Region(layout.top_cell().begin_shapes_rec(layout.layer(*layer))).area())


@pytest.mark.e2e
def test_two_runs_of_one_circuit_in_one_process_give_the_same_file(circuit):
    first = photonic_router.run_file("mine.py", options=FlowOptions.from_names(directory=Path("a")))
    second = photonic_router.run_file(
        "mine.py", options=FlowOptions.from_names(directory=Path("b"))
    )

    assert first.ok and second.ok
    assert first.gds_file is not None and second.gds_file is not None
    assert first.summary["nets"] == second.summary["nets"] == "1"
    assert _area(first.gds_file) == _area(second.gds_file) > 0


@pytest.mark.e2e
def test_a_clearance_of_the_caller_is_the_one_the_run_is_routed_and_checked_with(circuit):
    """Review of 253, point 1, in a run: the map of the run has the caller's grid."""
    Path("mine.toml").write_text("[flags]\ngrid-size-um = 2.0\nchip-add-x-um = 40\n")
    seen: list[float] = []

    def note(_stage: str, settings: SessionSettings | None, _product: object) -> None:
        if settings is not None:
            seen.append(settings.obstacle_config.grid_size_um)

    with observe_stages(note):
        result = photonic_router.run_file(
            "mine.py", options=FlowOptions.from_names(grid_size_um=1.0)
        )

    assert result.ok
    assert set(seen) == {1.0}


def test_the_clearance_is_in_one_field_whichever_name_it_was_given_under():
    """`obstacle_clearance_um` is an older name: its value goes where the flow reads it."""
    older = FlowOptions.from_names(obstacle_clearance_um=5.0).obstacles
    both = FlowOptions.from_names(obstacle_clearance_um=5.0, waveguide_clearance_um=2.0).obstacles

    assert (older.waveguide_clearance_um, older.obstacle_clearance_um) == (5.0, None)
    assert older.map_config()[0].clearance_um == 5.0
    assert (both.waveguide_clearance_um, both.obstacle_clearance_um) == (2.0, None)
    assert older == FlowOptions.from_names(waveguide_clearance_um=5.0).obstacles


@pytest.mark.parametrize(
    ("asked", "says"),
    [
        (["--configuration", "bogus"], "invalid choice: 'bogus'"),
        (["--configuration"], "expected one argument"),  # the flag as the last token
    ],
)
def test_a_configuration_that_is_none_raises_for_a_caller_and_ends_the_program_briefly(
    asked, says, capsys
):
    """For a caller no program ends; for the program the usage is the three lines of the one flag."""
    with pytest.raises(run_arguments.FlagError, match=says):
        run_arguments.configuration_flags(["x", *asked], for_a_caller=True)
    with pytest.raises(run_arguments.FlagError, match=says):
        run_arguments.run_settings(
            ["benes_8x8", *asked], toml_flags=[], toml_settings={}, for_a_caller=True
        )
    capsys.readouterr()

    with pytest.raises(SystemExit) as ended:
        run_arguments.run_settings(["benes_8x8", *asked], toml_flags=[], toml_settings={})

    printed = capsys.readouterr().err
    assert ended.value.code == 2 and says in printed
    assert len(printed.splitlines()) <= 4 and "--bend-radius-um" not in printed


def test_what_was_applied_is_said_in_one_place_for_the_command_line_and_the_page(
    circuit, capsys, monkeypatch
):
    """`cli.main` prints these lines; the process of the page logs the same ones."""
    Path("mine.toml").write_text(
        "[flags]\nbend-radius-um = 8.0\n"
        "[config]\nrouter.search.long_straight_congestion_weight = 1.0\n"
    )
    own = ["mine.py", "--configuration", "tiles"]
    flags, settings = run_arguments.load_benchmark_defaults("mine.py")
    taken = run_arguments.run_settings(own, toml_flags=flags, toml_settings=settings)

    lines = run_arguments.what_was_applied(taken, own, settings)

    weight = "router.search.long_straight_congestion_weight"
    assert lines == [
        "      - Benchmark stable defaults applied: --bend-radius-um 8.0",
        f"      - Benchmark settings applied: {weight}",
        "      - Configuration 'tiles' flags applied: --preplaced-crossing-grids true --verbose-routes",
        f"      - Settings that differ from their defaults: {weight}=1.0",
    ]
    monkeypatch.setattr(cli, "route_benchmark", lambda _config, _options: None)
    cli.main(own)
    assert capsys.readouterr().out.splitlines() == lines
    alone = run_arguments.run_settings(["mine.py"], toml_flags=[], toml_settings={})
    assert run_arguments.what_was_applied(alone, ["mine.py"], {}) == []


@pytest.mark.parametrize(
    ("asked", "why"),
    [
        (["--crossing-mode", "discover"], "--crossing-mode is discover"),
        (["--configuration", "discover"], "--crossing-mode is discover"),
        ([], "--crossing-mode is discover"),  # the default of the command line
        (["--crossing-mode", "guided", "--crossings", "false"], "--crossings is false"),
    ],
)
@pytest.mark.parametrize(
    "order", ["plan-crossings-asc", "plan-crossings-desc", "plan-crossings-hybrid"]
)
def test_a_net_order_that_needs_the_plan_is_a_flag_that_cannot_be_taken_without_it(
    asked, why, order, capsys
):
    """Issue 297: such a run ended as an internal error (exit code 70) after the circuit was
    built. The plan is made by the guided crossing mode with crossings on, which the flags
    say; as a flag that cannot be taken the run ends with exit code 2 before anything is
    built."""
    says = f"--net-order {order} needs the topology plan: run with --crossing-mode guided"

    with pytest.raises(run_arguments.FlagError, match=says) as refused:
        run_arguments.run_settings(
            ["benes_4x4", *asked, "--net-order", order],
            toml_flags=[],
            toml_settings={},
            for_a_caller=True,
        )
    assert f"({why})" in str(refused.value)
    with pytest.raises(SystemExit) as ended:
        run_arguments.run_settings(
            ["benes_4x4", *asked, "--net-order", order], toml_flags=[], toml_settings={}
        )
    assert ended.value.code == 2
    assert says in capsys.readouterr().err


@pytest.mark.parametrize(
    "asked",
    [
        ["--crossing-mode", "guided", "--net-order", "plan-crossings-desc"],
        ["--configuration", "guided", "--net-order", "plan-crossings-asc"],
        [
            "--crossing-mode",
            "guided",
            "--crossings",
            "true",
            "--net-order",
            "plan-crossings-hybrid",
        ],
        ["--crossing-mode", "discover", "--net-order", "topological-span"],
        ["--crossing-mode", "discover", "--crossings", "false"],
    ],
)
def test_a_net_order_whose_plan_is_made_and_one_that_needs_none_are_taken(asked):
    settings = run_arguments.run_settings(
        ["benes_4x4", *asked], toml_flags=[], toml_settings={}, for_a_caller=True
    )

    assert settings.args.net_order in (None, asked[-1])
