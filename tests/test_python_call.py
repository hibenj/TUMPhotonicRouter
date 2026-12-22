"""The call from Python routes what the command line routes (decision record 0024).

The `.toml` beside a circuit is applied; what the caller sets goes over it.
"""

from __future__ import annotations

import re
from dataclasses import replace
from pathlib import Path

import klayout.db as kdb
import photonic_router
import pytest
from photonic_router import cli, python_call
from photonic_router.circuits import find_circuit
from photonic_router.config import RoutingConfig
from photonic_router.flow_options import FlowOptions
from photonic_router.python_call import settings_for
from photonic_router.routing_layers import CENTERLINE_LAYER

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
    seen: list[tuple[RoutingConfig, FlowOptions]] = []
    monkeypatch.setattr(cli, "route_benchmark", lambda c, o: seen.append((c, o)))
    cli.main(["mine.py"])
    command_config, command_options = seen[0]
    _bare_config, bare_options = cli.circuit_defaults(
        replace(find_circuit("mine.py"), flags={}, settings={})
    )

    config, options = settings_for(find_circuit("mine.py"), None, None)

    assert config == command_config
    plain = FlowOptions()
    for group in ("optical", "layout", "obstacles", "path_length", "preplaced_grids", "output"):
        changed = getattr(command_options, group) != getattr(bare_options, group)
        assert (getattr(options, group) != getattr(plain, group)) == changed, group
    assert options.optical.enable_crossings == command_options.optical.enable_crossings
    assert options.layout == command_options.layout
    assert options.obstacles.chip_add_x_um == command_options.obstacles.chip_add_x_um


@pytest.mark.parametrize(
    ("toml", "says"),
    [
        ("[flags]\nno-such-flag = 1\n", r"the `\[flags\]` of the `.toml` of 'mine'"),
        ("[flags]\nbend-radius-um = 'wide'\n", r"the `\[flags\]` of the `.toml` of 'mine'"),
        ("[flags]\ndescribe-circuit = true\n", "describe-circuit is a switch of the command line"),
        ("[config]\nrouter.search.no_such = 1\n", r"the `\[config\]` of the `.toml` of 'mine'"),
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
