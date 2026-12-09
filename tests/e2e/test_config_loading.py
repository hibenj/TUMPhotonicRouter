"""`photonic_router.config_loading.build_config`: defaults, then the
benchmark's `[config]` table (`benchmarks/<name>.toml`), then the process environment; nothing is
written to os.environ."""

from __future__ import annotations

import os

import pytest
from photonic_router import cli
from photonic_router.config import RoutingConfig
from photonic_router.config_loading import (
    build_config,
    differences_from_defaults,
    setting_paths,
)
from photonic_router.env_overlay import ENV_OVERLAY

WEIGHT = "PHOTONIC_ROUTER_LONG_STRAIGHT_CONGESTION_WEIGHT"
STUB = "PHOTONIC_ROUTER_FANOUT_STUB_BEND_DEGREES"


def test_defaults_when_nothing_is_set():
    assert build_config(None, {}) == RoutingConfig()


def test_stable_block_applies_when_the_environment_is_silent():
    config = build_config({WEIGHT: "0.05", STUB: "45"}, {})
    assert config.router.search.long_straight_congestion_weight == 0.05
    assert config.fanout.fanout_stub_bend_degrees == "45"


def test_environment_beats_the_stable_block():
    config = build_config({WEIGHT: "0.05"}, {WEIGHT: "1.0"})
    assert config.router.search.long_straight_congestion_weight == 1.0


def test_a_name_absent_from_both_keeps_its_default():
    config = build_config({WEIGHT: "0.05"}, {"UNRELATED": "x"})
    assert config.router.negotiation == RoutingConfig().router.negotiation


def test_main_hands_the_built_config_to_the_flow_without_touching_os_environ(monkeypatch):
    monkeypatch.delenv(WEIGHT, raising=False)
    monkeypatch.setattr(
        cli,
        "_benchmark_stable_defaults",
        lambda argv: (["--crossing-mode", "discover"], {WEIGHT: "0.05"}),
    )
    captured: dict[str, object] = {}

    def fake_route_benchmark(config, options):
        captured["benchmark"] = options.loading.benchmark_name
        captured["config"] = config
        captured["crossing_mode"] = options.optical.crossing_mode
        return object()

    # The entry point the command line calls is
    # `photonic_router.flow.route_benchmark(config, options)`; `main` is
    # `photonic_router.cli.main` (and `routing_flow.main` is that same object).
    monkeypatch.setattr(cli, "route_benchmark", fake_route_benchmark)
    cli.main(["benes_4x4"])

    assert captured["benchmark"] == "benes_4x4"
    assert captured["crossing_mode"] == "discover"
    assert captured["config"].router.search.long_straight_congestion_weight == 0.05
    assert WEIGHT not in os.environ


def test_set_wins_over_the_block_and_the_environment():
    config = build_config(
        {WEIGHT: "0.05"},
        {WEIGHT: "1.0"},
        ["router.search.long_straight_congestion_weight=0.25"],
    )
    assert config.router.search.long_straight_congestion_weight == 0.25


def test_set_reads_a_number_by_the_rules_of_its_field():
    config = build_config(None, {}, ["router.negotiation.budget_first=500000"])
    assert config.router.negotiation.budget_first == 500_000


def test_set_reads_a_switch_as_true_or_false_and_nothing_else():
    on = build_config(None, {}, ["router.negotiation.disable_braid_repair=true"])
    assert on.router.negotiation.disable_braid_repair is True
    off = build_config(None, {}, ["router.negotiation.crossing_free_unplanned=false"])
    assert off.router.negotiation.crossing_free_unplanned is False
    # a switch that is unset by default is a switch all the same
    unset = build_config(None, {}, ["search.routing_window_fallback_full_grid=true"])
    assert unset.search.routing_window_fallback_full_grid is True
    with pytest.raises(ValueError, match="a switch takes true or false"):
        build_config(None, {}, ["router.negotiation.disable_braid_repair=maybe"])


def test_a_later_set_wins_over_an_earlier_one():
    config = build_config(
        None,
        {},
        ["router.negotiation.budget_first=1", "router.negotiation.budget_first=2"],
    )
    assert config.router.negotiation.budget_first == 2


def test_set_refuses_a_name_that_is_no_setting_and_names_a_close_one():
    with pytest.raises(ValueError, match=r"did you mean router\.negotiation\.budget_first"):
        build_config(None, {}, ["router.negotiation.budget_frist=1"])
    with pytest.raises(ValueError, match=r"takes <group>\.<field>=<value>"):
        build_config(None, {}, ["router.negotiation.budget_first"])


def test_every_setting_a_variable_reaches_can_be_set_by_its_path():
    paths = set(setting_paths())
    assert {".".join(entry.path) for entry in ENV_OVERLAY} <= paths


def test_the_differences_from_the_defaults_name_what_was_set():
    assert differences_from_defaults(RoutingConfig()) == []
    config = build_config(None, {}, ["router.negotiation.budget_first=7"])
    assert differences_from_defaults(config) == [("router.negotiation.budget_first", 7)]


def test_main_refuses_an_unknown_setting_before_it_routes(monkeypatch):
    monkeypatch.setattr(cli, "route_benchmark", lambda *_: pytest.fail("routed"))
    with pytest.raises(SystemExit, match="no setting is named"):
        cli.main(["benes_4x4_flat", "--set", "router.nothing=1"])


def test_every_setting_set_takes_has_a_rule_for_its_value() -> None:
    """`--set` guesses no value from a field's type: a setting is a switch or
    a variable's rule reads it, so a number never passes without its bounds."""
    from photonic_router import config_loading

    without_a_rule = [
        path
        for path in config_loading.setting_paths()
        if not config_loading._is_switch(tuple(path.split(".")))
        and config_loading._variable_of(tuple(path.split("."))) is None
    ]
    assert without_a_rule == []


def test_the_flow_options_of_an_empty_command_line_are_the_default_options() -> None:
    """One set of defaults: `FlowOptions()` routes as the command line with
    no flag does. The fields left out say the same thing in two spellings
    (unset, which the flow resolves to the value the command line spells
    out) or do not touch routing (`debug_timing`)."""
    import dataclasses

    from photonic_router.flow_options import FlowOptions

    same_value_spelled_out = {
        "obstacles.static_obstacle_config",
        "obstacles.waveguide_clearance_um",
        "optical.ripup_reroute_config",
        "electrical.electrical_config",
    }
    not_routing = {"debug.debug_timing"}

    def leaves(node: object, prefix: str = "") -> dict[str, object]:
        assert dataclasses.is_dataclass(node) and not isinstance(node, type)
        found: dict[str, object] = {}
        for field in dataclasses.fields(node):
            value = getattr(node, field.name)
            if dataclasses.is_dataclass(value) and not prefix:
                found |= leaves(value, f"{field.name}.")
            else:
                found[prefix + field.name] = value
        return found

    from_command_line = leaves(cli._flow_options(cli._build_arg_parser().parse_args([])))
    from_python = leaves(FlowOptions())
    different = {name for name in from_python if from_python[name] != from_command_line[name]}
    assert different == same_value_spelled_out | not_routing


def test_crossings_left_unset_are_on_and_off_with_the_preplaced_grids() -> None:
    from photonic_router.flow_options import FlowOptions

    assert FlowOptions().crossings_enabled() is True
    assert FlowOptions.from_names(preplaced_crossing_grids=True).crossings_enabled() is False
    asked = FlowOptions.from_names(preplaced_crossing_grids=True, enable_crossings=True)
    assert asked.crossings_enabled() is True  # the flow refuses this pair
