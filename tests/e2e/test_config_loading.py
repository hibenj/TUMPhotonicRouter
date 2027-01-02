"""`photonic_router.config_loading.build_config`: defaults, then the
benchmark's `[config]` table (`benchmarks/<name>.toml`), then the
assignments of `--set`; the process environment is not read."""

from __future__ import annotations

import pytest
from photonic_router import cli, run_arguments
from photonic_router.config import RoutingConfig
from photonic_router.config_loading import build_config, differences_from_defaults

WEIGHT = "router.search.long_straight_congestion_weight"
STUB = "fanout.fanout_stub_bend_degrees"


def test_defaults_when_nothing_is_set():
    assert build_config() == RoutingConfig()


def test_the_table_of_the_benchmark_is_applied():
    config = build_config({WEIGHT: "0.05", STUB: "45"})
    assert config.router.search.long_straight_congestion_weight == 0.05
    assert config.fanout.fanout_stub_bend_degrees == "45"


def test_the_environment_sets_nothing(monkeypatch):
    monkeypatch.setenv("PHOTONIC_ROUTER_LONG_STRAIGHT_CONGESTION_WEIGHT", "1.0")
    monkeypatch.setenv("PHOTONIC_ROUTER_NEGOTIATED_BUDGET_FIRST", "7")
    assert build_config() == RoutingConfig()
    assert build_config({WEIGHT: "0.05"}).router.search.long_straight_congestion_weight == 0.05


def test_the_table_refuses_a_name_that_is_no_setting_and_a_value_out_of_bounds():
    with pytest.raises(ValueError, match=r"\[config\]: no setting is named"):
        build_config({"LONG_STRAIGHT_CONGESTION_WEIGHT": "0.05"})
    with pytest.raises(ValueError, match=r"\[config\]: .*is below 0"):
        build_config({WEIGHT: "-1"})


def test_main_hands_the_built_config_to_the_flow(monkeypatch):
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


def test_set_wins_over_the_table_of_the_benchmark():
    config = build_config({WEIGHT: "0.05"}, [f"{WEIGHT}=0.25"])
    assert config.router.search.long_straight_congestion_weight == 0.25


def test_set_reads_a_number_by_the_rules_of_its_field():
    config = build_config(assignments=["router.negotiation.budget_first=500000"])
    assert config.router.negotiation.budget_first == 500_000


def test_set_reads_a_switch_as_true_or_false_and_nothing_else():
    on = build_config(assignments=["router.negotiation.disable_braid_repair=true"])
    assert on.router.negotiation.disable_braid_repair is True
    off = build_config(assignments=["router.negotiation.crossing_free_unplanned=false"])
    assert off.router.negotiation.crossing_free_unplanned is False
    # a switch that is unset by default is a switch all the same
    unset = build_config(assignments=["search.routing_window_fallback_full_grid=true"])
    assert unset.search.routing_window_fallback_full_grid is True
    with pytest.raises(ValueError, match="a switch takes true or false"):
        build_config(assignments=["router.negotiation.disable_braid_repair=maybe"])


def test_a_later_set_wins_over_an_earlier_one():
    config = build_config(
        assignments=["router.negotiation.budget_first=1", "router.negotiation.budget_first=2"],
    )
    assert config.router.negotiation.budget_first == 2


def test_set_refuses_a_name_that_is_no_setting_and_names_a_close_one():
    with pytest.raises(ValueError, match=r"did you mean router\.negotiation\.budget_first"):
        build_config(assignments=["router.negotiation.budget_frist=1"])
    with pytest.raises(ValueError, match=r"takes <group>\.<field>=<value>"):
        build_config(assignments=["router.negotiation.budget_first"])


def test_the_differences_from_the_defaults_name_what_was_set():
    assert differences_from_defaults(RoutingConfig()) == []
    config = build_config(assignments=["router.negotiation.budget_first=7"])
    assert differences_from_defaults(config) == [("router.negotiation.budget_first", 7)]


def test_main_refuses_an_unknown_setting_before_it_routes(monkeypatch, capsys):
    monkeypatch.setattr(cli, "route_benchmark", lambda *_: pytest.fail("routed"))
    with pytest.raises(SystemExit) as ended:
        cli.main(["benes_4x4_flat", "--set", "router.nothing=1"])
    assert ended.value.code == 2
    assert "error: --set: no setting is named" in capsys.readouterr().err


def test_the_flow_options_of_an_empty_command_line_are_the_default_options() -> None:
    """One set of defaults (issue 254): the options of a command line with no flag are
    `FlowOptions()` field by field, the fields the flow resolves later included (the command
    line leaves them open where its flags say the default). The one difference is named:
    `debug_timing` is on on the command line and off in the call from Python, a default a
    user sees that is not yet chosen; it does not touch routing."""
    import dataclasses

    from photonic_router.flow_options import FlowOptions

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

    from_command_line = leaves(
        run_arguments.flow_options_of(run_arguments.build_arg_parser().parse_args([]))
    )
    from_python = leaves(FlowOptions())
    different = {name for name in from_python if from_python[name] != from_command_line[name]}
    assert different == not_routing
    assert (from_command_line["debug.debug_timing"], from_python["debug.debug_timing"]) == (
        True,
        False,
    )


def test_crossings_left_unset_are_on_and_off_with_the_preplaced_grids() -> None:
    from photonic_router.flow_options import FlowOptions

    assert FlowOptions().crossings_enabled() is True
    assert FlowOptions.from_names(preplaced_crossing_grids=True).crossings_enabled() is False
    asked = FlowOptions.from_names(preplaced_crossing_grids=True, enable_crossings=True)
    assert asked.crossings_enabled() is True  # the flow refuses this pair
