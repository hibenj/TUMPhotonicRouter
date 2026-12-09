"""`photonic_router.setting_values`: one rule per declared type of a setting."""

from __future__ import annotations

import pytest
from photonic_router.config import ALL_NETS, RoutingConfig
from photonic_router.setting_values import (
    ALLOWED,
    MINIMUM,
    declared_type,
    read_value,
    replace_path,
    setting_paths,
)


def test_a_switch_takes_true_or_false_and_nothing_else():
    name = "router.negotiation.disable_braid_repair"
    for word in ("true", "1", "on", "yes", " TRUE "):
        assert read_value(name, word) is True
    for word in ("false", "0", "off", "no"):
        assert read_value(name, word) is False
    with pytest.raises(ValueError, match="a switch takes true or false"):
        read_value(name, "maybe")
    with pytest.raises(ValueError, match="a switch takes true or false"):
        read_value(name, "")


def test_a_switch_that_may_be_unset_takes_none_as_well():
    name = "search.long_straight_exempt_dense_fanout"
    assert read_value(name, "true") is True
    assert read_value(name, "false") is False
    assert read_value(name, "none") is None


def test_a_whole_number_is_read_and_held_to_its_smallest_value():
    name = "router.negotiation.budget_first"
    assert read_value(name, " 500000 ") == 500000
    with pytest.raises(ValueError, match="is below 1"):
        read_value(name, "0")
    with pytest.raises(ValueError, match="is not a whole number"):
        read_value(name, "1.5")
    with pytest.raises(ValueError, match="is not a whole number"):
        read_value(name, "many")


def test_a_number_is_finite_and_held_to_its_smallest_value():
    name = "router.search.long_straight_congestion_weight"
    assert read_value(name, "0.05") == pytest.approx(0.05)
    assert isinstance(read_value(name, "1"), float)
    with pytest.raises(ValueError, match="is below 0"):
        read_value(name, "-0.1")
    for text in ("nan", "inf"):
        with pytest.raises(ValueError, match="is not finite"):
            read_value(name, text)
    with pytest.raises(ValueError, match="is not a number"):
        read_value(name, "heavy")


def test_a_number_with_no_smallest_value_may_be_negative():
    assert "search.min_bend_weight" not in MINIMUM
    assert read_value("search.min_bend_weight", "-1") == -1.0


def test_none_unsets_a_field_that_may_be_unset_and_only_such_a_field():
    assert read_value("router.search.astar_timeout_ms", "none") is None
    assert read_value("fanout.fanout_stub_bend_degrees", "None") is None
    with pytest.raises(ValueError, match="is not a whole number"):
        read_value("router.negotiation.budget_first", "none")


def test_a_word_is_stripped_and_held_to_its_set_where_it_has_one():
    assert read_value("router.search.engine", " grid-dijkstra ") == "grid-dijkstra"
    assert read_value("search.heap_tie_breaker", "larger_g") == "larger_g"
    with pytest.raises(ValueError, match="is not one of larger_g, smaller_g"):
        read_value("search.heap_tie_breaker", "random")


def test_lists_are_read_between_commas():
    assert read_value("diagnostics.debug_route_first_nets", "3, 1,2") == (3, 1, 2)
    assert read_value("crossing_grid.router_layers", "6,2") == frozenset({2, 6})
    assert read_value("fanout.dense_fanout_instances", "a, b") == frozenset({"a", "b"})
    assert read_value("diagnostics.debug_route_first_nets", "") == ()
    with pytest.raises(ValueError, match="is not a whole number"):
        read_value("crossing_grid.router_layers", "6,x")
    for text in ("1,,2", "1,2,", ","):
        with pytest.raises(ValueError, match="has an empty item"):
            read_value("crossing_grid.router_layers", text)


def test_cells_are_pairs_and_several_stand_between_semicolons():
    assert read_value("router.diagnostics.move_diag_cell", "3,4") == (3, 4)
    assert read_value("router.diagnostics.probe_cells", "1,2; 3,4") == ((1, 2), (3, 4))
    assert read_value("router.diagnostics.probe_cells", "") == ()
    with pytest.raises(ValueError, match="is not a cell"):
        read_value("router.diagnostics.move_diag_cell", "3")
    with pytest.raises(ValueError, match="is not a cell"):
        read_value("router.diagnostics.probe_cells", "1,2;;3,4")


def test_the_net_name_trace_takes_the_star_or_names():
    name = "router.diagnostics.trace_endpoint_bump_nets"
    assert read_value(name, "*") == ALL_NETS
    assert read_value(name, "n1, n2") == ("n1", "n2")
    assert read_value(name, "none") is None


def test_every_setting_has_a_rule_for_its_type():
    """A new field with a type no rule reads fails here, not at a user."""
    samples = {
        "bool": "true",
        "int": "7",
        "float": "7",
        "str": "smaller_g",
        "tuple[int, ...]": "1,2",
        "frozenset[int]": "1,2",
        "frozenset[str]": "a,b",
        "tuple[int, int]": "1,2",
        "tuple[tuple[int, int], ...]": "1,2;3,4",
        "tuple[str, ...] | str": "*",
    }
    for name in setting_paths():
        base = declared_type(name).removesuffix("| None").strip()
        assert base in samples, f"{name}: no rule for {declared_type(name)}"
        read_value(name, samples[base])


def test_every_bound_and_every_set_of_words_names_a_setting():
    known = set(setting_paths())
    assert set(MINIMUM) <= known
    assert set(ALLOWED) <= known


def test_replace_path_rebuilds_the_frozen_tree():
    config = replace_path(RoutingConfig(), ("router", "negotiation", "budget_first"), 5)
    assert config.router.negotiation.budget_first == 5
    assert RoutingConfig().router.negotiation.budget_first == 2_000_000
