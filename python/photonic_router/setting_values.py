"""Reading the value of a setting from text.

A setting of `photonic_router.config.RoutingConfig` is named by its path,
`<group>.<field>`, and set from text in two places: `--set` on the command
line and the `[config]` table of a benchmark's file. Both come here, and
there is one rule per declared type of a field:

* a switch (`bool`): `true` or `false` (also `1`, `0`, `on`, `off`, `yes`,
  `no`);
* a number (`int`, `float`): the number, finite, and not below the smallest
  value `MINIMUM` gives for the field;
* a word (`str`): the text without the blanks around it, and one of
  `ALLOWED` where the field has a closed set of words;
* a list (`tuple`, `frozenset`): its items between commas; a pair of cells
  is `x,y` and several pairs are put between semicolons;
* a field that may be unset (`... | None`): `none` unsets it.

A value that does not fit raises `ValueError` and names the setting; no
rule keeps a default in silence. `replace_path` puts a value into the
frozen tree.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Callable
from dataclasses import replace
from typing import TYPE_CHECKING, TypeVar

from photonic_router.config import ALL_NETS, RoutingConfig

if TYPE_CHECKING:
    from _typeshed import DataclassInstance

#: any frozen configuration dataclass of the tree, rebuilt by `replace_path`
_DataclassT = TypeVar("_DataclassT", bound="DataclassInstance")

#: The words that switch a setting on, and the ones that switch it off.
SWITCH_ON_WORDS = frozenset({"1", "true", "yes", "on"})
SWITCH_OFF_WORDS = frozenset({"0", "false", "no", "off"})
#: The word that unsets a field that may be unset.
UNSET_WORD = "none"

#: The smallest value a number may take, by the path of its field. A field
#: that is not named has no lower bound. A net id and a count of the kernel
#: are unsigned there, so they are held to 0 here.
MINIMUM: dict[str, float] = {
    "router.negotiation.budget_first": 1,
    "router.negotiation.budget_first_retry": 1,
    "router.negotiation.budget_retry": 1,
    "router.search.astar_timeout_ms": 0,
    "router.search.max_dense_states": 1,
    "router.search.long_straight_congestion_weight": 0,
    "router.diagnostics.trace_crossing_candidate_max": 0,
    "router.diagnostics.trace_crossing_net": 0,
    "router.diagnostics.trace_crossing_pending_threshold": 0,
    "router.diagnostics.trace_crossing_perp_reject_threshold": 0,
    "router.diagnostics.trace_partner_net": 0,
    "router.diagnostics.trace_plain_route_net": 0,
    "router.diagnostics.trace_endpoint_correction_net": 0,
    "router.diagnostics.crossing_mismatch_dump_net": 0,
    "crossing_plan.collision_crossing_search_loss_um": 0,
    "crossing_plan.planned_crossing_search_loss_um": 0,
    "fanout.dense_fanout_min_ports": 2,
    "fanout.fanout_stub_forward_cells": 0,
    "fanout.fanout_stub_x_offset_cells": 0,
    "fanout.stub_port_lane_half_width_cells": 0,
    "fanout.stub_port_lane_length_cells": 0,
    "search.routing_window_max_expansions": 0,
    "diagnostics.debug_execution_limit": 1,
}

#: The words a field takes, where the set is closed, by the path of the field.
ALLOWED: dict[str, frozenset[str]] = {
    "search.heap_tie_breaker": frozenset({"smaller_g", "larger_g"}),
}


def replace_path(config: _DataclassT, path: tuple[str, ...], value: object) -> _DataclassT:
    """Set the field named by `path` (a chain of group names ending in a
    leaf) on `config`, rebuilding every frozen dataclass along the way."""
    head, *rest = path
    if not rest:
        return replace(config, **{head: value})
    child = getattr(config, head)
    return replace(config, **{head: replace_path(child, tuple(rest), value)})


def setting_paths(config: object | None = None, prefix: tuple[str, ...] = ()) -> list[str]:
    """The dotted path of every leaf setting of `RoutingConfig`, in the
    order of declaration."""
    node = RoutingConfig() if config is None else config
    assert dataclasses.is_dataclass(node) and not isinstance(node, type)
    paths: list[str] = []
    for field in dataclasses.fields(node):
        value = getattr(node, field.name)
        if dataclasses.is_dataclass(value):
            paths += setting_paths(value, (*prefix, field.name))
        else:
            paths.append(".".join((*prefix, field.name)))
    return paths


def declared_type(name: str) -> str:
    """The type the field at the path `name` is declared with, as written."""
    path = name.split(".")
    owner: object = RoutingConfig()
    for part in path[:-1]:
        owner = getattr(owner, part)
    assert dataclasses.is_dataclass(owner) and not isinstance(owner, type)
    declared = {field.name: field.type for field in dataclasses.fields(owner)}
    return str(declared[path[-1]])


def _number(name: str, text: str, kind: type[int | float]) -> int | float:
    try:
        value = kind(text)
    except ValueError as error:
        word = "a whole number" if kind is int else "a number"
        raise ValueError(f"{name}: {text!r} is not {word}") from error
    if not math.isfinite(value):
        raise ValueError(f"{name}: {text!r} is not finite")
    smallest = MINIMUM.get(name)
    if smallest is not None and value < smallest:
        raise ValueError(f"{name}: {text!r} is below {smallest:g}")
    return value


def _items(name: str, text: str) -> list[str]:
    """The items of a list between commas; no text is the empty list."""
    if not text.strip():
        return []
    items = [item.strip() for item in text.split(",")]
    if not all(items):
        raise ValueError(f"{name}: {text!r} has an empty item")
    return items


def _cell(name: str, text: str) -> tuple[int, int]:
    parts = _items(name, text)
    if len(parts) != 2:
        raise ValueError(f"{name}: {text!r} is not a cell, which is x,y")
    return int(_number(name, parts[0], int)), int(_number(name, parts[1], int))


def _switch(name: str, text: str) -> bool:
    word = text.lower()
    if word not in SWITCH_ON_WORDS | SWITCH_OFF_WORDS:
        raise ValueError(f"{name}: a switch takes true or false, not {text!r}")
    return word in SWITCH_ON_WORDS


def _word(name: str, text: str) -> str:
    words = ALLOWED.get(name)
    if words is not None and text not in words:
        raise ValueError(f"{name}: {text!r} is not one of {', '.join(sorted(words))}")
    return text


def _whole_numbers(name: str, text: str) -> tuple[int, ...]:
    return tuple(int(_number(name, item, int)) for item in _items(name, text))


def _cells(name: str, text: str) -> tuple[tuple[int, int], ...]:
    if not text.strip():
        return ()
    return tuple(_cell(name, pair) for pair in text.split(";"))


def _net_names(name: str, text: str) -> tuple[str, ...] | str:
    return ALL_NETS if text == ALL_NETS else tuple(_items(name, text))


#: The rule that reads a value, by the declared type of the field without
#: its `| None`.
_RULES: dict[str, Callable[[str, str], object]] = {
    "bool": _switch,
    "int": lambda name, text: int(_number(name, text, int)),
    "float": lambda name, text: float(_number(name, text, float)),
    "str": _word,
    "tuple[int, ...]": _whole_numbers,
    "frozenset[int]": lambda name, text: frozenset(_whole_numbers(name, text)),
    "frozenset[str]": lambda name, text: frozenset(_items(name, text)),
    "tuple[int, int]": _cell,
    "tuple[tuple[int, int], ...]": _cells,
    "tuple[str, ...] | str": _net_names,
}


def read_value(name: str, raw: str) -> object:
    """The value of the setting at the path `name` that the text `raw`
    spells, by the rule of the field's declared type.

    Raises:
        ValueError: the text does not fit the field; the message names it.
    """
    declared = declared_type(name)
    text = raw.strip()
    if declared.endswith("| None") and text.lower() == UNSET_WORD:
        return None
    rule = _RULES.get(declared.removesuffix("| None").strip())
    if rule is None:
        raise ValueError(f"{name}: no rule reads a value of type {declared}")
    return rule(name, text)


__all__ = [
    "ALLOWED",
    "MINIMUM",
    "SWITCH_OFF_WORDS",
    "SWITCH_ON_WORDS",
    "UNSET_WORD",
    "declared_type",
    "read_value",
    "replace_path",
    "setting_paths",
]
