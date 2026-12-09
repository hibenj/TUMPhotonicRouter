"""Build the routing configuration for one run.

Precedence, lowest to highest: the dataclass defaults, the benchmark's
``[config]`` table of ``benchmarks/<name>.toml``, the process environment (a
variable already in the environment beats the benchmark's block), and the
assignments of the command line's ``--set`` (design note 0004). The block is
applied through the same overlay table as the environment, and the process
environment is never written. The other command-line flags are separate:
``cli.py`` turns them into the ``FlowOptions`` of ``flow_options.py``.
"""

from __future__ import annotations

import dataclasses
import difflib
import os
from collections.abc import Mapping, Sequence

from photonic_router.config import RoutingConfig
from photonic_router.env_overlay import (
    ENV_OVERLAY,
    SPECIALLY_HANDLED_NAMES,
    apply_env_overlay,
    replace_path,
)

#: The words `--set` reads as a switch that is on, and as one that is off.
_TRUE_WORDS = frozenset({"1", "true", "on", "yes"})
_FALSE_WORDS = frozenset({"0", "false", "off", "no"})

#: The fields the three variables that are handled apart reach. The timeout
#: has two variables; `--set` takes the one in milliseconds, as the field is.
_HANDLED_APART = {
    ("router", "search", "astar_timeout_ms"): "PHOTONIC_ROUTER_ASTAR_TIMEOUT_MS",
    (
        "router",
        "search",
        "long_straight_congestion_weight",
    ): "PHOTONIC_ROUTER_LONG_STRAIGHT_CONGESTION_WEIGHT",
}
assert set(_HANDLED_APART.values()) <= SPECIALLY_HANDLED_NAMES


def setting_paths(config: object | None = None, prefix: tuple[str, ...] = ()) -> list[str]:
    """The dotted path of every leaf setting of ``RoutingConfig``, in the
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


def _value_at(config: RoutingConfig, path: tuple[str, ...]) -> object:
    value: object = config
    for part in path:
        value = getattr(value, part)
    return value


def _is_switch(path: tuple[str, ...]) -> bool:
    """Whether the field at ``path`` is declared as a switch (``bool``, or
    ``bool | None`` where unset means the default of the stage)."""
    owner: object = RoutingConfig()
    for part in path[:-1]:
        owner = getattr(owner, part)
    assert dataclasses.is_dataclass(owner) and not isinstance(owner, type)
    declared = {field.name: field.type for field in dataclasses.fields(owner)}
    return declared[path[-1]] in {"bool", "bool | None"}


def differences_from_defaults(config: RoutingConfig) -> list[tuple[str, object]]:
    """Every setting whose value is not its default, as (path, value)."""
    defaults = RoutingConfig()
    return [
        (path, _value_at(config, tuple(path.split("."))))
        for path in setting_paths()
        if _value_at(config, tuple(path.split("."))) != _value_at(defaults, tuple(path.split(".")))
    ]


def _variable_of(path: tuple[str, ...]) -> str | None:
    """The variable whose parser reads a value for ``path``, if one does."""
    if path in _HANDLED_APART:
        return _HANDLED_APART[path]
    names = [entry.name for entry in ENV_OVERLAY if entry.path == path]
    return names[0] if len(names) == 1 else None


def _set_one(config: RoutingConfig, assignment: str) -> RoutingConfig:
    name, separator, raw = assignment.partition("=")
    name = name.strip()
    if not separator or not name:
        raise ValueError(f"--set takes <group>.<field>=<value>, not {assignment!r}")
    known = setting_paths()
    if name not in known:
        close = difflib.get_close_matches(name, known, n=3)
        hint = f"; did you mean {', '.join(close)}?" if close else ""
        raise ValueError(f"--set: no setting is named {name!r}{hint}")
    path = tuple(name.split("."))
    default = _value_at(RoutingConfig(), path)
    if _is_switch(path):
        word = raw.strip().lower()
        if word not in _TRUE_WORDS | _FALSE_WORDS:
            raise ValueError(f"--set {name}: a switch takes true or false, not {raw!r}")
        return replace_path(config, path, word in _TRUE_WORDS)
    variable = _variable_of(path)
    if variable is not None:
        # the rules of the overlay for this field: its parser and its bounds
        return apply_env_overlay(config, {variable: raw})
    if isinstance(default, int | float | str):
        try:
            return replace_path(config, path, type(default)(raw))
        except ValueError as error:
            raise ValueError(f"--set {name}: {raw!r} is not {type(default).__name__}") from error
    raise ValueError(f"--set {name}: this setting is set in Python only")


def build_config(
    stable_env: Mapping[str, str] | None = None,
    environ: Mapping[str, str] | None = None,
    assignments: Sequence[str] = (),
) -> RoutingConfig:
    """Defaults, then the benchmark's stable block, then the environment,
    then the assignments of ``--set``.

    ``stable_env`` holds ``PHOTONIC_ROUTER_*`` names exactly as a benchmark
    file's ``[config]`` table declares them (with the prefix). ``environ`` defaults to
    ``os.environ``; pass a mapping in tests. A name present in both is taken
    from ``environ``. Values are parsed by the overlay's per-variable rules,
    so an invalid value raises here instead of at first use.

    Each of ``assignments`` is ``<group>.<field>=<value>`` with a path of
    ``setting_paths``. A switch takes ``true`` or ``false``; any other field
    that a variable reaches is read by that variable's rules. Raises
    ``ValueError`` for a name that is no setting, for a value the field does
    not take, and for a field that only Python can set."""
    config: RoutingConfig = RoutingConfig()
    if stable_env:
        config = apply_env_overlay(config, stable_env)
    process_env = os.environ if environ is None else environ
    config = apply_env_overlay(config, process_env)
    for assignment in assignments:
        config = _set_one(config, assignment)
    return config
