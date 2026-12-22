"""Build the routing configuration for one run.

Precedence, lowest to highest: the dataclass defaults, the ``[config]``
table of the benchmark's file ``benchmarks/<name>.toml``, and the
assignments of the command line's ``--set`` (design note 0004). Both name a
setting by its path and are read by the rules of ``setting_values.py``. The
process environment is not read: a run is determined by the configuration
it prints. The other command-line flags are separate: ``run_arguments.py``
turns them into the ``FlowOptions`` of ``flow_options.py``.
"""

from __future__ import annotations

import difflib
from collections.abc import Mapping, Sequence

from photonic_router.config import RoutingConfig
from photonic_router.setting_values import read_value, replace_path, setting_paths


def _value_at(config: RoutingConfig, path: tuple[str, ...]) -> object:
    value: object = config
    for part in path:
        value = getattr(value, part)
    return value


def differences_from_defaults(config: RoutingConfig) -> list[tuple[str, object]]:
    """Every setting whose value is not its default, as (path, value)."""
    defaults = RoutingConfig()
    return [
        (path, _value_at(config, tuple(path.split("."))))
        for path in setting_paths()
        if _value_at(config, tuple(path.split("."))) != _value_at(defaults, tuple(path.split(".")))
    ]


def set_setting(config: RoutingConfig, name: str, raw: str) -> RoutingConfig:
    """``config`` with the setting at the path ``name`` read from ``raw``.

    Raises:
        ValueError: no setting has that path (the message names close
            ones), or the field does not take the value.
    """
    known = setting_paths()
    if name not in known:
        close = difflib.get_close_matches(name, known, n=3)
        hint = f"; did you mean {', '.join(close)}?" if close else ""
        raise ValueError(f"no setting is named {name!r}{hint}")
    return replace_path(config, tuple(name.split(".")), read_value(name, raw))


def _set_one(config: RoutingConfig, assignment: str) -> RoutingConfig:
    name, separator, raw = assignment.partition("=")
    name = name.strip()
    if not separator or not name:
        raise ValueError(f"--set takes <group>.<field>=<value>, not {assignment!r}")
    try:
        return set_setting(config, name, raw)
    except ValueError as error:
        raise ValueError(f"--set: {error}") from error


def build_config(
    benchmark_settings: Mapping[str, str] | None = None,
    assignments: Sequence[str] = (),
) -> RoutingConfig:
    """Defaults, then the benchmark's ``[config]`` table, then the
    assignments of ``--set``.

    ``benchmark_settings`` maps the path of a setting to its value as text,
    as ``run_arguments.load_benchmark_defaults`` returns it. Each of ``assignments``
    is ``<group>.<field>=<value>``. Raises ``ValueError`` for a name that is
    no setting and for a value the field does not take."""
    config: RoutingConfig = RoutingConfig()
    for name, raw in (benchmark_settings or {}).items():
        try:
            config = set_setting(config, name, raw)
        except ValueError as error:
            raise ValueError(f"[config]: {error}") from error
    for assignment in assignments:
        config = _set_one(config, assignment)
    return config
