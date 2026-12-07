"""Crossing-mode vocabulary shared by the flow, the router session and the verifiers.

Two crossing modes exist (owner rule, 2026-09-04): ``discover``, in which
the search discovers the crossings, and ``guided``, the same mechanics plus
the topology plan as soft search guidance. Placing crossing tiles first is a
flow flag and not a crossing mode. Both modes share the router-discovered
crossing mechanics, so the only question a site may ask is
:func:`is_guided_mode` (may it consult the plan?); every other crossing
decision is keyed on ``enable_crossings``.

The modes were named ``lidar-pure`` and ``lidar-guided`` until design note
0002; a caller may still give those names (:func:`crossing_mode_from_name`),
the code itself uses the new ones only.
"""

from __future__ import annotations

CROSSING_MODES: tuple[str, ...] = ("discover", "guided")

#: The older names of the modes, which a caller may still give.
CROSSING_MODE_ALIASES: dict[str, str] = {"lidar-pure": "discover", "lidar-guided": "guided"}


def crossing_mode_from_name(name: str) -> str:
    """The crossing mode a caller named, by its name or by its older alias.

    Raises `ValueError` for any other text. `crossing_mode_alias_note` says
    whether the text was an alias.
    """
    text = name.strip().lower()
    if text in CROSSING_MODES:
        return text
    if text in CROSSING_MODE_ALIASES:
        return CROSSING_MODE_ALIASES[text]
    raise ValueError(
        "the crossing mode is one of "
        + ", ".join(repr(known) for known in CROSSING_MODES)
        + f" (aliases: {', '.join(repr(old) for old in CROSSING_MODE_ALIASES)}), got {name!r}"
    )


def crossing_mode_alias_note(name: str) -> str | None:
    """One line that names the new value when `name` is an older alias, else None."""
    old = name.strip().lower()
    new = CROSSING_MODE_ALIASES.get(old)
    if new is None:
        return None
    return f"'--crossing-mode {old}' is an alias of '--crossing-mode {new}'"


def normalize_crossing_mode(crossing_mode: object) -> str:
    """Lower-case and strip; raises on unknown modes."""

    mode = str(crossing_mode).strip().lower()
    if mode not in CROSSING_MODES:
        raise ValueError(
            "crossing_mode must be one of "
            + ", ".join(repr(name) for name in CROSSING_MODES)
            + f", got {crossing_mode!r}"
        )
    return mode


def is_guided_mode(crossing_mode: object) -> bool:
    """The guided mode: the discovering mechanics plus the topology plan as guidance."""

    return str(crossing_mode).strip().lower() == "guided"
