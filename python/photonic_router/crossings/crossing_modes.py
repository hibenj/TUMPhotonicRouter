"""Crossing-mode vocabulary shared by the flow, the router session and the verifiers.

Two crossing modes exist (owner rule, 2026-09-04; see
`.agent/execplans/2026-09-04-crossing-guided-search.md`): the baseline
``lidar-pure`` and contribution 1 ``lidar-guided`` (same router-discovered
crossing mechanics, plus the topology plan as soft search guidance).
Contribution 2 (pre-placed crossing structures) is a flow flag rather than a
crossing mode. Both modes share the router-discovered crossing mechanics, so
the only question a site may ask is :func:`is_guided_mode` (may it consult
the plan?); every other crossing decision is keyed on ``enable_crossings``.

The older ``window`` and ``collision`` modes were removed on 2026-09-24
(Milestone 8 of
`.agent/execplans/2026-09-22-modular-readable-router-restructure.md`); both
names are rejected by :func:`normalize_crossing_mode`, as is every alias.
"""

from __future__ import annotations

CROSSING_MODES: tuple[str, ...] = ("lidar-pure", "lidar-guided")

#: The names a caller gives (design note 0002): `discover`, crossings are
#: discovered during the search; `guided`, the crossing plan guides it. Each
#: maps to the value the code uses, which is still the older name; the older
#: names stay accepted as aliases.
CROSSING_MODE_NAMES: dict[str, str] = {"discover": "lidar-pure", "guided": "lidar-guided"}


def crossing_mode_from_name(name: str) -> str:
    """The crossing mode a caller named, by its name or by its older alias.

    Raises `ValueError` for any other text. `crossing_mode_alias_note` says
    whether the text was an alias.
    """
    text = name.strip().lower()
    if text in CROSSING_MODE_NAMES:
        return CROSSING_MODE_NAMES[text]
    if text in CROSSING_MODES:
        return text
    raise ValueError(
        "the crossing mode is one of "
        + ", ".join(repr(known) for known in CROSSING_MODE_NAMES)
        + f" (aliases: {', '.join(repr(old) for old in CROSSING_MODES)}), got {name!r}"
    )


def crossing_mode_alias_note(name: str) -> str | None:
    """One line that names the new value when `name` is an older alias, else None."""
    text = name.strip().lower()
    for new, old in CROSSING_MODE_NAMES.items():
        if text == old:
            return f"'--crossing-mode {old}' is an alias of '--crossing-mode {new}'"
    return None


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
    """Contribution 1: lidar mechanics plus the topology plan as guidance."""

    return str(crossing_mode).strip().lower() == "lidar-guided"
