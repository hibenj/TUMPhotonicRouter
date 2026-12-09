#!/usr/bin/env python3
"""Who sets each setting: the table of design note 0004, section 4.3.

For every setting that an environment variable reaches (`ENV_OVERLAY` and
the three names handled apart), the script counts the tracked files that
set it, by where they lie: the `[config]` tables of the benchmarks, the
scripts of today, the experiments (records of their day) and the tests.
From the counts it proposes a class: one of the three of the design note,
or `diagnostic` for the settings the note lists apart:

* `user`: a benchmark sets it, or the command line has a flag of its name;
* `expert`: a script or an experiment sets it;
* `diagnostic`: it lies in a group of diagnostics and changes no result;
* `constant?`: nothing but tests sets it. The question mark is meant: the
  class is a proposal, and a setting becomes a constant only by a decision.

Usage: scripts/settings_use.py            prints the table as Markdown
"""

from __future__ import annotations

import contextlib
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "python"))

from photonic_router.config import RoutingConfig
from photonic_router.env_overlay import ENV_OVERLAY, SPECIALLY_HANDLED_NAMES

PREFIX = "PHOTONIC_ROUTER_"

#: Where a file that sets a variable lies, in the order of the columns.
PLACES = {
    "benchmarks": ("benchmarks/",),
    "scripts": ("scripts/", ".github/", "docs/reproduction/"),
    "experiments": ("experiments/",),
    "tests": ("tests/",),
}

#: The groups whose settings only trace or dump.
DIAGNOSTIC_GROUPS = (("router", "diagnostics"), ("diagnostics",))

#: The settings the three names handled apart reach.
HANDLED_APART = {
    "PHOTONIC_ROUTER_ASTAR_TIMEOUT_MS": ("router", "search", "astar_timeout_ms"),
    "PHOTONIC_ROUTER_ASTAR_TIMEOUT_S": ("router", "search", "astar_timeout_ms"),
    "PHOTONIC_ROUTER_LONG_STRAIGHT_CONGESTION_WEIGHT": (
        "router",
        "search",
        "long_straight_congestion_weight",
    ),
}


# A name added to the overlay's set without its setting here fails at once.
assert set(HANDLED_APART) == SPECIALLY_HANDLED_NAMES


def _texts() -> dict[str, list[str]]:
    """The text of every tracked file, by the place it lies in."""
    tracked = subprocess.run(
        ["git", "ls-files"], cwd=REPO, capture_output=True, text=True, check=True
    ).stdout.splitlines()
    own = "scripts/settings_use.py"
    texts: dict[str, list[str]] = {place: [] for place in PLACES}
    for name in tracked:
        for place, folders in PLACES.items():
            if name.startswith(folders) and name != own:
                with contextlib.suppress(UnicodeDecodeError, OSError):
                    texts[place].append((REPO / name).read_text(encoding="utf-8"))
    return texts


def _files_that_name(variable: str, path: tuple[str, ...], texts: list[str], *, short: bool) -> int:
    """How many of `texts` set the setting: by its variable, by `--set`
    with its path, or, with `short`, as the key of a benchmark's `[config]`
    table, which drops the prefix."""
    names = [variable] + ([variable.removeprefix(PREFIX)] if short else [])
    by_variable = "|".join(rf"(?<![A-Z0-9_]){re.escape(name)}(?![A-Z0-9_])" for name in names)
    by_path = rf"--set[ =]{re.escape('.'.join(path))}="
    pattern = re.compile(f"{by_variable}|{by_path}")
    return sum(1 for text in texts if pattern.search(text))


def _default(path: tuple[str, ...]) -> object:
    value: object = RoutingConfig()
    for part in path:
        value = getattr(value, part)
    return value


def _proposed(path: tuple[str, ...], counts: dict[str, int], has_flag: bool) -> str:
    if any(path[: len(group)] == group for group in DIAGNOSTIC_GROUPS):
        return "diagnostic"
    if counts["benchmarks"] or has_flag:
        return "user"
    if counts["scripts"] or counts["experiments"]:
        return "expert"
    return "constant?"


def rows() -> list[tuple[str, str, str, dict[str, int], bool, str]]:
    """One row per variable: setting, default, variable, counts, flag, class."""
    texts = _texts()
    cli = (REPO / "python/photonic_router/cli.py").read_text(encoding="utf-8")
    entries = [(entry.name, entry.path) for entry in ENV_OVERLAY]
    entries += [(name, HANDLED_APART[name]) for name in sorted(SPECIALLY_HANDLED_NAMES)]
    table = []
    for variable, path in entries:
        counts = {
            place: _files_that_name(variable, path, texts[place], short=place == "benchmarks")
            for place in PLACES
        }
        has_flag = f'"--{path[-1].replace("_", "-")}"' in cli
        table.append(
            (
                ".".join(path),
                repr(_default(path)),
                variable.removeprefix(PREFIX),
                counts,
                has_flag,
                _proposed(path, counts, has_flag),
            )
        )
    return sorted(table, key=lambda row: (row[5], row[0]))


def main() -> int:
    table = rows()
    print("| Setting | Default | Variable | Flag | " + " | ".join(PLACES) + " | Proposed class |")
    print("| --- | --- | --- | --- | " + " | ".join("---" for _ in PLACES) + " | --- |")
    for setting, default, variable, counts, has_flag, proposed in table:
        cells = " | ".join(str(counts[place]) for place in PLACES)
        flag = "yes" if has_flag else ""
        print(f"| `{setting}` | `{default}` | `{variable}` | {flag} | {cells} | {proposed} |")
    print()
    for proposed, number in sorted(Counter(row[5] for row in table).items()):
        print(f"{proposed}: {number}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
