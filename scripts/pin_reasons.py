"""A commit that changes a pinned number says why.

`CONTRIBUTING.md` ("The two gates") asks that a change which moves a pinned
number re-pins it in the same commit, with the reason. This script holds
the commits of a branch to the visible half of that: every commit between
a base and `HEAD` that changes a pin file has a paragraph in its message
that starts with `Pin:` or `Pins:` (review of 2026-12-02, `D4-02`).

    scripts/pin_reasons.py --base origin/main

It cannot tell whether the reason is a good one; that is the review's.
Merge commits are not read: they change no number of their own.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]

#: A path that holds pinned numbers; a folder ends with "/".
PIN_FILES = (
    "tests/baselines/",
    "docs/routed_results.json",
    "docs/plm_baseline.json",
    "docs/plm_yardstick.json",
    "docs/paper_crossing_bounds.json",
    "docs/paper_table_sources.json",
    "docs/astar_quality_baseline.json",
)

REASON = re.compile(r"^Pins?:\s*\S", re.MULTILINE)


def is_pin_file(path: str) -> bool:
    """Whether `path` (relative to the repository) holds pinned numbers."""
    return any(path.startswith(pin) if pin.endswith("/") else path == pin for pin in PIN_FILES)


def gives_a_reason(message: str) -> bool:
    """Whether a commit message has a line that starts with `Pin:` or `Pins:` and goes on."""
    return REASON.search(message) is not None


def _git(repo: Path, *arguments: str) -> str:
    return subprocess.run(
        ["git", *arguments], cwd=repo, capture_output=True, text=True, check=True
    ).stdout


def commits_without_a_reason(base: str, repo: Path = REPO) -> list[str]:
    """One line per commit of `base..HEAD` that changes a pin file and does not say why."""
    found: list[str] = []
    for commit in _git(repo, "rev-list", "--no-merges", f"{base}..HEAD").split():
        changed = _git(
            repo, "diff-tree", "--no-commit-id", "--name-only", "-r", commit
        ).splitlines()
        pins = sorted(path for path in changed if is_pin_file(path))
        if not pins:
            continue
        message = _git(repo, "show", "-s", "--format=%B", commit)
        if not gives_a_reason(message):
            subject = message.splitlines()[0] if message.strip() else "(no message)"
            found.append(f"{commit[:9]} {subject}: changes {', '.join(pins)}")
    return found


def main(argv: Sequence[str] | None = None) -> int:
    """Run the check; 1 when a commit changes a pin file without a `Pin:` paragraph."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--base", required=True, help="the commit the branch is compared with")
    arguments = parser.parse_args(argv)
    found = commits_without_a_reason(arguments.base)
    if found:
        print("pin reasons: a commit changes a pin file and its message has no `Pin:` paragraph")
        for line in found:
            print(f"  {line}")
        return 1
    print("pin reasons: every commit that changes a pin file says why")
    return 0


if __name__ == "__main__":
    sys.exit(main())
