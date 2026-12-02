"""The entries of `CHANGELOG.md` that are not in the file yet.

A change adds its entry as a file of its own under `changelog.d/`, named
`<slug>.<section>.md` with the section `added`, `changed`, `fixed` or
`removed`. Two pull requests that are open at the same time then do not
edit the same lines of `CHANGELOG.md` (four merge conflicts on 2026-12-02
were all of that kind).

    scripts/changelog.py --check     every file under changelog.d/ is a valid entry
    scripts/changelog.py --collect   move the entries into CHANGELOG.md and delete the files

`--collect` puts each entry at the top of its section of "Unreleased",
the files in the order of their names. It is a change of its own, made
while no other pull request is open.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
FRAGMENTS = REPO / "changelog.d"
CHANGELOG = REPO / "CHANGELOG.md"
#: section of a file name -> heading in CHANGELOG.md
SECTIONS = {"added": "Added", "changed": "Changed", "fixed": "Fixed", "removed": "Removed"}


def fragments(directory: Path = FRAGMENTS) -> list[Path]:
    """The entry files, sorted by name; `README.md` is not one."""
    return sorted(path for path in directory.glob("*.md") if path.name != "README.md")


def problems(directory: Path = FRAGMENTS) -> list[str]:
    """What is wrong with the entry files, one line each; empty when all are valid."""
    found: list[str] = []
    for path in fragments(directory):
        parts = path.name.split(".")
        if len(parts) != 3 or parts[1] not in SECTIONS:
            found.append(
                f"{path.name}: the name is <slug>.<section>.md with the section one of "
                + ", ".join(SECTIONS)
            )
            continue
        text = path.read_text(encoding="utf-8")
        if not text.startswith("- "):
            found.append(f"{path.name}: an entry starts with '- ', as in CHANGELOG.md")
        if not text.endswith("\n") or text.endswith("\n\n"):
            found.append(f"{path.name}: an entry ends with exactly one newline")
    return found


def collect(directory: Path = FRAGMENTS, changelog: Path = CHANGELOG) -> int:
    """Move every entry into its section of "Unreleased"; the number of entries moved.

    Raises:
        ValueError: an entry file is not valid, or a section is missing in the changelog.
    """
    wrong = problems(directory)
    if wrong:
        raise ValueError("; ".join(wrong))
    text = changelog.read_text(encoding="utf-8")
    start = text.index("## Unreleased")
    moved = 0
    for section, heading in SECTIONS.items():
        entries = [path for path in fragments(directory) if path.name.split(".")[1] == section]
        if not entries:
            continue
        marker = f"### {heading}\n\n"
        position = text.find(marker, start)
        if position < 0:
            raise ValueError(f'CHANGELOG.md has no "### {heading}" under "## Unreleased"')
        position += len(marker)
        body = "".join(path.read_text(encoding="utf-8") for path in entries)
        text = text[:position] + body + text[position:]
        moved += len(entries)
    changelog.write_text(text, encoding="utf-8")
    for path in fragments(directory):
        path.unlink()
    return moved


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--check", action="store_true")
    action.add_argument("--collect", action="store_true")
    args = parser.parse_args(argv)
    if args.collect:
        print(f"changelog: {collect()} entries moved into CHANGELOG.md")
        return 0
    wrong = problems()
    for line in wrong:
        print(f"changelog: {line}", file=sys.stderr)
    if not wrong:
        print(f"changelog: {len(fragments())} entries under changelog.d/, all valid")
    return 1 if wrong else 0


if __name__ == "__main__":
    raise SystemExit(main())
