"""The older names of the three variants stay in the places that may hold them.

Design note 0002: the variants are `discover`, `guided` and `tiles`. The
terms of the paper ("contribution 1", "contribution 2") and the older crossing
modes (`lidar-pure`, `lidar-guided`) occur only where they are an alias, a
citation of the paper or a record of an earlier day.

"The baseline" as the name of the first variant cannot be searched for: the
word also names the pinned path-length numbers, the test counts and the
centerline a correction starts from. It was replaced by hand; the pattern
below finds it only as a value of `--configuration`.
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))

import logic_check  # noqa: E402

OLDER_NAMES = re.compile(
    r"lidar-pure|lidar-guided|contributions?[ _-]?[12]|crossing contributions"
    r"|two contributions|configuration[ \"',]+baseline|paper configurations",
    re.IGNORECASE,
)

#: A path that may hold an older name, with the reason. A directory ends with "/".
MAY_HOLD_AN_OLDER_NAME = {
    # the aliases, and the tests of the aliases
    "python/photonic_router/run_arguments.py": "the aliases of --configuration and their help",
    "python/photonic_router/crossings/crossing_modes.py": "the aliases of the crossing mode",
    "tests/e2e/test_flow_entry_points.py": "tests of the aliases",
    "tests/test_crossing_modes.py": "tests of the aliases",
    "tests/test_names_of_the_variants.py": "this test",
    # the paper: its citing place, its numbers and its tools
    "docs/reproduction/PAPER.md": "the one place that cites the paper",
    "docs/paper_table_sources.json": "the paper's numbers",
    "scripts/results/paper_table.py": "builds the paper's table from its archives",
    "scripts/results/lidar_12h.sh": "a run of the paper",
    "scripts/results/lidar_12h_adept64.sh": "a run of the paper",
    "scripts/results/lidar_12h_adept128.sh": "a run for the paper's table, made later",
    "scripts/lidar_bridge/": "the bridge to the reference router of the paper",
    "README.md": "one sentence that names the aliases",
    "docs/ARCHITECTURE.md": "one sentence that names the aliases",
    # records of an earlier day
    "CHANGELOG.md": "record",
    "changelog.d/": "record",
    "docs/history/": "record",
    "docs/adr/": "decision records",
    "docs/design/": "design notes, kept as written",
    "docs/reviews/": "reviews, kept as written",
    "docs/routed_results.json": "the history entry of the pins",
    "experiments/": "records of experiments, with the names of their archives",
    "tests/test_experiments_table.py": "reads a record of an experiment",
    "benchmarks/": "comments that cite a plan file by its name",
}


def _tracked_text_files() -> list[str]:
    listed = subprocess.run(
        ["git", "ls-files"], cwd=REPO, capture_output=True, text=True, check=True
    ).stdout.splitlines()
    return [name for name in listed if not name.endswith((".gds", ".png", ".so", ".yml"))]


def _allowed(name: str) -> bool:
    return any(
        name.startswith(place) if place.endswith("/") else name == place
        for place in MAY_HOLD_AN_OLDER_NAME
    )


def test_an_older_name_of_a_variant_occurs_only_where_it_may() -> None:
    found = []
    for name in _tracked_text_files():
        if _allowed(name):
            continue
        try:
            text = (REPO / name).read_text(encoding="utf-8")
        except (UnicodeDecodeError, FileNotFoundError):
            continue
        found.extend(
            f"{name}:{number}: {line.strip()[:80]}"
            for number, line in enumerate(text.splitlines(), start=1)
            if OLDER_NAMES.search(line)
        )

    assert found == []


def test_every_place_that_may_hold_an_older_name_exists() -> None:
    """An entry whose file is gone would let a new file of that name pass."""
    missing = [place for place in MAY_HOLD_AN_OLDER_NAME if not (REPO / place).exists()]

    assert missing == []


def test_the_two_documents_name_the_aliases_once() -> None:
    """`README.md` and `ARCHITECTURE.md` hold the older names in one passage each."""
    for name in ("README.md", "docs/ARCHITECTURE.md"):
        lines = (REPO / name).read_text(encoding="utf-8").splitlines()
        hits = [number for number, line in enumerate(lines) if OLDER_NAMES.search(line)]

        assert hits, name
        assert hits[-1] - hits[0] <= 3, name


def test_the_pinned_results_name_exactly_the_required_cells() -> None:
    cells = json.loads((REPO / "docs" / "routed_results.json").read_text(encoding="utf-8"))["cells"]
    pinned = {(benchmark, variant) for benchmark, variants in cells.items() for variant in variants}

    assert pinned == set(logic_check.PAPER_CELLS)


def test_the_table_of_the_readme_shows_the_pinned_results() -> None:
    """The table is written by hand; this holds it to the two files it cites."""
    cells = json.loads((REPO / "docs" / "routed_results.json").read_text(encoding="utf-8"))["cells"]
    bounds = json.loads((REPO / "docs" / "paper_crossing_bounds.json").read_text(encoding="utf-8"))
    expected = {}
    for benchmark, variants in cells.items():
        row = [str(bounds[benchmark]["bound"])]
        for variant in ("discover", "guided", "tiles"):
            cell = variants.get(variant)
            row += (
                [str(cell["crossing_count"]), f"{cell['gds_length_um']:.3f}"]
                if cell
                else ["-", "-"]
            )
        expected[benchmark] = row

    shown = {}
    for line in (REPO / "README.md").read_text(encoding="utf-8").splitlines():
        row = re.match(r"\| [^|]+ \| `(\w+)` \| (.+) \|$", line)
        if row and row.group(1) in cells:
            shown[row.group(1)] = row.group(2).split(" | ")

    assert shown == expected
