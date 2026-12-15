"""The yardstick table: the columns that are shown and not judged (design notes 0010, 4.3, and 0011, 1.4)."""

from __future__ import annotations

import importlib.util
import math
import re
import subprocess
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import klayout.db as kdb
import pytest
from photonic_router.routing_layers import CENTERLINE_LAYER

REPO_ROOT = Path(__file__).resolve().parents[1]
RESULTS = REPO_ROOT / "scripts" / "results"


def _load(name: str) -> ModuleType:
    sys.path.insert(0, str(RESULTS))
    try:
        spec = importlib.util.spec_from_file_location(f"results_{name}", RESULTS / f"{name}.py")
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        sys.path.remove(str(RESULTS))
    return module


report = _load("plm_yardstick_report")
combs = _load("run_counting_combs")
sweep = _load("compact_fold_pitch_sweep")


def _half_circle(cx: float, cy: float, start_deg: float, end_deg: float) -> list[tuple]:
    return [
        (
            cx + 10.0 * math.cos(math.radians(start_deg + (end_deg - start_deg) * step / 64)),
            cy + 10.0 * math.sin(math.radians(start_deg + (end_deg - start_deg) * step / 64)),
        )
        for step in range(65)
    ]


def test_the_bends_of_a_line_are_its_absolute_turning_in_quarter_turns() -> None:
    straight = [(0.0, 0.0), (50.0, 0.0), (120.0, 0.0)]
    # east, a U-turn to the left, west, a U-turn to the right, east
    one = [(0.0, 0.0), *_half_circle(90.0, 10.0, -90, 90), (10.0, 20.0)]
    two = [*one, *_half_circle(10.0, 30.0, 270, 90)[1:], (100.0, 40.0)]

    assert report.quarter_turns(straight) == 0.0
    assert report.quarter_turns(one) == pytest.approx(2.0)
    assert report.quarter_turns(two) == pytest.approx(4.0)  # the sense of a turn does not count
    assert report.quarter_turns([(0.0, 0.0), (5.0, 0.0), (5.0, 0.0), (5.0, 5.0)]) == 1.0


def test_the_bends_of_a_net_are_read_from_its_pieces_joined_in_their_order(
    tmp_path: Path,
) -> None:
    layout = kdb.Layout()
    layout.dbu = 0.001
    top = layout.create_cell("top")
    layer = layout.layer(*CENTERLINE_LAYER)
    pieces = {  # the second piece of `a` is written first; the turn lies at the cut
        ("a", "1"): [(1000, 0), (1000, 1000), (2000, 1000)],
        ("a", "0"): [(0, 0), (1000, 0)],
        ("b", "0"): [(0, 5000), (9000, 5000)],
    }
    for (name, number), points in pieces.items():
        top.shapes(layer).insert(
            kdb.PathWithProperties(
                kdb.Path([kdb.Point(x, y) for x, y in points], 500), {0: name, 1: number}
            )
        )
    gds = tmp_path / "paths.gds"
    layout.write(str(gds))

    assert report.bends_per_net(gds) == {"a": 2, "b": 0}


def test_the_combs_are_counted_from_the_plans_on_the_records() -> None:
    """A comb of n U-turns has n + 1 legs; the box is (xmin, xmax, ymin, ymax)."""
    records = [
        SimpleNamespace(meander_auto_plan=None),
        SimpleNamespace(
            meander_auto_plan={
                "leg_point_indices": ((0, 1), (2, 3)),
                "selected_box": (0.0, 50.0, 10.0, 30.0),
            }
        ),
        SimpleNamespace(
            meander_auto_plan={
                "leg_point_indices": tuple((n, n + 1) for n in range(6)),
                "selected_box": (100.0, 110.0, 0.0, 40.0),
            }
        ),
    ]

    assert combs.comb_counts(records) == {
        "nets": 2,
        "u_turns": 6,
        "most_u_turns": 5,
        "box_area_um2": 1400.0,
    }
    assert combs.comb_counts([])["most_u_turns"] == 0


def test_the_line_of_the_combs_is_read_from_a_log_and_is_absent_without_one(
    tmp_path: Path,
) -> None:
    log = tmp_path / "run.log"
    log.write_text(
        "      - drawn combs: nets=25 u_turns=491 most_u_turns=117 box_area_um2=602728.393\n"
        "SUMMARY benchmark=x ok=yes nets=81\n"
    )

    assert report.comb_cells(log) == {
        "comb_nets": 25,
        "u_turns": 491,
        "most_u_turns": 117,
        "comb_box_area_um2": 602728.393,
    }
    log.write_text("SUMMARY benchmark=x ok=no nets=81\n")
    assert report.comb_cells(log) == {}
    assert report.comb_cells(tmp_path / "none.log") == {}


def test_the_reference_line_is_computed_for_the_seven_cases_after_elite() -> None:
    line = report.reference_line()

    assert list(line) == report.yardstick.ORDER[:7]
    assert round(line["elite_bba14"]["sum_arcs_um"], 1) == 19689.5
    assert line["elite_bba14"]["sum_sharp_um"] == 20020.0
    # ODL6 is matched with sharp corners and not with arcs: its nets differ by two bends
    assert line["elite_odl6"]["spread_sharp_um"] == 0.0
    assert round(line["elite_odl6"]["spread_arcs_um"], 2) == 4.29
    assert (line["elite_odl6"]["bends_least"], line["elite_odl6"]["bends_most"]) == (8, 10)


def test_the_sweep_names_the_smallest_pitch_that_matches_and_from_where_all_do() -> None:
    def run(matches: bool) -> dict:
        return {"rc": 0 if matches else 1, "ok": "yes" if matches else "no", "matches": matches}

    clean = sweep.result_of(
        {700.0: run(False), 750.0: run(False), 760.0: run(True), 800.0: run(True)}
    )
    holed = sweep.result_of({700.0: run(True), 750.0: run(False), 760.0: run(True)})
    none = sweep.result_of({700.0: run(False)})

    assert (clean["smallest_matching_pitch_um"], clean["matches_from_um"]) == (760.0, 760.0)
    assert (holed["smallest_matching_pitch_um"], holed["matches_from_um"]) == (700.0, 760.0)
    assert (none["smallest_matching_pitch_um"], none["matches_from_um"]) == (None, None)
    assert list(clean["runs"]) == ["700", "750", "760", "800"]


@pytest.mark.e2e
def test_a_run_through_the_counting_entry_is_the_run_with_one_more_line(tmp_path: Path) -> None:
    """`elite_bba8a` matches with a comb on six of its eight nets."""
    run = subprocess.run(
        [sys.executable, str(RESULTS / "run_counting_combs.py"), "elite_bba8a"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=False,
    )

    summary = [line for line in run.stdout.splitlines() if line.startswith("SUMMARY ")]
    counted = re.search(
        r"drawn combs: nets=(\d+) u_turns=(\d+) most_u_turns=(\d+) box_area_um2=([0-9.]+)",
        run.stdout,
    )
    assert run.returncode == 0, run.stderr[-2000:]
    assert " ok=yes nets=8 " in summary[-1]
    assert counted is not None
    nets, u_turns, most = (int(counted.group(index)) for index in (1, 2, 3))
    assert nets == 6
    assert nets <= u_turns and most <= u_turns < nets * (most + 1)
    assert float(counted.group(4)) > 0.0
    assert (tmp_path / "build" / "routed_elite_bba8a.gds").is_file()
