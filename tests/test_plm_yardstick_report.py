"""The yardstick table: the columns that are shown and not judged (design notes 0010, 4.3, and 0011, 1.4)."""

from __future__ import annotations

import importlib.util
import json
import math
import re
import subprocess
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import klayout.db as kdb
import pytest
from photonic_router.routing_layers import CENTERLINE_LAYER

from tests.fixtures.yardstick_runs import archive_a_run, summary_line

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


def _edge(net: str) -> dict:
    return {
        "net_name": net,
        "source": {"instance": "a", "port": "o1"},
        "target": {"instance": "b", "port": "o1"},
    }


def _strip(side: str, free_um: float, holders: list[str], comb_um: float | None = None) -> dict:
    comb = None if comb_um is None else {"extra_um": comb_um, "amplitude_um": 30.0, "u_turns": 3}
    return {
        "run_start_um": [0.0, 0.0],
        "run_end_um": [120.0, 0.0],
        "run_length_um": 120.0,
        "side": side,
        "free_depth_um": free_um,
        "free_depth_holders": holders,
        "comb": comb,
        "comb_holders": [] if comb is None else holders,
        "comb_without_height_limit": comb,
    }


def _failure(net: str, need_um: float, status: str = "no_candidate") -> dict:
    return {"edge": _edge(net), "requested_extra_length_um": need_um, "meander_status": status}


#: the report of a failed matching with the keys `flow_plm.report_failed_path_length_matching`
#: writes, of which the table reads: a net with a comb, one without, one the room report
#: does not hold, and a group that differs only in its realized arrivals
_FAILED_MATCHING = {
    "benchmark": "made_up",
    "error": "Path-length matching failed: ...",
    "path_length_analysis": {
        "path_length_acceptance": {
            "failed_groups": [
                {
                    "node_name": "gate_7",
                    "failures": [_failure("short", 150.0), _failure("tight", 60.0)],
                },
                {
                    "node_name": "output_arrivals",
                    "failures": [_failure("unread", 20.0, "below_minimum_bump")],
                },
            ],
            "realized_failed_groups": [
                {"node_name": "gate_7", "realized_arrival_spread_um": 150.0},
                {"node_name": "gate_9", "realized_arrival_spread_um": 0.25},
            ],
        }
    },
    "meander_insertion_report": {
        "room": {
            "narrowest_comb_um": 50.0,
            "shallowest_comb_depth_um": 21.032,
            "smallest_comb_extra_um": 24.83,
            "max_meander_height_um": 80.0,
            "nets": [
                {
                    "edge": _edge("short"),
                    "longest_straight_um": 120.0,
                    "one_comb_extra_um": 142.5,
                    "one_comb_extra_without_height_limit_um": 212.75,
                    "strips": [
                        _strip("right", 55.0, ["tight"], 92.5),
                        _strip("left", 115.0, ["height limit"], 142.5),
                        _strip("left", 12.0, ["fixed obstacle"]),
                    ],
                },
                {
                    "edge": _edge("tight"),
                    "longest_straight_um": 120.0,
                    "one_comb_extra_um": 0.0,
                    "one_comb_extra_without_height_limit_um": 0.0,
                    "strips": [
                        _strip("left", 17.5, ["short"]),
                        _strip("right", 16.5, ["other", "fixed obstacle"]),
                    ],
                },
                {
                    "edge": _edge("upstream"),
                    "longest_straight_um": 500.0,
                    "one_comb_extra_um": 1900.0,
                    "one_comb_extra_without_height_limit_um": 1900.0,
                    "strips": [],
                },
            ],
        }
    },
    "candidate_requests": [
        {
            "edge": _edge("short"),
            "candidates": [
                {"edges": [_edge("short")], "requested_total_um": [150.0], "reason": "direct_edge"},
                {
                    "edges": [_edge("upstream"), _edge("absent")],
                    "requested_total_um": [150.0, 175.5],
                    "reason": "upstream",
                },
                {"edges": [_edge("short")], "requested_total_um": [150.0], "reason": "split"},
            ],
        }
    ],
}


def test_the_reasons_are_read_from_the_report_of_a_failed_matching(tmp_path: Path) -> None:
    (tmp_path / "made_up_failed_matching.json").write_text(json.dumps(_FAILED_MATCHING))

    why = report.failed_matching_cells(tmp_path)

    assert why["comb"] == {
        "smallest_comb_extra_um": 24.83,
        "narrowest_comb_um": 50.0,
        "shallowest_comb_depth_um": 21.032,
        "max_meander_height_um": 80.0,
    }
    short, tight, unread, realized = why["nets"]
    assert (short["group"], short["net"], short["need_um"], short["status"]) == (
        "gate_7",
        "short",
        150.0,
        "no_candidate",
    )
    assert (short["one_comb_um"], short["one_comb_without_limit_um"]) == (142.5, 212.75)
    # the strip with the longest comb first, two strips shown, the third counted
    assert short["room"] == (
        "left of the straight of 120.00 um: one comb of 142.50 um (3 U-turns of 30.00 um), "
        "bounded by height limit; right of the straight of 120.00 um: one comb of 92.50 um "
        "(3 U-turns of 30.00 um), bounded by tight; 1 more strip(s)"
    )
    # the ways on the net itself are no other way; a net without room has an empty number
    assert short["other_ways"] == [
        "upstream (asked 150.00, one comb 1900.00) and absent (asked 175.50, one comb --)"
    ]
    assert tight["room"] == (
        "left of the straight of 120.00 um: no comb, 17.50 um deep is free, held by short; "
        "right of the straight of 120.00 um: no comb, 16.50 um deep is free, held by other, "
        "fixed obstacle"
    )
    assert (tight["one_comb_um"], tight["other_ways"]) == (0.0, [])
    assert (unread["group"], unread["status"], unread["one_comb_um"]) == (
        "output_arrivals",
        "below_minimum_bump",
        None,
    )
    assert unread["room"] == "the room report has no entry for the net"
    # a group that failed on a net has no row of its own; one that only differs has
    assert realized == {"group": "gate_9", "net": None, "realized_spread_um": 0.25}
    assert report.failed_matching_cells(tmp_path / "nowhere") == {}


def test_the_last_line_of_a_log_is_shown_as_it_is_and_shortened(tmp_path: Path) -> None:
    log = tmp_path / "run.log"
    log.write_text("Traceback (most recent call last):\n  ...\nValueError: a | b\n\n  \n")

    assert report.last_line(log) == "ValueError: a | b"
    log.write_text("x" * 1000)
    assert report.last_line(log) == "x" * report.LAST_LINE_CHARS + " ..."
    log.write_text("\n")
    assert report.last_line(log) is None
    assert report.last_line(tmp_path / "none.log") is None


def _why_of(out: str) -> str:
    return out.split("Why a case is not matched")[1].split("Beside ELITE")[0]


def test_the_report_gives_the_reasons_by_the_state_it_reads_not_by_the_name_of_a_case(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Made-up runs of the nine cases, the three states dealt in turn; the pin is not read."""
    states = report.yardstick.STATES
    made = {case: states[index % 3] for index, case in enumerate(report.yardstick.ORDER)}
    for case, state in made.items():
        if state == "matched":
            archive_a_run(tmp_path, case, "20261215-060000", 0, summary_line("yes", 0, 0))
        elif state == "routed and not matched":
            run = archive_a_run(tmp_path, case, "20261215-060000", 1, summary_line("no", 3, 1))
            (run / f"{case}_failed_matching.json").write_text(json.dumps(_FAILED_MATCHING))
        else:
            archive_a_run(
                tmp_path,
                case,
                "20261215-060000",
                1,
                f"RuntimeError: no way for {case} | at all\n" + summary_line("no") + "the end\n",
            )

    assert report.main([str(tmp_path)]) == 0

    out = capsys.readouterr().out
    why = _why_of(out)
    for case, state in made.items():
        assert f"| {case} | {state} |" in out
        assert (
            f"| {case} | gate_7 | short | 150.00 | no_candidate | 142.50 | 212.75 |" in why
        ) == (state == "routed and not matched")
        assert (f"| {case} | 4 | the end |" in why) == (state == "not routed")
        if state == "matched":
            assert f"| {case} |" not in why
    assert "The smallest comb adds 24.83 um, replaces 50.00 um of straight" in why
    assert "| gate_9 | no net over the tolerance; realized arrivals differ by 0.250000 um |" in why


def test_the_report_says_what_it_does_not_find(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # every case matched: no row, and the two sentences
    archive_a_run(tmp_path / "a", "case_a", "20261215-060000", 0, summary_line("yes", 0, 0))
    assert report.main([str(tmp_path / "a")]) == 0
    why = _why_of(capsys.readouterr().out)
    assert "No case of this root is routed and not matched." in why
    assert "No case of this root is not routed." in why
    assert "| case_a |" not in why

    # a failed matching whose report is not in the archive, a run without a state,
    # and a last line that would break the table
    archive_a_run(tmp_path / "b", "case_b", "20261215-060000", 1, summary_line("no", 3, 1))
    archive_a_run(tmp_path / "b", "case_c", "20261215-060000", None, None)
    archive_a_run(
        tmp_path / "b", "case_d", "20261215-060000", 1, summary_line("no") + "Error: a | b\n"
    )
    assert report.main([str(tmp_path / "b")]) == 0
    why = _why_of(capsys.readouterr().out)
    assert "| case_b | -- | no report of the matching in the archive |" in why
    assert "| case_d | 4 | Error: a \\| b |" in why
    assert "Without a state in this root (no row above): case_c." in why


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
