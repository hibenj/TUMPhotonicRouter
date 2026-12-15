"""The run time of the cells of the paper gate against its pin
(`scripts/results/run_time.py`): what is judged on which machine, when the
cells are run again, and what an archive gives."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
SCRIPT = REPO / "scripts" / "results" / "run_time.py"
PIN = {
    "benchmarks": ["a"],
    "machine": "this one",
    "cells": 2,
    "routing_loop_s": 10.0,
    "limit_part": 0.15,
    "search_attempts": 7,
}


def _script():
    spec = importlib.util.spec_from_file_location("run_time", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _now(seconds: float, attempts: int = 7, cells: int = 2) -> dict:
    return {
        "cells": cells,
        "routing_loop_s": seconds,
        "search_attempts": attempts,
        "peak_rss_mb": 1,
    }


def _judge(now: dict, on: str = "this one", earlier: tuple[float, ...] = (), last: bool = False):
    code, lines = _script().judge(now, PIN, on, list(earlier), last)
    return code, "\n".join(lines)


def test_a_sum_within_the_limit_is_in_order() -> None:
    assert _judge(_now(11.5))[0] == 0
    assert "limit 11.5 s: within the limit" in _judge(_now(11.5))[1]


def test_a_sum_above_the_limit_is_run_again_and_the_smallest_counts() -> None:
    assert _judge(_now(11.6))[0] == _script().AGAIN
    assert _judge(_now(11.6), earlier=(12.0, 11.4), last=True)[0] == 0


def test_the_last_run_above_the_limit_names_every_sum_and_the_limit() -> None:
    code, said = _judge(_now(11.6), earlier=(12.0, 13.0), last=True)

    assert code == 1
    assert "limit 11.5 s: ABOVE THE LIMIT in every run (12.0, 13.0, 11.6 s)" in said
    assert "Work beside the run raises the time" in said


def test_on_another_machine_the_time_is_printed_and_not_judged() -> None:
    code, said = _judge(_now(99.0), on="a server", last=True)

    assert code == 0 and "not judged, the pin is of another machine" in said


def test_the_search_attempts_are_compared_on_every_machine() -> None:
    code, said = _judge(_now(10.0, attempts=8), on="a server")

    assert code == 1 and "search attempts: 8, pinned 7: MISMATCH" in said


def test_a_cell_without_a_time_is_not_in_order() -> None:
    assert _judge(_now(10.0, cells=1))[0] == 1
    assert _judge({**_now(10.0), "routing_loop_s": None})[0] == 1


def test_the_sums_are_read_from_the_latest_runs_of_the_named_benchmarks(tmp_path: Path) -> None:
    for bench, config, seconds, peak in (
        ("a", "x", 1.5, 2048),
        ("a", "y", 2.0, 4096),
        ("b", "x", 9.0, 9),
    ):
        run = tmp_path / bench / config / "20260101-000000"
        run.mkdir(parents=True)
        (run / "run.txt").write_text(f"rc=0 wall=2s peak_rss_kb={peak} end=x\n")
        (run / "metrics.json").write_text(
            json.dumps({"routing_loop_s": seconds, "search_attempts": 3})
        )

    assert _script().measured(tmp_path, ["a"]) == {
        "cells": 2,
        "routing_loop_s": 3.5,
        "search_attempts": 6,
        "peak_rss_mb": 4,
    }


def test_the_pin_names_the_benchmarks_of_the_short_gate() -> None:
    pin = json.loads((REPO / "docs" / "routed_results.json").read_text())["run_time"]
    gate = (REPO / "scripts" / "results" / "gate_short.sh").read_text()

    assert f"--benchmarks {','.join(pin['benchmarks'])}" in gate
    assert pin["limit_part"] == 0.15 and pin["cells"] == 3 * len(pin["benchmarks"])
