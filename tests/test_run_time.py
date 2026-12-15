"""The run time of the cells of the paper gate against its pin
(`scripts/results/run_time.py`): what is judged on which machine, when the
cells are run again, and what an archive gives."""

from __future__ import annotations

import importlib.util
import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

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


_RUNNER = """#!/bin/bash
# stands for reproduce_paper.sh: nine archives with the pinned results and the next time
n=$(cat "$COUNT" 2>/dev/null || echo 0); echo $((n + 1)) > "$COUNT"
seconds=$(echo "$TIMES" | cut -d, -f$((n + 1)))
for b in benes_4x4_flat benes_8x8_flat multiportmmi_8x8; do for c in discover guided tiles; do
  out="$RESULTS_ROOT/$b/$c/20260101-000000"; mkdir -p "$out"
  echo "rc=0 wall=1s" > "$out/run.txt"
  "$PY" - "$PINS" "$b" "$c" "$seconds" > "$out/metrics.json" <<'P'
import json, sys
cell = json.load(open(sys.argv[1]))["cells"][sys.argv[2]][sys.argv[3]]
print(json.dumps({"ok": "yes", "photonic_error_count": 0, "search_attempts": 1,
                  "crossing_count": cell["crossing_count"], "gds_length_um": cell["gds_length_um"],
                  "routing_loop_s": float(sys.argv[4])}))
P
done; done
"""


@pytest.mark.e2e
@pytest.mark.parametrize(
    ("seconds_per_cell", "code", "runs"),
    [("1", 0, 1), ("2,1", 0, 2), ("2,2,2", 1, 3)],
    ids=["within", "second run within", "three runs above"],
)
def test_the_gate_runs_the_cells_again_and_ends_with_the_verdict(
    seconds_per_cell: str, code: int, runs: int, tmp_path: Path
) -> None:
    """The loop of `gate_short.sh` with a runner that writes archives of a given time."""
    results = tmp_path / "scripts" / "results"
    results.mkdir(parents=True)
    for name in ("gate_short.sh", "compare_results.py", "run_time.py", "table.py"):
        shutil.copy(REPO / "scripts" / "results" / name, results / name)
    (results / "reproduce_paper.sh").write_text(_RUNNER)
    (results / "reproduce_paper.sh").chmod(0o755)
    (tmp_path / ".venv" / "bin").mkdir(parents=True)
    (tmp_path / ".venv" / "bin" / "python").symlink_to(sys.executable)
    pins = json.loads((REPO / "docs" / "routed_results.json").read_text())
    pins["run_time"].update(machine=_script().machine(), routing_loop_s=9.0, search_attempts=9)
    (tmp_path / "docs").mkdir()
    (tmp_path / "docs" / "routed_results.json").write_text(json.dumps(pins))

    ended = subprocess.run(
        [str(results / "gate_short.sh")],
        env={
            "PATH": "/usr/bin:/bin",
            "TMPDIR": str(tmp_path),
            "COUNT": str(tmp_path / "count"),
            "TIMES": seconds_per_cell,
            "PY": sys.executable,
            "PINS": str(tmp_path / "docs" / "routed_results.json"),
        },
        capture_output=True,
        text=True,
        check=False,
    )

    assert ended.returncode == code, ended.stdout + ended.stderr
    assert (tmp_path / "count").read_text().strip() == str(runs)
    assert ("ABOVE THE LIMIT in every run (18.0, 18.0, 18.0 s)" in ended.stdout) is (code == 1)
