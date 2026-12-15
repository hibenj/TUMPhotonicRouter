#!/usr/bin/env python3
"""Hold the run time of the cells of the paper gate to its pinned value.

    run_time.py <results_root> <routed_results.json> [--earlier 36.1,35.9] [--last]
    run_time.py <results_root> <routed_results.json> --pin "<reason>"

The pin is the block `run_time` of `docs/routed_results.json`: the
benchmarks, the machine it was measured on, the sum of `routing_loop_s` of
their cells, the part it may rise by, and the sum of `search_attempts`.

- The count of search attempts does not depend on the machine and is
  compared exactly on every machine.
- The time is judged on the pinned machine only (the model name of its
  processor); elsewhere it is printed. Work beside the run raises the time
  (16.5 % between five runs were seen with a full check beside them), so a
  sum above the limit is not an error at once: exit code 3 asks the caller
  to run the cells again, and the smallest sum counts. `--earlier` names the
  sums of the runs before, `--last` says that no further run follows.
- The largest peak memory of a cell is printed and not judged.

Exit code 0: in order or not judged; 1: not in order; 3: above the limit,
run again. `--pin` writes the block from the runs under the root.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from table import latest_runs, read

AGAIN = 3


def machine() -> str:
    """The model name of the processor, or "unknown"."""
    try:
        for line in Path("/proc/cpuinfo").read_text(encoding="utf-8").splitlines():
            if line.startswith("model name"):
                return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return "unknown"


def measured(root: Path, benchmarks: list[str]) -> dict:
    """Of the latest runs of `benchmarks` under `root`: the cells, the two sums, the peak."""
    cells = [read(run) for bench, _, run in latest_runs(root) if bench in benchmarks]
    times = [cell.get("routing_loop_s") for cell in cells]
    attempts = [cell.get("search_attempts") for cell in cells]
    peaks = [cell["peak_rss_kb"] for cell in cells if cell.get("peak_rss_kb")]
    complete = bool(cells) and None not in times and None not in attempts
    return {
        "cells": len(cells),
        "routing_loop_s": round(sum(times), 3) if complete else None,
        "search_attempts": sum(attempts) if complete else None,
        "peak_rss_mb": round(max(peaks) / 1024) if peaks else None,
    }


def judge(now: dict, pin: dict, on: str, earlier: list[float], last: bool) -> tuple[int, list[str]]:
    """The exit code and the lines to print for the sums `now` against `pin`."""
    peak = now["peak_rss_mb"]
    lines = [f"largest peak memory of a cell: {peak if peak is not None else '--'} MB (not judged)"]
    if now["routing_loop_s"] is None or now["cells"] != pin["cells"]:
        return 1, [*lines, f"run time: {now['cells']} of {pin['cells']} cells have a time"]
    if now["search_attempts"] != pin["search_attempts"]:
        lines.append(
            f"search attempts: {now['search_attempts']}, pinned {pin['search_attempts']}: MISMATCH"
        )
        return 1, lines
    lines.append(f"search attempts: {now['search_attempts']}, as pinned")
    limit = pin["routing_loop_s"] * (1 + pin["limit_part"])
    sums = [*earlier, now["routing_loop_s"]]
    told = (
        f"run time: {now['routing_loop_s']:.1f} s for {now['cells']} cells, "
        f"pinned {pin['routing_loop_s']:.1f} s, limit {limit:.1f} s"
    )
    if on != pin["machine"]:
        return 0, [*lines, f"{told}: not judged, the pin is of another machine ({pin['machine']})"]
    if min(sums) <= limit:
        return 0, [*lines, f"{told}: within the limit"]
    if not last:
        return AGAIN, [*lines, f"{told}: above the limit, the cells are run again"]
    lines.append(
        f"{told}: ABOVE THE LIMIT in every run "
        f"({', '.join(f'{value:.1f}' for value in sums)} s). Work beside the run raises "
        "the time; on a quiet machine this is a slower router."
    )
    return 1, lines


def main() -> int:
    root, pins_path, options = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3:]
    pins = json.loads(pins_path.read_text(encoding="utf-8"))
    pin = pins["run_time"]
    now = measured(root, pin["benchmarks"])
    if "--pin" in options:
        if now["routing_loop_s"] is None:
            print("no pin written: a cell has no time", file=sys.stderr)
            return 1
        pin.update(
            machine=machine(),
            cells=now["cells"],
            routing_loop_s=now["routing_loop_s"],
            search_attempts=now["search_attempts"],
            since=options[options.index("--pin") + 1],
        )
        pins_path.write_text(json.dumps(pins, indent=2) + "\n", encoding="utf-8")
        print(f"pinned: {now['routing_loop_s']} s, {now['search_attempts']} search attempts")
        return 0
    earlier = (
        [float(value) for value in options[options.index("--earlier") + 1].split(",")]
        if "--earlier" in options
        else []
    )
    code, lines = judge(now, pin, machine(), earlier, "--last" in options)
    print("\n".join(lines))
    print(f"sum_s={now['routing_loop_s']}")
    return code


if __name__ == "__main__":
    sys.exit(main())
