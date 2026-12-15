"""The smallest column pitch at which `cascade_16_folded_compact` matches: one number, by a sweep.

Usage: compact_fold_pitch_sweep.py <results_root> [--from 700] [--to 800] [--step 10] [--jobs 4]

A quantity of the yardstick for path-length matching (design note 0011,
section 1.4; 760 um by the sweep of decision 0013). The pitch of the
compact fold has no switch, so each run is a process of its own that
sets `benchmarks.cascade.FOLDED_COMPACT_COLUMN_PITCH_UM` before the
benchmark module is imported and then runs the flow as `routing_flow.py
cascade_16_folded_compact` does, with the circuit's own flags, in a
temporary directory. No file of the tree is changed. A pitch matches when
its run ends with exit code 0 and `ok=yes` in the SUMMARY line.

Writes <results_root>/compact_fold_pitch_sweep.json: per pitch the exit
code and the verdict, `smallest_matching_pitch_um` (the smallest pitch
that matches) and `matches_from_um` (the smallest pitch from which every
swept pitch matches; the two differ when a pitch above a matching one
fails). `scripts/results/plm_yardstick_report.py` shows the number. It is
shown and not compared: nothing pins it.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
CIRCUIT = "cascade_16_folded_compact"
RESULT_NAME = "compact_fold_pitch_sweep.json"

_RUN = (
    "import sys\n"
    "from benchmarks import cascade\n"
    "cascade.FOLDED_COMPACT_COLUMN_PITCH_UM = float(sys.argv.pop(1))\n"
    "from photonic_router.cli import run_as_program\n"
    "run_as_program()\n"
)


def run_at(pitch_um: float) -> dict:
    """Route the circuit at `pitch_um` in a process and a directory of its own."""
    env = dict(os.environ, BROWSER=os.environ.get("BROWSER", "/bin/true"))
    env["PYTHONPATH"] = os.pathsep.join(
        [str(REPO_ROOT / "python"), str(REPO_ROOT), env.get("PYTHONPATH", "")]
    )
    with tempfile.TemporaryDirectory(prefix="pitch_sweep_") as directory:
        run = subprocess.run(
            [sys.executable, "-c", _RUN, f"{pitch_um:g}", CIRCUIT],
            cwd=directory,
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
    summaries = re.findall(r"^SUMMARY (.*)$", run.stdout, re.MULTILINE)
    fields = dict(part.split("=", 1) for part in summaries[-1].split()) if summaries else {}
    return {
        "rc": run.returncode,
        "ok": fields.get("ok"),
        "meander_inserted_um": fields.get("meander_inserted_um"),
        "matches": run.returncode == 0 and fields.get("ok") == "yes",
    }


def result_of(runs: dict[float, dict]) -> dict:
    """The two pitches of a sweep, from its runs by pitch."""
    pitches = sorted(runs)
    matching = [pitch for pitch in pitches if runs[pitch]["matches"]]
    from_um = None
    for pitch in reversed(pitches):
        if not runs[pitch]["matches"]:
            break
        from_um = pitch
    return {
        "circuit": CIRCUIT,
        "smallest_matching_pitch_um": matching[0] if matching else None,
        "matches_from_um": from_um,
        "runs": {f"{pitch:g}": runs[pitch] for pitch in pitches},
    }


def main(argv: list[str] | None = None) -> int:
    """Sweep the pitch, print one line per run and write the result."""
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("results_root", type=Path)
    parser.add_argument("--from", dest="first", type=float, default=700.0)
    parser.add_argument("--to", dest="last", type=float, default=800.0)
    parser.add_argument("--step", type=float, default=10.0)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args(argv)
    count = round((args.last - args.first) / args.step) + 1
    pitches = [args.first + index * args.step for index in range(count)]
    with ThreadPoolExecutor(args.jobs) as pool:
        runs = dict(zip(pitches, pool.map(run_at, pitches), strict=True))
    for pitch in pitches:
        run = runs[pitch]
        print(
            f"{pitch:g} um: rc={run['rc']} ok={run['ok']} meander_inserted_um={run['meander_inserted_um']}"
        )
    result = result_of(runs)
    args.results_root.mkdir(parents=True, exist_ok=True)
    (args.results_root / RESULT_NAME).write_text(json.dumps(result, indent=2) + "\n")
    print(
        f"smallest matching pitch: {result['smallest_matching_pitch_um']} um; "
        f"every swept pitch matches from: {result['matches_from_um']} um"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
