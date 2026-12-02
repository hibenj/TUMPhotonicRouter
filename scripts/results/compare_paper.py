"""Compare a reproduction of the paper table (archives written by
scripts/results/reproduce_paper.sh) with the paper's sources, cell by cell.

Usage: compare_paper.py <results_root> <EXPERIMENTS_TABLE_SOURCES.json>
       [--benchmarks <name>,<name>,...]
       [--with-bounds [<crossing_bounds.json>]] [--archives-without-verdict]

`--benchmarks` names the benchmarks that are compared, by the name they are
routed under (the short gate names three, which are nine of the 27 cells);
without it every cell the paper names is compared. A cell that is compared
and has no run under <results_root> is `MISSING`, which is a mismatch: a
results root without runs never matches. A name the paper sources do not
hold is an error (exit code 2).

For every cell of ours (baseline, contribution1, contribution2) that the
paper sources name, the latest run under <results_root>/<benchmark>/<config>
is read (scripts/results/table.py) and compared on the reproducible
quantities: the verdict of the run (`ok` of its SUMMARY line, must be `yes`),
crossing count, GDS waveguide length (um, exact to 0.01), verifier errors
(must be 0), and rc. An archive written before 2026-12-02 has no verdict;
it is a mismatch unless `--archives-without-verdict` says that such
archives are compared without it, and its status then says so. Routing-loop time is printed as a ratio only:
it varies with the machine and is not part of the comparison. Cells without
a reproduction run are listed as missing. Exit code 1 on any mismatch.

`--with-bounds` adds two columns: the placement-derived lower bound on
crossings (band inversions, `scripts/results/crossing_lower_bound.py`, stored
in docs/paper_crossing_bounds.json) and the excess of the reproduced count
over it, "realised minus unavoidable". The bound is per benchmark, not per
configuration, and is not part of the pass/fail comparison."""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from table import latest_runs, read

CONFIGS = {
    "baseline": "lidar-pure",
    "contribution1": "contribution1",
    "contribution2": "contribution2",
}
LENGTH_TOL_UM = 0.01


def load_bounds(options: list[str]) -> dict[str, dict] | None:
    """The crossing-bound table for `--with-bounds [path]`, or None without the flag."""
    if "--with-bounds" not in options:
        return None
    index = options.index("--with-bounds")
    path = (
        Path(options[index + 1])
        if index + 1 < len(options) and not options[index + 1].startswith("--")
        else Path(__file__).resolve().parents[2] / "docs" / "paper_crossing_bounds.json"
    )
    return json.loads(path.read_text(encoding="utf-8"))


def bound_columns(bounds: dict[str, dict] | None, benchmark: str, crossings: object) -> str:
    if bounds is None:
        return ""
    entry = bounds.get(benchmark)
    if entry is None or crossings in (None, "?"):
        return " -- | -- |"
    bound = int(entry["bound"])
    return f" {bound} | {int(crossings) - bound:+d} |"


def main() -> int:
    root = Path(sys.argv[1])
    sources = json.loads(Path(sys.argv[2]).read_text())["sources"]
    options = sys.argv[3:]
    named: set[str] | None = None
    if "--benchmarks" in options:
        index = options.index("--benchmarks")
        value = options[index + 1] if index + 1 < len(options) else ""
        named = {name for name in value.split(",") if name}
        known = {cells.get("ours_benchmark", bench) for bench, cells in sources.items()}
        unknown = sorted(named - known)
        if not named or unknown:
            print(
                "--benchmarks: "
                + (
                    f"not in the paper sources: {', '.join(unknown)}"
                    if unknown
                    else "no name given"
                ),
                file=sys.stderr,
            )
            return 2
    without_verdict = "--archives-without-verdict" in sys.argv[3:]
    bounds = load_bounds(sys.argv[3:])
    runs = {(b, c): run for b, c, run in latest_runs(root)}
    bound_header = " bound | excess |" if bounds is not None else ""
    print(
        "| benchmark | config | crossings paper/repro | GDS length um paper/repro | errors | t_loop ratio |"
        f"{bound_header} status |"
    )
    print("|---|---|---|---|---|---|" + ("---|---|" if bounds is not None else "") + "---|")
    bad = 0
    for bench, cells in sources.items():
        ours_bench = cells.get("ours_benchmark", bench)
        if named is not None and ours_bench not in named:
            continue
        for key, config in CONFIGS.items():
            cell = cells.get(key) or {}
            if cell.get("archive") is None:
                continue
            run = runs.get((ours_bench, config))
            if run is None:
                print(
                    f"| {ours_bench} | {config} | {cell.get('crossing_count')} / -- | {cell.get('gds_length_um')} / -- | -- | -- | MISSING |"
                )
                bad += 1
                continue
            m = read(run)
            if m.get("rc") == "?":  # run.txt has no rc line yet: still running or killed
                print(
                    f"| {ours_bench} | {config} | {cell.get('crossing_count')} / -- | {cell.get('gds_length_um')} / -- | -- | -- | RUNNING ({run.name}) |"
                )
                bad += 1
                continue
            # A cell with a `current` block is one whose engine default moved
            # on purpose after the paper (the JSON's `current_note` says why):
            # the expectation is the current result, the paper's numbers stay
            # in the table for reference and the status says `(current)`.
            expected = cell.get("current") or cell
            problems = []
            if m.get("rc") != "0":
                problems.append(f"rc={m.get('rc')}")
            if int(m.get("photonic_error_count", -1)) != 0:
                problems.append(f"errors={m.get('photonic_error_count')}")
            # The verdict of the run (decision 0006). An archive from before
            # the field has none: a mismatch, unless the caller says that
            # such archives are compared (`--archives-without-verdict`).
            verdict = m.get("ok")
            if verdict is None:
                if not without_verdict:
                    problems.append("no verdict")
            elif verdict != "yes":
                problems.append(f"ok={verdict}")
            if m.get("crossing_count") != expected.get("crossing_count"):
                problems.append("crossings")
            length = m.get("gds_length_um")
            if (
                length is None
                or abs(float(length) - float(expected["gds_length_um"])) > LENGTH_TOL_UM
            ):
                problems.append("length")
            t_ratio = (
                float(m["routing_loop_s"]) / float(cell["routing_loop_s"])
                if m.get("routing_loop_s") and cell.get("routing_loop_s")
                else None
            )
            status = "ok" if not problems else "MISMATCH " + ",".join(problems)
            if "current" in cell:
                status += " (current)"
            if verdict is None:
                status += " (no verdict field)"
            bad += bool(problems)
            t_text = f"{t_ratio:.2f}" if t_ratio is not None else "--"
            print(
                f"| {ours_bench} | {config} | {cell.get('crossing_count')} / {m.get('crossing_count')} | "
                f"{cell.get('gds_length_um')} / {length} | {m.get('photonic_error_count')} | "
                f"{t_text} |{bound_columns(bounds, ours_bench, m.get('crossing_count'))} {status} |"
            )
    print(f"\n{bad} cell(s) missing or mismatched" if bad else "\nall reproduced cells match")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
