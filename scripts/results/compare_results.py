"""Compare routed results (archives written by
scripts/results/reproduce_paper.sh) with the numbers main is held to,
cell by cell.

Usage: compare_results.py <results_root> <routed_results.json>
       [--benchmarks <name>,<name>,...]
       [--with-bounds [<crossing_bounds.json>]] [--archives-without-verdict]

<routed_results.json> is docs/routed_results.json: per benchmark and
variant the pinned crossing count and GDS length. `--benchmarks` names the
benchmarks that are compared (the short gate names three, which are nine of
the 27 cells); without it every pinned cell is compared. A cell that is
compared and has no run under <results_root> is `MISSING`, which is a
mismatch: a results root without runs never matches. A name the pins do not
hold is an error (exit code 2).

For every pinned cell (discover, guided, tiles) the latest
run under <results_root>/<benchmark>/<config> is read
(scripts/results/table.py) and compared on the reproducible quantities: the
verdict of the run (`ok` of its SUMMARY line, must be `yes`), crossing
count, GDS waveguide length (um, exact to 0.01), verifier errors (must be
0), and rc. An archive written before 2026-12-02 has no verdict; it is a
mismatch unless `--archives-without-verdict` says that such archives are
compared without it, and its status then says so. Routing-loop time is
printed as a ratio to the cell's `reference_routing_loop_s` only: it varies
with the machine and is not part of the comparison. Exit code 1 on any
mismatch.

`--with-bounds` adds two columns: the placement-derived lower bound on
crossings (band inversions, `scripts/results/crossing_lower_bound.py`, stored
in docs/paper_crossing_bounds.json) and the excess of the routed count
over it, "realised minus unavoidable". The bound is per benchmark, not per
variant, and is not part of the pass/fail comparison."""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from table import latest_runs, read

#: The variants, as `docs/routed_results.json` and the archive directories
#: (`scripts/results/reproduce_paper.sh`) name them.
VARIANTS = ("discover", "guided", "tiles")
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
    pins = json.loads(Path(sys.argv[2]).read_text())["cells"]
    options = sys.argv[3:]
    named: set[str] | None = None
    if "--benchmarks" in options:
        index = options.index("--benchmarks")
        value = options[index + 1] if index + 1 < len(options) else ""
        named = {name for name in value.split(",") if name}
        unknown = sorted(named - set(pins))
        if not named or unknown:
            print(
                "--benchmarks: "
                + (
                    f"not in the pinned results: {', '.join(unknown)}"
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
        "| benchmark | config | crossings pinned/run | GDS length um pinned/run | errors | t_loop ratio |"
        f"{bound_header} status |"
    )
    print("|---|---|---|---|---|---|" + ("---|---|" if bounds is not None else "") + "---|")
    bad = 0
    for ours_bench, cells in pins.items():
        if named is not None and ours_bench not in named:
            continue
        for config in VARIANTS:
            cell = cells.get(config)
            if cell is None:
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
            if m.get("crossing_count") != cell["crossing_count"]:
                problems.append("crossings")
            length = m.get("gds_length_um")
            if length is None or abs(float(length) - float(cell["gds_length_um"])) > LENGTH_TOL_UM:
                problems.append("length")
            t_ratio = (
                float(m["routing_loop_s"]) / float(cell["reference_routing_loop_s"])
                if m.get("routing_loop_s") and cell.get("reference_routing_loop_s")
                else None
            )
            status = "ok" if not problems else "MISMATCH " + ",".join(problems)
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
