"""`routing_flow.py` with one more line in its output: the meander combs the run drew.

Usage: run_counting_combs.py <circuit> [flags of routing_flow.py ...]

The meander report of a run has one entry per requirement, each with the
plan of its first drawn net only, and an entry that repeats another
repeats its plan; so the U-turns of a run cannot be counted from the
report or from the GDS meta information (design note 0011, section 4.3:
788 over the entries of `heater_s_mod`, 491 drawn). The plan of each
drawn comb is on the record of its net (`RoutedNetRecord.meander_auto_plan`:
its legs, one more than its U-turns, and its box), which exists in memory
only. This entry point listens to the stage
`realized` of the run (`routing/stage_observer.py`, the seam of the logic
harness), reads those plans and prints

    drawn combs: nets=<n> u_turns=<sum> most_u_turns=<max> box_area_um2=<sum>

before the SUMMARY line: the nets that carry a comb, the U-turns of all
combs, the most in one comb, and the summed area of the boxes the combs
were placed in (`selected_box` of the plan, deeper than the comb by the
closing room). The run is otherwise the one `routing_flow.py` makes:
same flags, same files, same exit code. A run that draws nothing (no
matching, or a matching that failed) prints no such line.
`scripts/results/run_and_archive.sh` runs this file instead of
`routing_flow.py` when `ROUTING_ENTRY` names it.
"""

from __future__ import annotations

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from photonic_router.cli import run_as_program
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.stage_observer import observe_stages


def comb_counts(records: list) -> dict[str, float]:
    """The counts of the combs on `records` (routed net records after the matching)."""
    plans = [record.meander_auto_plan for record in records if record.meander_auto_plan]
    # a comb of n U-turns has n + 1 legs, and the plan of a record names its legs
    u_turns = [len(plan["leg_point_indices"]) - 1 for plan in plans]
    area = 0.0
    for plan in plans:
        xmin, xmax, ymin, ymax = (float(value) for value in plan["selected_box"])
        area += (xmax - xmin) * (ymax - ymin)
    return {
        "nets": len(plans),
        "u_turns": sum(u_turns),
        "most_u_turns": max(u_turns, default=0),
        "box_area_um2": area,
    }


def _print_the_combs(stage: str, _settings: SessionSettings | None, product: object) -> None:
    if stage != "realized" or getattr(product, "matched", None) is None:
        return
    counts = comb_counts(product.records)  # type: ignore[attr-defined]
    print(
        f"      - drawn combs: nets={counts['nets']} u_turns={counts['u_turns']} "
        f"most_u_turns={counts['most_u_turns']} box_area_um2={counts['box_area_um2']:.3f}"
    )


if __name__ == "__main__":
    with observe_stages(_print_the_combs):
        run_as_program()
