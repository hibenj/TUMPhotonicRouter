"""A yardstick case for path-length matching after ELITE's case OPA16.

16 nets from the left edge to pins staggered on a diamond, an obstacle behind every target. The pins, the box, the obstacles and the one matching group
are read from `benchmarks/data/elite/OPA16/path.yml`, ELITE's file as it
is (BSD 3-Clause, `benchmarks/data/elite/LICENSE`); `benchmarks/elite.py`
says what is taken over from ELITE and what is not, and why a length of
this circuit is not comparable with a length ELITE reports (design note
0010, section 4; decision 0016).

Its state is pinned in `docs/plm_yardstick.json` and is no verdict on a
change: a case of the yardstick does not have to route (decision 0017),
and a change of its state is a re-pin with its reason.
"""

from __future__ import annotations

from gdsfactory.schematic import Schematic

from benchmarks.elite import build_schematic_after_elite, read_case

CASE = read_case("OPA16")

NODE_TYPES = CASE.node_types
INTERNAL_DELAYS_UM = CASE.internal_delays_um


def build_schematic() -> Schematic:
    """Build the unrouted circuit after ELITE's case OPA16."""
    return build_schematic_after_elite(CASE)
