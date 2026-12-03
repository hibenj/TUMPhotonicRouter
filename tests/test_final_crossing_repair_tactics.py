"""The tactic of the final crossing repair for each reason the kernel can give.

The repair (`routing/verify_repair.py`, decision 0003) reads the illegal
crossings the verification reports. Their reasons are those of the kernel's
`CrossingVerdict::reason`; these tests hold that each has a tactic and what
the tactic is.
"""

from __future__ import annotations

import re
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
from photonic_router.routing import verify_repair

REPO = Path(__file__).resolve().parents[1]
HALF_SIZE_CELLS = 5


def _kernel_reasons() -> set[str]:
    """The strings `CrossingVerdict::reason` returns, read from the kernel's source."""
    source = (REPO / "crates/router-core/src/engine/crossing_geometry.rs").read_text("utf-8")
    body = source.split("pub fn reason(&self) -> &'static str {", 1)[1].split("\n    }\n", 1)[0]
    return set(re.findall(r'=> "([a-z_]+)"', body))


def _state() -> Any:
    return SimpleNamespace(
        run=SimpleNamespace(route_jobs_by_id={1: object(), 2: object()}, route_order=[1, 2]),
        obstacles=SimpleNamespace(
            resolved_crossing_half_size_cells=HALF_SIZE_CELLS,
            grid=SimpleNamespace(width=100, height=100),
        ),
    )


def _crossing(reason: str) -> dict[str, object]:
    return {"net_id_a": 1, "net_id_b": 2, "reason": reason, "grid_cell": (50, 50)}


def test_every_reason_of_the_kernel_has_a_repair_reason() -> None:
    reasons = _kernel_reasons()

    assert {"not_perpendicular", "footprint_blocked", "missing_event"} <= reasons
    assert reasons - {"legal", "not_perpendicular"} == set(
        verify_repair._UNIFIED_REASON_TO_REPAIR_REASON
    )


@pytest.mark.parametrize("reason", sorted(_kernel_reasons() - {"legal"}))
def test_the_nets_and_the_keep_out_of_a_reason(reason: str) -> None:
    state = _state()
    crossing = _crossing(reason)
    one_net = reason.startswith("margin_short")
    full_square = reason in {
        "not_perpendicular",
        "footprint_blocked",
        "too_close_same_route",
        "too_close_registered",
    }

    nets = verify_repair._final_crossing_repair_net_ids(state, [crossing])
    keep_out = verify_repair._final_crossing_repair_keepout_cells(state, [crossing])

    assert sorted(nets) == ([2] if one_net else [1, 2])
    radius = HALF_SIZE_CELLS + 1 if full_square else 4
    assert len(keep_out) == (2 * radius + 1) ** 2
    assert (50 - radius, 50 + radius) in keep_out


def test_a_reason_the_kernel_does_not_give_is_repaired_like_a_missing_event() -> None:
    """`crossing_footprint_invalid` is written for a verdict without a reason."""
    state = _state()
    crossing = _crossing("crossing_footprint_invalid")

    assert sorted(verify_repair._final_crossing_repair_net_ids(state, [crossing])) == [1, 2]
    assert len(verify_repair._final_crossing_repair_keepout_cells(state, [crossing])) == 81
