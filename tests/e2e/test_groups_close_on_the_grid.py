"""The matching closes on the grid of the file (decision 0018), end to end.

Two matching circuits are routed until the meanders are planned and the
groups closed. The lengths are computed here from the points of the
records, on the grid of the layout, and the arrivals from those lengths
along the graph of the analysis: nothing the matching booked is read
except the length of each record, which is held against its points.
`cascade_8_compact` closes without a move, `heater_s_mod` needs some
(5 nets on 2026-12-14).
"""

from __future__ import annotations

import contextlib
import io
import re

import pytest
from photonic_router import cli
from photonic_router.plm.grid_closing import MAX_WALKS
from photonic_router.records.file_grid import grid_length_um, grid_point
from photonic_router.routing.stage_observer import StopAfterStage, observe_stages

pytestmark = [pytest.mark.integration, pytest.mark.e2e]

#: two database units of 1 nm, and the float noise of a spread of exactly two
TOLERANCE_UM = 2.0e-3 + 1.0e-6


@pytest.fixture(scope="module", params=["cascade_8_compact", "heater_s_mod"])
def run(request):
    seen = {}

    def observer(stage: str, _settings: object, product: object) -> None:
        seen[stage] = product
        if stage == "realized":
            raise StopAfterStage

    log = io.StringIO()
    with (
        pytest.raises(StopAfterStage),
        observe_stages(observer),
        contextlib.redirect_stdout(log),
    ):
        cli.main([request.param])
    closing = re.search(
        r"grid closing: walks=(\d+) nets_moved=(\d+) largest_tip_move_dbu=(\d+)", log.getvalue()
    )
    assert closing is not None, "the run reports its closing pass"
    walks, nets_moved, largest_move = (int(value) for value in closing.groups())
    return {
        "name": request.param,
        "matched": seen["matched"],
        "dbu_um": float(seen["realized"].routed_layout.kcl.dbu),
        "walks": walks,
        "nets_moved": nets_moved,
        "largest_move": largest_move,
    }


def _arrivals_um(matched, length_um: dict[str, float]) -> tuple[dict, dict]:
    """Per node the arrival over each incoming net, and per node its latest arrival."""
    timings = matched.analysis.node_timings
    over: dict[str, dict[str, float]] = {}
    entrance: dict[str, float] = {}
    for name in matched.analysis.topological_order:
        timing = timings[name]
        over[name] = {
            edge.edge_key.net_name: entrance[edge.source_instance]
            + timings[edge.source_instance].internal_delay_um
            + length_um[edge.edge_key.net_name]
            for edge in timing.incoming_edges
        }
        entrance[name] = max(over[name].values(), default=0.0)
    return over, entrance


def test_every_record_books_the_length_of_its_points_on_the_grid(run) -> None:
    dbu_um = run["dbu_um"]
    assert dbu_um == 0.001
    for record in run["matched"].records:
        assert record.total_length_um == grid_length_um(record.corrected_centerline_um, dbu_um)


def test_every_group_and_the_outputs_are_within_two_units_on_the_grid(run) -> None:
    matched, dbu_um = run["matched"], run["dbu_um"]
    length_um = {
        record.net_name: grid_length_um(record.corrected_centerline_um, dbu_um)
        for record in matched.records
    }
    over, entrance = _arrivals_um(matched, length_um)

    groups = {name: nets for name, nets in over.items() if len(nets) > 1}
    assert len(groups) == 26
    for name, nets in groups.items():
        spread_um = max(nets.values()) - min(nets.values())
        assert spread_um <= TOLERANCE_UM, f"group {name}: {spread_um * 1e3:.4f} nm"
    assert matched.output_scope == "all"
    outputs = [
        entrance[name]
        for name, timing in matched.analysis.node_timings.items()
        if timing.node_type.value == "output"
    ]
    assert len(outputs) == 8
    assert max(outputs) - min(outputs) <= TOLERANCE_UM


def test_the_closing_settles_and_the_legs_of_a_moved_comb_are_still_named(run) -> None:
    assert 1 <= run["walks"] < MAX_WALKS
    if run["name"] == "heater_s_mod":
        assert run["nets_moved"] > 0 and run["largest_move"] >= 1
        assert run["walks"] >= 2
    dbu_um = run["dbu_um"]
    with_meander = [r for r in run["matched"].records if r.meander_auto_plan is not None]
    assert len(with_meander) == 25
    for record in with_meander:
        plan, line = record.meander_auto_plan, record.corrected_centerline_um
        least_units = plan["min_straight_um"] / dbu_um
        legs = plan["leg_point_indices"]
        assert len(legs) >= 2 and len(legs) % 2 == 0
        for first, second in legs:
            start, end = grid_point(line[first], dbu_um), grid_point(line[second], dbu_um)
            # a straight across the run, on the grid, at least the least straight long
            assert (start[0] == end[0]) != (start[1] == end[1])
            assert abs(end[0] - start[0]) + abs(end[1] - start[1]) >= least_units
