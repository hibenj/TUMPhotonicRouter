"""The path-length bookkeeping against the routed GDS (2026-10-05, owner's question).

The meander report books a meander on its requiring edge but may draw it
on a delay-insertion candidate upstream;
``realized_extra_length_um_by_edge`` is the bookkeeping by physical edge.
This test pins that the GDS agrees with that bookkeeping net by net, and
that the realized arrivals balance every gate and every output coupler.

The length of a net in the GDS is read by the check the run makes of its
written file (`verify.gds_length_check`, decision 0015): the path of the
net on the centre-line layer, equal to the record's length to 1e-6 um,
and the polygon equal to that path widened. Until 2026-12-15 this test
measured the area of the strip by its width itself, to 1 um.
"""

from __future__ import annotations

import contextlib
import io

import pytest
from photonic_router import flow as routing_flow
from photonic_router.cli import main
from photonic_router.records.file_grid import grid_length_um

pytestmark = [pytest.mark.integration, pytest.mark.e2e]


def _route(benchmark_name: str, monkeypatch):
    captured = {}
    original = routing_flow.run_photonic_routing_stage

    def capture(**kwargs):
        result = original(**kwargs)
        captured["optical"] = result
        return result

    monkeypatch.setattr(routing_flow, "run_photonic_routing_stage", capture)
    with contextlib.redirect_stdout(io.StringIO()):
        layout = main([benchmark_name])
    return layout, captured["optical"]


@pytest.mark.parametrize("benchmark_name", ["heater_s_mod", "cascade_12_compact"])
def test_realized_bookkeeping_matches_the_routed_gds(benchmark_name, monkeypatch):
    layout, optical = _route(benchmark_name, monkeypatch)
    records = optical.debug_artifacts.routed_net_records
    analysis_info = layout.info["path_length_analysis"]
    report = layout.info["meander_insertion_report"]

    realized = report["realized_extra_length_um_by_edge"]
    assert realized
    assert sum(entry["extra_length_um"] for entry in realized) == pytest.approx(
        report["total_physical_inserted_extra_length_um"], abs=1e-6
    )
    realized_by_net = {entry["edge"]["net_name"]: entry["extra_length_um"] for entry in realized}

    in_the_file = layout.info["gds_length_check"]
    assert in_the_file["passed"] is True
    assert in_the_file["gds_file"] == f"build/routed_{benchmark_name}.gds"
    assert in_the_file["measure"] == "path"
    assert in_the_file["measured"] == in_the_file["nets"] == len(records)
    assert in_the_file["drawings_equal"] == len(records)
    assert in_the_file["largest_length_difference_um"] <= 1e-6
    assert in_the_file["groups_over_tolerance"] == 0
    # A record's length is the length of its centre line with the meander
    # in it: the routed length the analysis read plus the extra the report
    # booked on that net.
    routed_by_net = {
        entry["edge"]["net_name"]: entry["routed_length_um"]
        for node in analysis_info["node_timings_um"].values()
        for entry in node["incoming_edges"]
    }
    assert set(realized_by_net) == {
        record.net_name for record in records if record.meander_auto_plan is not None
    }
    for record in records:
        # the length of the line on the grid of the file (decision 0018)
        line_um = grid_length_um(record.corrected_centerline_um, float(layout.kcl.dbu))
        assert record.total_length_um == line_um
        assert record.total_length_um == pytest.approx(
            routed_by_net[record.net_name] + realized_by_net.get(record.net_name, 0.0), abs=1e-6
        )

    groups = analysis_info["matching_group_diagnostics"]
    assert groups
    assert all(group["realized_within_tolerance"] for group in groups)
    outputs = analysis_info["output_matching_diagnostics"]
    assert outputs and outputs[0]["realized_within_tolerance"]
    assert analysis_info["path_length_acceptance"]["passed"]
