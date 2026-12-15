"""The planner takes a comb at the amplitude the room leaves (design note 0011, slice R2).

`cascade_16_folded_compact` at a column pitch of 700 um is the case of
section 1.2 of the note: two long nets run 60.6 um apart, and the second
of them has to take 10039.83 um. The gap takes a comb of up to 56.441 um
amplitude. A planner that tried the height limit of 80 um and then 40 um
found none (at 40 um the length needs 319 U-turns, the straight takes
307) and the matching failed. The planner now takes the fewest U-turns
whose exact amplitude fits, and the circuit matches.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from photonic_router import cli
from photonic_router.records.route_types import MeanderInsertionReport, RoutedNetRecord
from photonic_router.routing import api as routing_api

pytestmark = pytest.mark.e2e

#: the net that has to take its length in the gap, and the net on the other side of the gap
IN_THE_GAP = "heater_post_0_o2_to_heater_extra_13_o1"
BESIDE_IT = "mmi_extra_1_o3_to_mmi_extra_26_o1"


def test_the_compact_fold_at_pitch_700_matches_with_a_comb_between_the_two_long_nets(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    from benchmarks import cascade_16_folded_compact

    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(cascade_16_folded_compact, "COLUMN_PITCH_UM", 700.0)
    planned: list[tuple[list[RoutedNetRecord], MeanderInsertionReport]] = []
    plan = routing_api.analyze_meander_insertion_for_requirements

    def keeping(*args: object, **kwargs: object) -> object:
        records, report = plan(*args, **kwargs)  # type: ignore[arg-type]
        planned.append((records, report))
        return records, report

    monkeypatch.setattr(routing_api, "analyze_meander_insertion_for_requirements", keeping)

    layout = cli.main(["cascade_16_folded_compact", "--electrical-routing", "false"])

    # the pitch arrived: at 800 um the layout ends at 9260.551 um
    assert layout.xmax == pytest.approx(8760.551, abs=0.01)
    (summary,) = [
        line for line in capsys.readouterr().out.splitlines() if line.startswith("SUMMARY ")
    ]
    assert summary.startswith("SUMMARY benchmark=cascade_16_folded_compact ok=yes nets=177 ")
    assert " verifier_errors=0 " in summary
    assert " plm_groups=58 plm_over_tolerance=0 meander_inserted_um=149763.0 " in summary
    assert " gds_length_errors=0 " in summary
    ((records, report),) = planned
    assert len(report.results) == 64
    assert {entry.status for entry in report.results} == {"planned"}

    # what the room report read beside the net in the gap, on the side of the other net
    assert report.room is not None
    room = next(net for net in report.room.nets if net.edge.net_name == IN_THE_GAP)
    gap = max(
        (strip for strip in room.strips if strip.side == "right"),
        key=lambda strip: strip.run_length_um,
    )
    assert gap.run_length_um == pytest.approx(6180.0)
    assert gap.comb is not None and gap.comb_holders == (BESIDE_IT,)
    assert gap.comb.amplitude_um == pytest.approx(56.441, abs=1e-3)
    # the comb the planner drew there: within that amplitude, above the 40 um
    # of the list it tried before, with fewer U-turns than the straight's 307
    drawn = next(record for record in records if record.net_name == IN_THE_GAP).meander_auto_plan
    assert drawn is not None
    assert drawn["selected_side"] == "right"
    assert drawn["requested_extra_length_um"] == pytest.approx(10039.825, abs=0.01)
    assert drawn["max_bumps"] == 307
    legs = drawn["leg_point_indices"]
    assert isinstance(legs, list | tuple) and len(legs) - 1 == 209  # the U-turns
    amplitude_um = drawn["box_depth_um"]
    assert isinstance(amplitude_um, float)
    assert amplitude_um == pytest.approx(56.394, abs=1e-3)
    assert 40.0 < amplitude_um <= gap.comb.amplitude_um
