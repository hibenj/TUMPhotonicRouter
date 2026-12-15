"""The room report on a matching that fails for lack of room, and how that run ends.

`heater_s_mod` with its nets in the order of a netlist is the case of
design note 0011, section 1.2: one net into `mmi_extra_0` misses 149.92 um
and lies between two nets about 20 um away on either side. The run ends
as the program ends it: exit code 1, a SUMMARY line with `ok=no`, the text
of the failure with the room on standard error, and no layout.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from gdsfactory.schematic import Net, Schematic
from photonic_router import cli
from photonic_router.circuits import read_circuit
from photonic_router.records.route_types import MeanderInsertionReport
from photonic_router.routing import api as routing_api

from tests.fixtures.gds_circuits import write_gds_and_netlist

pytestmark = pytest.mark.e2e

NET = "HEATER_POST_1_TO_MMI_EXTRA_0_LOWER_IN"
PARTNER = "MMI_B_0_LOWER_TO_MMI_EXTRA_0_UPPER_IN"
BELOW = "MMI_B_1_LOWER_TO_MMI_EXTRA_2_LOWER_IN"
UPSTREAM = "MMI_B_1_UPPER_TO_HEATER_POST_1"


def _in_netlist_order(tmp_path: Path) -> Schematic:
    """`heater_s_mod` with its nets in the order and under the names a netlist gives them."""
    from benchmarks import heater_s_mod

    gds_file = tmp_path / "from_gds.gds"
    write_gds_and_netlist(heater_s_mod.build_schematic(), gds_file)
    read = read_circuit(str(gds_file)).schematic
    written = heater_s_mod.build_schematic()
    twin = Schematic()
    for name, instance in written.netlist.instances.items():
        twin.add_instance(name, instance, written.placements[name])
    for net in read.nets:
        twin.add_net(Net(p1=net.p1, p2=net.p2, name=net.name))
    return twin


def test_a_net_without_room_is_reported_with_zero_and_the_two_nets_beside_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    from benchmarks import heater_s_mod

    monkeypatch.chdir(tmp_path)
    twin = _in_netlist_order(tmp_path)
    monkeypatch.setattr(heater_s_mod, "build_schematic", lambda: twin)
    reports: list[MeanderInsertionReport] = []
    plan = routing_api.analyze_meander_insertion_for_requirements

    def planned(*args: object, **kwargs: object) -> object:
        records, report = plan(*args, **kwargs)  # type: ignore[arg-type]
        reports.append(report)
        return records, report

    monkeypatch.setattr(routing_api, "analyze_meander_insertion_for_requirements", planned)

    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(lambda: cli.main(["heater_s_mod", "--electrical-routing", "false"]))

    # the run ends as one that is not in order: exit code 1 and no traceback
    assert ended.value.code == 1
    said = capsys.readouterr()
    assert "Traceback" not in said.err and "Traceback" not in said.out
    message = said.err.splitlines()
    assert message[0].startswith("error: Path-length matching failed: 1 edge(s) in 1 group(s)")
    assert "residual=149.92 um, status=no_candidate" in message[1]
    assert "  Undeclared group(s): mmi_extra_0." in message
    # the message names the group, the need, the straight and the two nets beside it
    assert (
        f"  - group mmi_extra_0 needs 149.92 um more on {NET}; the planner tried 2 ways:"
    ) in message
    assert (
        f"        {NET}, asked for 149.92 um: no comb was accepted beside any of its straights"
    ) in message
    straight = "          straight (1179.507, 147) to (1299.507, 147)"
    assert (
        f"{straight}, left side: 17.527 um deep is free, the smallest comb needs 21.032 um; "
        f"held by {PARTNER}"
    ) in message
    assert (
        f"{straight}, right side: 16.473 um deep is free, the smallest comb needs 21.032 um; "
        f"held by {BELOW}"
    ) in message
    assert (
        f"        {UPSTREAM}, asked for 149.92 um: no straight is long enough for a comb "
        "(its longest is 32.493 um, the smallest comb replaces 50 um)"
    ) in message
    assert "no room" not in said.err  # one comb was measured; the text does not say more
    # the SUMMARY line has the matching fields that are known, and the verdict
    output = said.out.splitlines()
    (summary,) = [line for line in output if line.startswith("SUMMARY ")]
    assert summary.startswith("SUMMARY benchmark=heater_s_mod ok=no nets=81 ")
    assert " plm_groups=26 plm_over_tolerance=1 meander_inserted_um=- " in summary
    # no layout is written, and the check of the written file says so once
    assert not list(tmp_path.glob("build/**/*.gds"))
    assert [line.strip() for line in output if "gds length check:" in line] == [
        "- gds length check: not run (the run ended before a GDS was written)"
    ]
    # the report of the matching is written beside the other reports, and the message names it
    written = tmp_path / "build" / "verification" / "heater_s_mod_failed_matching.json"
    assert message[-1].endswith(": build/verification/heater_s_mod_failed_matching.json")
    booked = json.loads(written.read_text(encoding="utf-8"))
    assert len(booked["meander_insertion_report"]["room"]["nets"]) == 45
    assert booked["error"].splitlines() == [line.removeprefix("error: ") for line in message[:-1]]

    (report,) = reports
    (failed,) = [entry for entry in report.results if entry.status == "no_candidate"]
    assert failed.edge.net_name == NET
    assert failed.requested_extra_length_um == pytest.approx(149.92, abs=0.005)
    room = report.room
    assert room is not None
    assert room.shallowest_comb_depth_um == pytest.approx(21.032)
    assert room.narrowest_comb_um == pytest.approx(50.0)
    # the net itself takes nothing, with the limit on the depth or without
    net = room.of(failed.edge)
    assert net is not None
    assert (net.one_comb_extra_um, net.one_comb_extra_without_height_limit_um) == (0.0, 0.0)
    # who holds the strip: the group partner on one side, another net on the
    # other, each nearer than the depth the smallest comb needs
    assert net.longest_straight_um == pytest.approx(120.0)
    assert {strip.side: strip.free_depth_holders for strip in net.strips} == {
        "left": (PARTNER,),
        "right": (BELOW,),
    }
    assert all(10.0 < strip.free_depth_um < 21.032 for strip in net.strips)
    # both strips are of the one straight, and no comb means no holder of a comb
    (start_um,) = {strip.run_start_um for strip in net.strips}
    (end_um,) = {strip.run_end_um for strip in net.strips}
    assert abs(end_um[0] - start_um[0]) + abs(end_um[1] - start_um[1]) == pytest.approx(120.0)
    assert all(strip.comb is None and strip.comb_holders == () for strip in net.strips)
    # the candidate upstream has no straight for a comb
    upstream = next(entry for entry in room.nets if entry.edge.net_name == UPSTREAM)
    assert upstream.strips == ()
    assert upstream.longest_straight_um == pytest.approx(32.493)
    assert upstream.one_comb_extra_without_height_limit_um == 0.0
