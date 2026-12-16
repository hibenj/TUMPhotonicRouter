"""The room report on a matching that fails for lack of room, and how that run ends.

`heater_s_mod` with its nets in the order of a netlist is the case of
design note 0011, section 1.2: one net into `mmi_extra_0` misses 149.92 um
and lies between two nets about 20 um away on either side. By default the
router then routes the three nets again and the run is matched
(`tests/e2e/test_the_matching_claims_room.py`); the failure is the run with
`--path-length-claim-rounds 0`. That run ends
as the program ends it: exit code 1, a SUMMARY line with `ok=no`, the text
of the failure with the room on standard error, and no layout. With the
group declared unmatched the same circuit passes, and that run writes what
it wrote before the failure had a report.
"""

from __future__ import annotations

import json
import logging
from pathlib import Path

import pytest
from gdsfactory.schematic import Net, Schematic
from photonic_router import cli
from photonic_router.circuits import read_circuit
from photonic_router.plm.matching_failure import MatchingFailedError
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
        cli.run_as_program(
            lambda: cli.main(
                ["heater_s_mod", "--electrical-routing", "false", "--path-length-claim-rounds", "0"]
            )
        )

    # the run ends as one that is not in order: exit code 1 and no traceback
    assert ended.value.code == 1
    said = capsys.readouterr()
    assert "Traceback" not in said.err and "Traceback" not in said.out
    message = said.err.splitlines()
    assert message[0].startswith("error: Path-length matching failed: 1 edge(s) in 1 group(s)")
    assert "residual=149.92 um, status=no_candidate" in message[1]
    assert "  Undeclared group(s): mmi_extra_0." in message
    # the text opens with what a user reads; the kernel's own reason comes last
    advice = next(index for index, line in enumerate(message) if "What can be changed" in line)
    assert not any("candidate_runs=" in line for line in message[:advice])
    assert message[advice + 2].startswith(
        f"  - {NET}: no legal auto-analytic meander candidate found (candidate_runs=3, "
    )
    assert len(message) == advice + 5
    # the message names the group, the need, the straight and the two nets beside it
    assert (
        f"  - group mmi_extra_0 needs 149.92 um more on {NET}; the planner tried 2 ways:"
    ) in message
    assert "      on the net itself:" in message
    assert (
        f"        {NET}, asked for 149.92 um: no comb was accepted beside any of its straights"
    ) in message
    straight = "          straight (1179.507, 147) to (1299.507, 147)"
    assert (
        f"{straight}, left side: 17.527 um deep is free, the smallest comb needs 21.032 um; "
        f"held by net {PARTNER}"
    ) in message
    assert (
        f"{straight}, right side: 16.473 um deep is free, the smallest comb needs 21.032 um; "
        f"held by net {BELOW}"
    ) in message
    assert (
        f"        {UPSTREAM}, asked for 149.92 um: no straight is long enough for a comb "
        "(its longest is 32.493 um, the smallest comb replaces 50 um)"
    ) in message
    assert f"        this way: in one comb {NET} reads less than was asked" in message
    assert f"        this way: in one comb {UPSTREAM} reads less than was asked" in message
    assert "no room" not in said.err  # one comb was measured; the text does not say more
    # nothing is promised of a height limit, and none is advised
    assert "raise" not in said.err and "--path-length-meander-height-um" not in said.err
    # the SUMMARY line has the matching fields that are known, and the verdict
    output = said.out.splitlines()
    (summary,) = [line for line in output if line.startswith("SUMMARY ")]
    assert summary.startswith("SUMMARY benchmark=heater_s_mod ok=no nets=81 ")
    assert " plm_groups=26 plm_over_tolerance=1 meander_inserted_um=- " in summary
    # no file was written, so nothing was checked or measured in one
    assert " gds_length_errors=- plm_measured_spread_um=- " in summary
    # the log agrees with the SUMMARY line: one failed group, and a plan that was not drawn
    said_in_the_log = [line.strip() for line in output]
    assert (
        "- Path-length groups: 26 group(s); failed the acceptance: 1 (mmi_extra_0)"
    ) in said_in_the_log
    assert not any(line.startswith("- Meander insertion:") for line in said_in_the_log)
    assert any(line.startswith("- Meander plan (not drawn): ") for line in said_in_the_log)
    # no layout is written, and the check of the written file says so once
    assert not list(tmp_path.glob("build/**/*.gds"))
    assert message[-2] == "  No layout was written by this run."
    assert [line.strip() for line in output if "gds length check:" in line] == [
        "- gds length check: not run (the run ended before a GDS was written)"
    ]
    # the report of the matching is written beside the other reports, and the message names it
    written = tmp_path / "build" / "verification" / "heater_s_mod_failed_matching.json"
    assert message[-1].endswith(": build/verification/heater_s_mod_failed_matching.json")
    booked = json.loads(written.read_text(encoding="utf-8"))
    assert len(booked["meander_insertion_report"]["room"]["nets"]) == 45
    (asked,) = booked["candidate_requests"]
    assert asked["edge"]["net_name"] == NET
    # what the planner tried: the net as one meander and the net upstream
    assert [
        (way["reason"], [edge["net_name"] for edge in way["edges"]]) for way in asked["candidates"]
    ] == [
        ("direct_edge", [NET]),
        ("transparent_serial_upstream", [UPSTREAM]),
    ]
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


def test_the_rule_of_the_claim_names_the_net_its_partner_and_the_net_below(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """The ninth yardstick case, `heater_s_mod_netlist_order`: the rule names by itself the
    three nets that were picked by hand when the case was first repaired (design note 0011,
    section 1.2). With the rounds of the claim off (`--path-length-claim-rounds 0`) no net
    is routed again: the failure carries the claim and the report of the matching writes
    it."""
    monkeypatch.chdir(tmp_path)
    caplog.set_level(logging.INFO)
    net, partner, below = NET.lower(), PARTNER.lower(), BELOW.lower()

    with pytest.raises(MatchingFailedError) as failed:
        cli.main(
            [
                "heater_s_mod_netlist_order",
                "--electrical-routing",
                "false",
                "--path-length-claim-rounds",
                "0",
            ]
        )

    claim = failed.value.room_claim
    assert claim is not None and claim.within_bound
    assert [edge.net_name for edge in claim.edges] == [net, partner, below]
    (requirement,) = claim.requirements
    assert (requirement.edge.net_name, requirement.group) == (net, "mmi_extra_0")
    # on both ways one comb adds nothing where 149.92 um were asked
    assert requirement.need_um == pytest.approx(149.92, abs=0.005)
    assert requirement.slack_um == pytest.approx(-requirement.need_um)
    # the partner holds one side of the straight and enters the same component
    assert [edge.net_name for edge in requirement.holders] == [partner, below]
    assert [edge.net_name for edge in requirement.partners] == [partner]
    assert requirement.room_read and requirement.partners_named
    written = (
        tmp_path / "build" / "verification" / "heater_s_mod_netlist_order_failed_matching.json"
    )
    booked = json.loads(written.read_text(encoding="utf-8"))["room_claim"]
    assert [edge["net_name"] for edge in booked["nets"]] == [net, partner, below]
    assert booked == json.loads(json.dumps(claim.to_info_dict()))
    assert (
        "- Room claim by rule (no net is routed again): 3 net(s) for 1 requirement(s) "
        f"without room for one comb on any way: {net}, {partner}, {below}"
    ) in [record.getMessage().strip() for record in caplog.records]
    assert not list(tmp_path.glob("build/**/*.gds"))


def test_the_same_circuit_with_the_group_declared_passes_and_writes_what_it_wrote_before(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """The requirement without a plan is in the report of this run too. What
    the planner asked of its candidates is for the report of a failed
    matching: the GDS meta info of a passing run does not carry it, and the
    report of an earlier failed matching does not lie beside the result."""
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
    stale = tmp_path / "build" / "verification" / "heater_s_mod_failed_matching.json"
    stale.parent.mkdir(parents=True)
    stale.write_text('{"error": "of an earlier run"}', encoding="utf-8")

    layout = cli.main(
        [
            "heater_s_mod",
            "--electrical-routing",
            "false",
            "--path-length-declared-unmatched-groups",
            "mmi_extra_0",
        ]
    )

    output = capsys.readouterr().out.splitlines()
    (summary,) = [line for line in output if line.startswith("SUMMARY ")]
    assert summary.startswith("SUMMARY benchmark=heater_s_mod ok=yes nets=81 ")
    assert (tmp_path / "build" / "routed_heater_s_mod.gds").is_file()
    assert not stale.exists()
    # the planner kept what it asked of the candidates of the one requirement ...
    (report,) = reports
    (failed,) = [entry for entry in report.results if entry.status == "no_candidate"]
    assert failed.edge.net_name == NET and len(failed.candidate_requests) == 2
    assert all(
        entry.candidate_requests == () for entry in report.results if entry.status == "planned"
    )
    # ... and the meta info of the layout has the entry without them
    booked = layout.info["meander_insertion_report"]
    (entry,) = [entry for entry in booked["results"] if entry["status"] == "no_candidate"]
    assert entry["edge"]["net_name"] == NET
    assert "candidate_requests" not in json.dumps(dict(layout.info), default=str)
