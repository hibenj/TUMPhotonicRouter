"""A matching that fails for lack of room claims it back from the routing, and then passes.

`heater_s_mod` with its nets in the order of its netlist (case 9 of the
yardstick, `scripts/results/plm_yardstick.sh`, run under its own flags) is
the case of design note 0011, section 1.2: one net into `mmi_extra_0`
misses 149.92 um and lies between two nets about 17 um away on either
side. With claim rounds allowed, the three nets of the claim are routed
again once and every group is matched; the written file holds the circuit.
"""

from __future__ import annotations

import logging
from pathlib import Path

import pytest
from photonic_router import cli
from photonic_router.records import fallbacks

pytestmark = pytest.mark.e2e

NET = "heater_post_1_to_mmi_extra_0_lower_in"
PARTNER = "mmi_b_0_lower_to_mmi_extra_0_upper_in"
BELOW = "mmi_b_1_lower_to_mmi_extra_2_lower_in"


def test_the_claim_routes_three_nets_again_and_the_run_is_matched_and_in_order(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    caplog: pytest.LogCaptureFixture,
) -> None:
    monkeypatch.chdir(tmp_path)

    with caplog.at_level(logging.INFO):
        layout = cli.main(["heater_s_mod_netlist_order", "--path-length-claim-rounds", "3"])

    output = capsys.readouterr().out.splitlines()
    (summary,) = [line for line in output if line.startswith("SUMMARY ")]
    assert summary.startswith("SUMMARY benchmark=heater_s_mod_netlist_order ok=yes nets=81 ")
    assert " verifier_errors=0 " in summary
    assert " plm_groups=26 plm_over_tolerance=0 meander_inserted_um=25166.4 " in summary
    assert " gds_length_errors=0 " in summary and " electrical_ok=yes " in summary
    # the circuit is checked in the written file, with the nets that were routed again
    said = [record.getMessage().strip() for record in caplog.records]
    (connected,) = [line for line in said if line.startswith("- gds connectivity check:")]
    assert connected.startswith(
        "- gds connectivity check: passed=yes nets=81 connected=81 crossings=0 "
        "nets_through_a_crossing=0 findings=0 "
    )
    (measured,) = [line for line in said if line.startswith("- gds length check:")]
    assert measured.startswith("- gds length check: passed=yes nets=81 measured=81 groups=26 ")
    assert " over_tolerance=0 " in measured and " failures=0 " in measured
    assert (tmp_path / "build" / "routed_heater_s_mod_netlist_order.gds").is_file()
    assert not list(tmp_path.glob("build/verification/*_failed_matching.json"))
    # one round, taken as the named second way, said in the log and in the meta info
    assert fallbacks.taken().get("plm.room_claim") == 1
    assert (
        "- Room claim round 1: 3 net(s) routed again for 1 requirement(s) without room: "
        f"{NET} (212.830 -> 190.000 um), {PARTNER} (798.040 -> 789.455 um), "
        f"{BELOW} (1485.290 -> 1516.705 um); the matching then passed"
    ) in said
    booked = layout.info["path_length_analysis"]["room_claims"]
    assert booked["matched"] and booked["stop"] is None and booked["max_rounds"] == 3
    (made,) = booked["rounds"]
    assert [net["net_name"] for net in made["nets"]] == [NET, PARTNER, BELOW]
    assert all(net["moved"] for net in made["nets"])
    assert (made["unmet_before"], made["unmet_after"], made["end"]) == (1, 0, "matched")
    (requirement,) = made["requirements"]
    assert requirement["edge"]["net_name"] == NET and requirement["group"] == "mmi_extra_0"
