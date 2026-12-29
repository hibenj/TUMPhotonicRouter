"""The net order of the guided router (`plan-crossings-hybrid`) and the plan it reads.

A plan without a crossing is a plan: the design routes, in declaration
order. Only a run without a plan (`discover`) is refused, as a wrong input
when the flags are read (issue 297).
"""

from __future__ import annotations

import pytest
from photonic_router import cli


@pytest.mark.e2e
def test_guided_routes_a_design_whose_plan_has_no_crossing() -> None:
    assert cli.main(["heater_lanes_ripup", "--configuration", "guided"]) is not None


@pytest.mark.e2e
def test_discover_refuses_the_plan_order_and_says_why_there_is_no_plan(
    capsys: pytest.CaptureFixture[str],
) -> None:
    with pytest.raises(SystemExit) as refused:
        cli.main(["heater_lanes_ripup", "--net-order", "plan-crossings-hybrid"])

    assert refused.value.code == 2
    assert (
        "--net-order plan-crossings-hybrid needs the topology plan: run with "
        "--crossing-mode guided and crossings on (--crossing-mode is discover)"
    ) in capsys.readouterr().err
