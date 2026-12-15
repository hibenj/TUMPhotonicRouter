"""The yardstick for path-length matching: nine cases with a pinned state (design note 0010, 4.4).

A case of the yardstick does not have to route (decision 0017). What is
held here is that its state is read from exit codes and verdicts alone,
that the pin says what is compared, and, end to end, that the nine cases
are in the state `docs/plm_yardstick.json` pins.
"""

from __future__ import annotations

import importlib.util
import json
import subprocess
import sys
from pathlib import Path
from types import ModuleType

import pytest

from tests.fixtures.gds_circuits import write_gds_and_netlist

REPO_ROOT = Path(__file__).resolve().parents[1]
RESULTS = REPO_ROOT / "scripts" / "results"
PIN = json.loads((REPO_ROOT / "docs" / "plm_yardstick.json").read_text(encoding="utf-8"))


def _load(name: str) -> ModuleType:
    sys.path.insert(0, str(RESULTS))
    try:
        spec = importlib.util.spec_from_file_location(f"results_{name}", RESULTS / f"{name}.py")
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        sys.path.remove(str(RESULTS))
    return module


yardstick = _load("plm_yardstick_table")

_IN_ORDER = {"rc": 0, "ok": "yes"}
#: a run whose matching failed, as it ends today: an exception, `-` in every matching field
_FAILED_TODAY = {"rc": 1, "ok": "no", "nets": 81, "plm_groups": None, "meander_inserted_um": None}
#: the same run once a failed matching ends as an `ok=no` run with its matching fields
_FAILED_LATER = {"rc": 1, "ok": "no", "nets": 81, "plm_groups": 26, "meander_inserted_um": 25085.1}


def test_the_state_is_read_from_the_exit_codes_and_the_verdicts_of_two_runs() -> None:
    assert yardstick.state_of(_IN_ORDER, None) == "matched"
    assert yardstick.state_of(_FAILED_TODAY, _IN_ORDER) == "routed and not matched"
    assert yardstick.state_of(_FAILED_TODAY, {"rc": 1, "ok": "no"}) == "not routed"
    # a run that printed `ok=yes` and ended with another exit code is not in order
    assert yardstick.state_of({"rc": 1, "ok": "yes"}, {"rc": 1, "ok": "yes"}) == "not routed"


def test_no_state_is_given_where_the_runs_do_not_say_it() -> None:
    assert yardstick.state_of({"rc": None, "ok": None}, None) is None  # still running
    assert yardstick.state_of(_FAILED_TODAY, None) is None  # no run without matching
    assert yardstick.state_of(_FAILED_TODAY, {"rc": None}) is None


def test_a_failed_matching_is_the_same_case_however_it_ends() -> None:
    """The pin of a case that is not matched holds nothing a failed matching may print later."""
    today = yardstick.row_of(dict(_FAILED_TODAY) | {"note": "RuntimeError: ..."}, _IN_ORDER)
    later = yardstick.row_of(dict(_FAILED_LATER), _IN_ORDER)

    pinned = yardstick.pinned(today)

    assert pinned == {
        "state": "routed and not matched",
        "rc": 1,
        "ok": "no",
        "nets": 81,
        "routed_rc": 0,
        "routed_ok": "yes",
    }
    assert yardstick.mismatches(later, pinned) == []


def test_a_changed_state_is_not_as_pinned_in_either_direction() -> None:
    table = yardstick.plm_table
    compared = (*table.EXACT_KEYS, *table.LENGTH_KEYS, *table.MEASURED_SPREAD_KEYS)
    matched = yardstick.row_of(
        dict.fromkeys(compared, 0) | _IN_ORDER | {"nets": 81, "measure": "path"}, None
    )
    failed = yardstick.row_of(dict(_FAILED_TODAY), _IN_ORDER)

    assert yardstick.mismatches(matched, yardstick.pinned(failed)) == [
        "state routed and not matched->matched",
        "rc 1->0",
        "ok no->yes",
        "routed_rc 0->--",
        "routed_ok yes->--",
    ]
    assert yardstick.mismatches(failed, yardstick.pinned(matched))[0] == (
        "state matched->routed and not matched"
    )
    assert yardstick.mismatches(matched, yardstick.pinned(matched)) == []


def test_a_matched_case_is_compared_as_a_matching_circuit_is() -> None:
    table = yardstick.plm_table
    compared = (*table.EXACT_KEYS, *table.LENGTH_KEYS, *table.MEASURED_SPREAD_KEYS)
    matched = yardstick.row_of(
        dict.fromkeys(compared, 0) | _IN_ORDER | {"nets": 8, "measure": "path"}, None
    )
    pinned = yardstick.pinned(matched)

    assert set(compared) <= set(pinned)
    assert yardstick.mismatches(matched | {"meander_inserted_um": 0.02}, pinned) == [
        "meander_inserted_um 0->0.020"
    ]
    assert yardstick.mismatches(matched | {"measured_output_spread_um": 2e-6}, pinned) == [
        "measured_output_spread_um 0->0.000002"
    ]


def test_the_comparison_counts_a_missing_case_and_passes_when_all_are_as_pinned(
    capsys: pytest.CaptureFixture[str],
) -> None:
    failed = yardstick.row_of(dict(_FAILED_TODAY), _IN_ORDER)
    pin = {"elite_opa4": yardstick.pinned(failed), "elite_odl6": yardstick.pinned(failed)}

    assert yardstick.compare({"elite_opa4": failed}, pin, None) == 1
    assert "| elite_odl6 | routed and not matched | MISSING |" in capsys.readouterr().out
    assert yardstick.compare({"elite_opa4": failed, "elite_odl6": failed}, pin, None) == 0
    assert "all yardstick cases as pinned" in capsys.readouterr().out
    assert yardstick.compare({"elite_opa4": failed}, pin, {"elite_opa4"}) == 0


def test_the_pin_holds_the_nine_cases_each_in_one_of_the_three_states() -> None:
    listed = subprocess.run(
        [str(RESULTS / "plm_yardstick.sh"), "--list"], capture_output=True, text=True, check=True
    ).stdout.split()

    assert list(PIN) == yardstick.ORDER == listed
    assert {entry["state"] for entry in PIN.values()} <= set(yardstick.STATES)
    for case, entry in PIN.items():
        assert (REPO_ROOT / "benchmarks" / f"{case}.py").is_file()
        assert (REPO_ROOT / "benchmarks" / f"{case}.toml").is_file()
        assert set(yardstick.STATE_KEYS) <= set(entry)
        assert (entry["state"] == "matched") == (entry["rc"] == 0 and entry["ok"] == "yes")
        assert (entry["state"] == "matched") == ("meander_inserted_um" in entry)


def test_no_case_of_the_yardstick_has_to_route() -> None:
    """Decision 0017: the cases are in neither `plm_baseline.sh` nor the required cells."""
    baseline = subprocess.run(
        [str(RESULTS / "plm_baseline.sh"), "--list"], capture_output=True, text=True, check=True
    ).stdout.split()
    logic_check = importlib.util.spec_from_file_location(
        "logic_check_for_the_yardstick", REPO_ROOT / "scripts" / "logic_check.py"
    )
    assert logic_check is not None and logic_check.loader is not None
    module = importlib.util.module_from_spec(logic_check)
    logic_check.loader.exec_module(module)

    assert not set(PIN) & set(baseline)
    assert not set(PIN) & {name for name, _ in module.REQUIRED_CELLS}


def test_the_eighth_case_is_the_compact_fold_at_700_um_with_the_flags_of_the_pinned_circuit() -> (
    None
):
    from photonic_router.cli import load_benchmark_defaults

    from benchmarks import cascade_16_folded_compact, cascade_16_folded_compact_700

    assert cascade_16_folded_compact_700.COLUMN_PITCH_UM == 700.0
    assert cascade_16_folded_compact.COLUMN_PITCH_UM > 700.0
    assert cascade_16_folded_compact_700.NODE_TYPES == cascade_16_folded_compact.NODE_TYPES
    assert load_benchmark_defaults("cascade_16_folded_compact_700") == load_benchmark_defaults(
        "cascade_16_folded_compact"
    )
    pinned = cascade_16_folded_compact.build_schematic()
    narrow = cascade_16_folded_compact_700.build_schematic()
    assert [(net.p1, net.p2) for net in narrow.nets] == [(net.p1, net.p2) for net in pinned.nets]
    assert max(p.x for p in narrow.placements.values()) < max(
        p.x for p in pinned.placements.values()
    )


def test_the_ninth_case_is_heater_s_mod_with_only_the_order_of_its_nets_changed(
    tmp_path: Path,
) -> None:
    from photonic_router.circuits.reader import read_circuit
    from photonic_router.cli import load_benchmark_defaults

    from benchmarks import heater_s_mod, heater_s_mod_netlist_order

    written = heater_s_mod.build_schematic()
    case = heater_s_mod_netlist_order.build_schematic()

    ends = [(net.p1, net.p2, net.name) for net in case.nets]
    assert sorted(ends) == sorted((net.p1, net.p2, net.name) for net in written.nets)
    assert ends != [(net.p1, net.p2, net.name) for net in written.nets]
    assert case.netlist.instances == written.netlist.instances
    assert case.placements == written.placements
    assert heater_s_mod_netlist_order.NODE_TYPES is heater_s_mod.NODE_TYPES
    assert heater_s_mod_netlist_order.INTERNAL_DELAYS_UM is heater_s_mod.INTERNAL_DELAYS_UM
    assert load_benchmark_defaults("heater_s_mod_netlist_order") == load_benchmark_defaults(
        "heater_s_mod"
    )
    # the order is the one the reader of a GDS gives the nets of the circuit's netlist
    gds_file = tmp_path / "heater_s_mod.gds"
    write_gds_and_netlist(written, gds_file)
    read = read_circuit(str(gds_file)).schematic
    assert [(net.p1, net.p2) for net in read.nets] == [(p1, p2) for p1, p2, _ in ends]


@pytest.mark.e2e
def test_the_nine_cases_are_in_their_pinned_state() -> None:
    """Routes the nine (and those that do not match a second time without matching)."""
    gate = subprocess.run(
        [str(RESULTS / "plm_yardstick_gate.sh")], capture_output=True, text=True, check=False
    )

    assert "all yardstick cases as pinned" in gate.stdout, gate.stdout[-3000:] + gate.stderr[-2000:]
    assert gate.returncode == 0
