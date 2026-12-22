"""The yardstick for path-length matching: nine cases with a pinned state (design note 0010, 4.4).

A case of the yardstick does not have to route (decision 0017). What is
held here is that its state is read from one run, its exit code and three
fields of its SUMMARY line, that the pin says what is compared, and, end
to end, that the nine cases are in the state `docs/plm_yardstick.json`
pins. No test here knows which case is in which state: the states are
read from made-up runs and from the pin.
"""

from __future__ import annotations

import importlib.util
import json
import shutil
import subprocess
import sys
from pathlib import Path
from types import ModuleType

import pytest

from tests.fixtures.gds_circuits import write_gds_and_netlist
from tests.fixtures.yardstick_runs import archive_a_run, summary_line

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

#: a run that matched, a run whose matching failed and a run whose routing failed, as
#: `plm_table.cells` reads them: a failed matching fills the two counts, a failed routing none
_MATCHED = {"rc": 0, "ok": "yes", "nets": 8, "plm_groups": 0, "plm_over_tolerance": 0}
_NOT_MATCHED = {"rc": 1, "ok": "no", "nets": 81, "plm_groups": 26, "plm_over_tolerance": 1}
_NOT_ROUTED = {"rc": 1, "ok": "no", "nets": 16, "plm_groups": None, "plm_over_tolerance": None}


def test_the_state_is_read_from_one_run() -> None:
    assert yardstick.state_of(_MATCHED) == "matched"
    assert yardstick.state_of(_NOT_MATCHED) == "routed and not matched"
    assert yardstick.state_of(_NOT_ROUTED) == "not routed"
    # the outputs are no group: a failed matching can count no group and one over the tolerance
    assert (
        yardstick.state_of(_NOT_MATCHED | {"plm_groups": 0, "plm_over_tolerance": 1})
        == "routed and not matched"
    )


def test_no_state_is_given_where_the_run_does_not_say_it() -> None:
    assert yardstick.state_of({"rc": None, "ok": None}) is None  # still running
    assert yardstick.state_of({"rc": 124, "ok": None}) is None  # ended without a SUMMARY line
    # a run that printed `ok=yes` and ended with another exit code is not in order
    assert yardstick.state_of(_MATCHED | {"rc": 1}) is None
    # and so is one that printed `ok=no` and ended with 0
    assert yardstick.state_of(_NOT_MATCHED | {"rc": 0}) is None
    assert yardstick.state_of(_NOT_ROUTED | {"rc": 0}) is None
    # one of the two counts alone is neither a failed matching nor a failed routing
    assert yardstick.state_of(_NOT_MATCHED | {"plm_over_tolerance": None}) is None
    assert yardstick.state_of(_NOT_ROUTED | {"plm_over_tolerance": 1}) is None


def test_the_pin_of_a_case_that_is_not_matched_holds_what_its_state_is_read_from() -> None:
    not_matched = yardstick.row_of(_NOT_MATCHED | {"note": "Path-length matching failed: ..."})
    not_routed = yardstick.row_of(_NOT_ROUTED | {"note": "RuntimeError: ..."})

    assert yardstick.pinned(not_matched) == {
        "state": "routed and not matched",
        "rc": 1,
        "ok": "no",
        "nets": 81,
        "plm_groups": 26,
        "plm_over_tolerance": 1,
    }
    assert yardstick.pinned(not_routed) == {
        "state": "not routed",
        "rc": 1,
        "ok": "no",
        "nets": 16,
        "plm_groups": None,
        "plm_over_tolerance": None,
    }
    # the counts are compared: another number of groups over the tolerance is not as pinned
    assert yardstick.mismatches(
        not_matched | {"plm_over_tolerance": 2}, yardstick.pinned(not_matched)
    ) == ["plm_over_tolerance 1->2"]
    # a pin written for the two runs of before does not pass unseen
    old = {"state": "not routed", "rc": 1, "ok": "no", "nets": 16, "routed_rc": 1}
    assert yardstick.mismatches(not_routed, old) == [
        "plm_groups missing in the pin",
        "plm_over_tolerance missing in the pin",
    ]


def _matched_row(nets: int) -> dict:
    table = yardstick.plm_table
    compared = (*table.EXACT_KEYS, *table.LENGTH_KEYS, *table.MEASURED_SPREAD_KEYS)
    return yardstick.row_of(
        dict.fromkeys(compared, 0) | {"rc": 0, "ok": "yes", "nets": nets, "measure": "path"}
    )


def test_a_changed_state_is_not_as_pinned_in_either_direction() -> None:
    matched = _matched_row(81)
    failed = yardstick.row_of(dict(_NOT_MATCHED))
    unrouted = yardstick.row_of(_NOT_ROUTED | {"nets": 81})

    assert yardstick.mismatches(matched, yardstick.pinned(failed)) == [
        "state routed and not matched->matched",
        "rc 1->0",
        "ok no->yes",
        "plm_groups 26->0",
        "plm_over_tolerance 1->0",
    ]
    assert yardstick.mismatches(failed, yardstick.pinned(matched))[0] == (
        "state matched->routed and not matched"
    )
    assert yardstick.mismatches(unrouted, yardstick.pinned(failed)) == [
        "state routed and not matched->not routed",
        "plm_groups 26->--",
        "plm_over_tolerance 1->--",
    ]
    assert yardstick.mismatches(matched, yardstick.pinned(matched)) == []


def test_a_matched_case_is_compared_as_a_matching_circuit_is() -> None:
    table = yardstick.plm_table
    compared = (*table.EXACT_KEYS, *table.LENGTH_KEYS, *table.MEASURED_SPREAD_KEYS)
    matched = _matched_row(8)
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
    failed = yardstick.row_of(dict(_NOT_MATCHED))
    pin = {"elite_opa4": yardstick.pinned(failed), "elite_odl6": yardstick.pinned(failed)}

    assert yardstick.compare({"elite_opa4": failed}, pin, None) == 1
    assert "| elite_odl6 | routed and not matched | MISSING |" in capsys.readouterr().out
    assert yardstick.compare({"elite_opa4": failed, "elite_odl6": failed}, pin, None) == 0
    assert "all yardstick cases as pinned" in capsys.readouterr().out
    assert yardstick.compare({"elite_opa4": failed}, pin, {"elite_opa4"}) == 0


def test_the_states_of_a_results_root_are_read_from_the_one_run_of_each_case(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Three made-up cases, one per state; which case has which state is nowhere assumed."""
    archive_a_run(tmp_path, "case_a", "20261215-060000", 0, summary_line("yes", 0, 0))
    archive_a_run(tmp_path, "case_b", "20261215-060000", 1, summary_line("no", 0, 1))
    archive_a_run(tmp_path, "case_c", "20261215-060000", 1, summary_line("no"))
    # a run under another config label, as roots of before hold it, is not read
    archive_a_run(
        tmp_path, "case_c", "20261215-060009", 0, summary_line("yes", 0, 0), config="routed"
    )

    rows = yardstick.rows_of(tmp_path)

    assert {case: row["state"] for case, row in rows.items()} == {
        "case_a": "matched",
        "case_b": "routed and not matched",
        "case_c": "not routed",
    }
    assert (rows["case_b"]["plm_groups"], rows["case_b"]["plm_over_tolerance"]) == (0, 1)
    pin = {case: yardstick.pinned(row) for case, row in rows.items()}
    assert all("routed_rc" not in entry for entry in pin.values())
    assert yardstick.compare(rows, pin, None) == 0
    # the same cases after a change of the matching: b matches, the pin is written again,
    # and nothing else has to change
    archive_a_run(tmp_path, "case_b", "20261215-070000", 0, summary_line("yes", 0, 0))
    moved = yardstick.rows_of(tmp_path)
    assert moved["case_b"]["state"] == "matched"
    assert yardstick.compare(moved, pin, None) == 1
    assert "state routed and not matched->matched" in capsys.readouterr().out
    assert yardstick.compare(moved, {c: yardstick.pinned(r) for c, r in moved.items()}, None) == 0


def test_a_new_run_without_a_log_does_not_leave_the_older_run_as_the_state(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """A root that is used again: the newest archive of a case is read, with or without a log."""
    archive_a_run(tmp_path, "case_a", "20261215-060000", 0, summary_line("yes", 0, 0))
    assert yardstick.rows_of(tmp_path)["case_a"]["state"] == "matched"
    pin = {"case_a": yardstick.pinned(yardstick.rows_of(tmp_path)["case_a"])}

    archive_a_run(tmp_path, "case_a", "20261215-070000", None, None)

    rows = yardstick.rows_of(tmp_path)
    assert rows["case_a"]["state"] is None
    assert yardstick.compare(rows, pin, None) == 1
    assert "| case_a | matched | NO STATE" in capsys.readouterr().out


def _runner_beside(tmp_path: Path, archiver: str) -> Path:
    """`plm_yardstick.sh` in a made-up tree whose `run_and_archive.sh` is `archiver`."""
    scripts = tmp_path / "tree" / "scripts" / "results"
    scripts.mkdir(parents=True)
    shutil.copy(RESULTS / "plm_yardstick.sh", scripts / "plm_yardstick.sh")
    (scripts / "run_and_archive.sh").write_text("#!/bin/bash\n" + archiver)
    (scripts / "run_and_archive.sh").chmod(0o755)
    return scripts / "plm_yardstick.sh"


def test_the_runner_says_so_when_a_run_leaves_no_log_in_a_root_that_holds_an_older_one(
    tmp_path: Path,
) -> None:
    """Review of the yardstick table: the older run of a case must not stand for the new one."""
    root = tmp_path / "root"
    archive_a_run(root, "elite_opa4", "20261215-060000", 0, summary_line("yes", 0, 0))
    env = {"RESULTS_ROOT": str(root), "PATH": "/usr/bin:/bin"}

    # the archiver makes nothing: the newest log is the one of the older run
    silent = subprocess.run(
        [str(_runner_beside(tmp_path / "a", "exit 0\n")), "elite_opa4"],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    # the archiver makes its directory and no log
    no_log = subprocess.run(
        [
            str(_runner_beside(tmp_path / "b", 'mkdir -p "$RESULTS_ROOT/$2/$1/20261215-070000"\n')),
            "elite_opa4",
        ],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    # the archiver writes a log: nothing to say
    with_log = subprocess.run(
        [
            str(
                _runner_beside(
                    tmp_path / "c",
                    'out="$RESULTS_ROOT/$2/$1/20261215-080000"; mkdir -p "$out"\n'
                    'echo "SUMMARY benchmark=$2 ok=no" > "$out/run.log"; echo "rc=1 wall=1s"\n',
                )
            ),
            "elite_opa4",
        ],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )

    said = (root / "reproduce.txt").read_text()
    assert (silent.returncode, no_log.returncode, with_log.returncode) == (1, 1, 0)
    assert said.count("NO LOG OF THIS RUN") == 2
    assert "plm elite_opa4 | rc=1 wall=1s" in said
    assert not list(root.glob(".before_*"))
    assert not (root / "elite_opa4" / "routed").exists()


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
        assert not [key for key in entry if key.startswith("routed_")]
        # the pinned state is the one the pinned fields of the run read as
        assert yardstick.state_of(entry) == entry["state"]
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
    from photonic_router.run_arguments import load_benchmark_defaults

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
    from photonic_router.run_arguments import load_benchmark_defaults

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
    """Routes the nine, each once."""
    gate = subprocess.run(
        [str(RESULTS / "plm_yardstick_gate.sh")], capture_output=True, text=True, check=False
    )

    assert "all yardstick cases as pinned" in gate.stdout, gate.stdout[-3000:] + gate.stderr[-2000:]
    assert gate.returncode == 0
