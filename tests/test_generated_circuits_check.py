"""The check over generated circuits: how an end is read, and what turns it red."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import gdsfactory
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]

_NO_ROUTE = (
    "error: No route found for n0: a,o1 -> b,o1. source=(16, 25, 0), target=(134, 25, 0), "
    "allow_45_degree_turns=True. error=No route found"
)


def _load_check() -> ModuleType:
    name = "generated_circuits_check"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, REPO_ROOT / "scripts" / f"{name}.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # the dataclasses of the script look their module up by name
    spec.loader.exec_module(module)
    return module


check = _load_check()
Case, End, Pinned = check.Case, check.End, check.Pinned


def test_a_run_is_routed_with_exit_code_zero_and_ok_yes() -> None:
    assert check.end_of_run(0, "x\nSUMMARY benchmark=a ok=yes nets=1\n", "").routed
    contradiction = check.end_of_run(0, "SUMMARY benchmark=a ok=no nets=1\n", "")
    assert not contradiction.routed
    assert contradiction.says == "exit code 0 without ok=yes in the SUMMARY line"
    assert not check.end_of_run(0, "", "").routed


def test_a_failure_is_its_exit_code_and_its_error_line_without_the_numbers() -> None:
    end = check.end_of_run(3, "SUMMARY benchmark=a ok=no\n", f"a warning\n{_NO_ROUTE}\n")

    assert end == End(3, _NO_ROUTE)
    # another net or another cell is another end: a pinned failure cannot get worse unseen
    assert check.end_of_run(3, "", _NO_ROUTE.replace("n0", "n1")) != end
    assert check.end_of_run(3, "", _NO_ROUTE.replace("134, 25", "134, 26")) != end


def test_only_numbers_with_a_fraction_are_left_out_of_an_end() -> None:
    line = (
        "error: Photonic geometry verification failed before GDS write: 2 error(s). "
        "waveguide_obstacle_overlap n2: on instance c1. (area={area}, bbox=(3.894, 26.058))"
    )
    end = check.end_of_run(1, "", line.format(area="0.34503000000000006"))

    assert end.says == line.format(area="#").replace("3.894, 26.058", "#, #")
    assert check.end_of_run(1, "", line.format(area="0.34503")) == end
    assert check.end_of_run(1, "", line.format(area="0.3").replace("2 error", "3 error")) != end
    long_line = "error: " + "x" * 400 + " 5 net(s) still unrouted"
    assert check.end_of_run(3, "", long_line).says == long_line


def test_a_defect_is_read_from_the_line_after_the_traceback() -> None:
    stderr = "Traceback (most recent call last):\n  File x\ninternal error: KeyError: 'n4'\n"

    assert check.end_of_run(70, "", stderr) == End(70, "internal error: KeyError: 'n4'")


def test_two_crashes_without_an_error_line_are_two_ends() -> None:
    killed = check.end_of_run(-9, "", "a warning\nKilled\n\n")

    assert killed == End(-9, "no error line; last: Killed")
    assert check.end_of_run(1, "", "Segmentation fault\n").says != killed.says
    assert check.end_of_run(1, "", "") == End(1, "no error line; last: ")


def test_the_check_is_green_while_every_case_ends_as_pinned() -> None:
    failure = End(3, "error: No route found")
    pinned = {Case("random", 0): Pinned(End(0)), Case("edge", 1): Pinned(failure, 180)}

    assert check.compare(pinned, {Case("random", 0): End(0), Case("edge", 1): failure}) == []


def test_each_departure_from_the_pin_is_named() -> None:
    failure = End(3, "error: No route found")
    pinned = {
        Case("random", 0): Pinned(End(0)),
        Case("edge", 1): Pinned(failure, 180),
        Case("edge", 2): Pinned(failure, 180),
        Case("edge", 3): Pinned(failure, None),
    }
    ends = {
        Case("random", 0): failure,
        Case("edge", 1): End(0),
        Case("edge", 2): End(70, "internal error: KeyError: 'n#'"),
        Case("edge", 3): failure,
    }

    assert check.compare(pinned, ends) == [
        "random-0: new failure, exit code 3: error: No route found",
        "edge-1: routes now, pinned as a failure of issue 180",
        (
            "edge-2: fails in another way, exit code 70: internal error: KeyError: 'n#' "
            "(pinned: 3: error: No route found)"
        ),
        "edge-3: a pinned failure without an issue",
    ]


def test_an_update_keeps_the_issue_of_a_failure_that_did_not_change() -> None:
    failure = End(3, "error: No route found")
    pinned = {Case("edge", 1): Pinned(failure, 180), Case("edge", 2): Pinned(failure, 180)}
    other = End(1, "error: refused")

    assert check.updated(pinned, {Case("edge", 1): failure, Case("edge", 2): other}) == {
        Case("edge", 1): Pinned(failure, 180),
        Case("edge", 2): Pinned(other, None),
    }


def test_the_pin_is_read_as_it_was_written(tmp_path: Path) -> None:
    pinned = {
        Case("random", 12): Pinned(End(0)),
        Case("random", 3): Pinned(End(0)),
        Case("offset", 27): Pinned(End(3, 'error: "No route found"'), 236),
    }
    path = tmp_path / "pin.json"

    check.write_pin(pinned, path)

    assert check.read_pin(path) == pinned
    assert '"random": [3, 12]' in path.read_text(encoding="utf-8")
    assert check.made_with(path) == gdsfactory.__version__


@pytest.mark.parametrize("issue", ['"todo"', "0", "-3", "true", "2.5"])
def test_the_issue_of_a_pinned_failure_is_a_number_of_an_issue(tmp_path: Path, issue: str) -> None:
    path = tmp_path / "pin.json"
    path.write_text(
        '{"made_with": {"gdsfactory": "9"}, "routed": {}, "known_failures": '
        f'{{"edge-1": {{"exit_code": 3, "issue": {issue}, "says": "x"}}}}}}',
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="no number of an issue"):
        check.read_pin(path)


def test_a_case_in_both_lists_of_the_pin_is_refused(tmp_path: Path) -> None:
    path = tmp_path / "pin.json"
    path.write_text(
        '{"made_with": {"gdsfactory": "9"}, "routed": {"edge": [1]}, "known_failures": '
        '{"edge-1": {"exit_code": 3, "issue": 4, "says": "x"}}}',
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="edge-1 is pinned as routed and as a failure"):
        check.read_pin(path)


def test_every_pinned_failure_of_the_repository_names_its_issue() -> None:
    pinned = check.read_pin()

    assert sum(pin.end.routed for pin in pinned.values()) >= 30
    for case, pin in pinned.items():
        assert pin.end.routed or pin.issue, f"{case} is pinned as a failure without an issue"
        assert case.kind in check.KINDS
        assert pin.end.exit_code != check.TIMED_OUT
    assert {case.kind for case in pinned} == set(check.KINDS)


def test_a_run_without_a_result_in_time_is_not_pinned(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    late = End(check.TIMED_OUT, "no result after 120 s")
    monkeypatch.setattr(check, "route", lambda _case, _options: late)
    monkeypatch.setattr(check, "write_pin", lambda *_: pytest.fail("the pin was written"))

    assert check.main(["--update", "--jobs", "1"]) == 1
    assert "nothing pinned: no result within the time limit" in capsys.readouterr().out


def test_a_case_is_named_by_kind_and_seed() -> None:
    assert Case.from_name("tangled-17") == Case("tangled", 17)
    assert str(Case("offset", 27)) == "offset-27"
    for wrong in ("tangled", "nosuch-3", "random-x", "random--3"):
        with pytest.raises(ValueError, match="is no case"):
            Case.from_name(wrong)


def test_limits_are_set_by_name_on_the_command_line() -> None:
    limits = check.limits_from(["density=0.4", "max_nets=3", "rotations=0,180"])

    assert (limits.density, limits.max_nets, limits.rotations) == (0.4, 3, (0, 180))
    assert check.limits_from([]) == check.Limits()
    with pytest.raises(ValueError, match="no limit is named 'nosuch'"):
        check.limits_from(["nosuch=1"])


def test_the_pin_is_not_written_from_a_part_of_the_cases() -> None:
    for wrong in (
        ["--update", "--case", "random-1"],
        ["--limit", "density=0.4"],
        ["--keep", "x"],
        ["--kind", "edge"],
        ["--first-seed", "0"],
    ):
        with pytest.raises(SystemExit) as end:
            check.main(wrong)
        assert end.value.code == 2
