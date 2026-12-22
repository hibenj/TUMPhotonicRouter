"""What a run found out about its layout, as data (`photonic_router.ui.result_data`)."""

from __future__ import annotations

import json
import math
import os
import re
from pathlib import Path
from types import SimpleNamespace

import photonic_router
import pytest
from photonic_router.ui import child
from photonic_router.ui import result_data as module
from photonic_router.ui.result_data import report_file_of, result_data
from photonic_router.verify.gds_lengths import (
    GdsFileView,
    net_ends_of_schematic,
    report_net_lengths,
)

from tests.test_route_file import _CIRCUIT
from tests.test_ui_routes_data import _written


def circuit_of(*nets: tuple[str, str, str]) -> SimpleNamespace:
    """What `result_data` reads of a circuit: its nets by name and their two ends."""
    return SimpleNamespace(nets=[SimpleNamespace(name=name, p1=a, p2=b) for name, a, b in nets])


#: the circuit of the layout `_written` writes: two nets, of which the file has no port
_CIRCUIT_OF_TWO = circuit_of(("n_a_to_b", "a,o2", "b,o1"), ("n_c_to_d", "c,o2", "d,o1"))


def report_of(gds: Path, nets: int = 2) -> dict:
    """A report of the file check as a run writes it for `gds`, with every part the page shows."""
    return {
        "connectivity": {
            "summary": {"gds_file": str(gds), "nets": nets},
            "crossings": {
                "crossing_0001_3_7": ["n_a_to_b", "n_c_to_d"],
                "crossing_0002_3_9": ["n_a_to_b", "n_e_to_f"],
                # one net runs through it: a bend or a tile, no crossing
                "bend_17": ["n_c_to_d"],
            },
            "nets": [
                {"net": "n_a_to_b", "connected": True, "through": ["crossing_0001_3_7"]},
                {"net": "n_c_to_d", "connected": False, "through": []},
            ],
            "findings": [
                {
                    "kind": "meet_without_crossing",
                    "text": "n_a_to_b and n_c_to_d meet at (12.5, 40) without a crossing",
                    "nets": ["n_a_to_b", "n_c_to_d"],
                    "instances": [],
                    "at_um": [12.5, 40.00049],
                },
                {
                    "kind": "not_connected",
                    "text": "n_c_to_d: the file does not join c,o2 and d,o1",
                    "nets": ["n_c_to_d"],
                    "instances": [],
                    "at_um": None,
                },
            ],
        },
        "lengths": {
            "summary": {
                "gds_file": str(gds),
                # the matched groups, as the SUMMARY line counts them: the outputs are no group
                "groups": 1,
                "groups_over_tolerance": 1,
                "groups_declared_unmatched": 0,
                "spread_tolerance_um": 0.002,
                "spreads_judged": True,
            },
            "failures": ["outputs: the arrivals spread 3.250000 um, over the tolerance"],
            "groups": [
                {
                    "name": "combiner",
                    "kind": "group",
                    "spread_um": 0.0016,
                    "between": "n_a_to_b at 205.7 um and n_c_to_d at 205.7016 um",
                    "within_tolerance": True,
                    "declared_unmatched": False,
                },
                {
                    "name": "output_arrivals",
                    "kind": "outputs",
                    "spread_um": 3.25,
                    "between": "x and y",
                    "within_tolerance": False,
                    "declared_unmatched": False,
                },
            ],
        },
    }


def _report_beside(gds: Path, report: object = None, name: str = "mine") -> Path:
    """Write `report` (default `report_of(gds)`) where the run `name` that wrote `gds` writes it."""
    file = report_file_of(gds, name)
    file.parent.mkdir(parents=True, exist_ok=True)
    content = report_of(gds) if report is None else report
    file.write_text(content if isinstance(content, str) else json.dumps(content))
    return file


def test_the_report_is_looked_for_beside_the_layout_under_the_name_of_the_run(tmp_path):
    assert (
        report_file_of(tmp_path / "out" / "routed_Mine.gds", "Mine")
        == tmp_path / "out" / "verification" / "mine_gds_verification.json"
    )


def test_crossings_connection_and_findings_are_read_from_the_report(tmp_path):
    gds = _written(tmp_path)
    _report_beside(gds)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    by_net = {row["net"]: row for row in found["nets"]}
    # an instance two nets run through is a crossing of both; one a single net runs through is none
    assert (by_net["n_a_to_b"]["crossings"], by_net["n_c_to_d"]["crossings"]) == (2, 1)
    assert (by_net["n_a_to_b"]["connected"], by_net["n_c_to_d"]["connected"]) == (True, False)
    assert found["findings"] == [
        {
            "kind": "meet_without_crossing",
            "text": "n_a_to_b and n_c_to_d meet at (12.5, 40) without a crossing",
            "nets": ["n_a_to_b", "n_c_to_d"],
            "at": [12.5, 40.0],
        },
        {
            "kind": "not_connected",
            "text": "n_c_to_d: the file does not join c,o2 and d,o1",
            "nets": ["n_c_to_d"],
            "at": None,
        },
    ]
    assert found["notes"] == [] and found["circuit_checked"] is True
    json.dumps(found, allow_nan=False)  # plain data, strict JSON


def test_the_check_of_the_lengths_is_given_with_its_failures_and_the_counts_of_the_run(tmp_path):
    """Review of 259, points 1 and 3: the failures are listed, the counts are the report's own."""
    gds = _written(tmp_path)
    _report_beside(gds)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["lengths"] == {
        "failures": ["outputs: the arrivals spread 3.250000 um, over the tolerance"],
        "groups": 1,  # two rows, one of them the outputs: the run counts one group
        "over_tolerance": 1,
        "declared_unmatched": 0,
        "tolerance_um": 0.002,
        "judged": True,
    }
    # a spread is read against 2 nm: it is not rounded to a nanometre
    assert [(group["name"], group["spread_um"]) for group in found["groups"]] == [
        ("combiner", 0.0016),
        ("output_arrivals", 3.25),
    ]
    assert [group["within_tolerance"] for group in found["groups"]] == [True, False]


def test_spreads_the_check_did_not_judge_have_no_verdict(tmp_path):
    """A file measured from its sides: the check writes `within_tolerance: true` and judged nothing."""
    gds = _written(tmp_path)
    report = report_of(gds)
    report["lengths"]["summary"]["spreads_judged"] = False
    _report_beside(gds, report)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["lengths"] is not None and found["lengths"]["judged"] is False
    assert [group["within_tolerance"] for group in found["groups"]] == [None, None]


def test_a_report_without_lengths_has_no_check_of_them(tmp_path):
    """A run without matching writes the check of the circuit only."""
    gds = _written(tmp_path)
    report = report_of(gds)
    del report["lengths"]
    _report_beside(gds, report)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["lengths"] is None and found["groups"] == []
    assert len(found["findings"]) == 2 and found["notes"] == []


def test_without_the_part_about_the_circuit_crossings_and_connection_are_unknown(tmp_path):
    """Review of 259, point 5: a run stopped for debugging with matching writes `lengths` alone."""
    gds = _written(tmp_path)
    report = report_of(gds)
    del report["connectivity"]
    _report_beside(gds, report)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["circuit_checked"] is False and found["findings"] == []
    assert all(row["crossings"] is None and row["connected"] is None for row in found["nets"])
    assert found["lengths"] is not None and len(found["lengths"]["failures"]) == 1


def test_a_check_that_was_not_made_is_its_finding_and_says_nothing_of_a_net(tmp_path):
    gds = _written(tmp_path)
    report = report_of(gds)
    report["connectivity"].update(
        summary={"gds_file": str(gds), "nets": 0},
        crossings={},
        nets=[],
        findings=[{"kind": "not_checked", "text": "the given file cannot be read", "nets": []}],
    )
    _report_beside(gds, report)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert [finding["kind"] for finding in found["findings"]] == ["not_checked"]
    assert all(row["crossings"] is None and row["connected"] is None for row in found["nets"])


def test_a_report_of_another_circuit_is_said_and_not_shown(tmp_path):
    gds = _written(tmp_path)
    _report_beside(gds, report_of(gds, nets=7))

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["circuit_checked"] is False and found["findings"] == []
    assert all(row["crossings"] is None for row in found["nets"])
    assert any("counts 7 nets and the circuit has 2" in note for note in found["notes"])


def test_a_part_of_another_layout_or_of_none_is_said_and_not_shown(tmp_path):
    gds = _written(tmp_path)
    report = report_of(gds)
    report["connectivity"]["summary"]["gds_file"] = str(tmp_path / "elsewhere" / "routed.gds")
    del report["lengths"]["summary"]
    _report_beside(gds, report)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["circuit_checked"] is False and found["lengths"] is None
    assert found["findings"] == [] and found["groups"] == []
    first, second = found["notes"]
    assert "`connectivity`" in first and "is of another layout" in first
    assert "`lengths`" in second and "does not say which layout" in second


def test_a_part_that_names_what_is_no_path_is_of_another_layout(tmp_path):
    """Review by Claude of 259, round 3, question 9: a NUL in the name ends nothing."""
    gds = _written(tmp_path)
    report = report_of(gds)
    report["connectivity"]["summary"]["gds_file"] = "routed\x00.gds"
    _report_beside(gds, report)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["circuit_checked"] is False and found["lengths"] is not None
    (note,) = found["notes"]
    assert "`connectivity`" in note and "is of another layout" in note
    json.dumps(found, allow_nan=False)


def test_a_layout_named_another_way_in_the_report_is_the_same_layout(tmp_path, monkeypatch):
    """A run names its layout as it was given its output directory: relative to where it runs."""
    gds = _written(tmp_path)
    report = report_of(gds)
    report["connectivity"]["summary"]["gds_file"] = "routed.gds"
    _report_beside(gds, report)
    monkeypatch.chdir(tmp_path)

    assert result_data(gds, "mine", _CIRCUIT_OF_TWO)["circuit_checked"] is True


def _aged(report: Path, gds: Path, by_ns: int) -> None:
    written = gds.stat().st_mtime_ns
    os.utime(report, ns=(written - by_ns, written - by_ns))


def test_a_report_older_than_the_layout_is_of_an_earlier_run_and_is_said_not_shown(tmp_path):
    gds = _written(tmp_path)
    report = _report_beside(gds)
    _aged(report, gds, 1_000_000_000)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["findings"] == [] and found["groups"] == [] and found["lengths"] is None
    assert found["circuit_checked"] is False
    assert all(row["crossings"] is None and row["connected"] is None for row in found["nets"])
    (note,) = found["notes"]
    assert "no report of the file check belongs to this layout" in note and str(report) in note


def test_a_report_of_the_time_of_the_layout_is_taken_and_one_a_nanosecond_older_is_not(tmp_path):
    """Review of 259, point 9: the rule at its edge."""
    gds = _written(tmp_path)
    report = _report_beside(gds)

    _aged(report, gds, 0)
    assert result_data(gds, "mine", _CIRCUIT_OF_TWO)["circuit_checked"] is True
    _aged(report, gds, 1)
    if report.stat().st_mtime_ns == gds.stat().st_mtime_ns:
        pytest.skip("this file system does not keep a nanosecond")
    assert result_data(gds, "mine", _CIRCUIT_OF_TWO)["circuit_checked"] is False


@pytest.mark.parametrize(
    ("report", "said"),
    [
        (None, "wrote no report"),
        ("{ no json", "cannot be read"),
        ("[1, 2]", "is not a table"),
        # as deep as no reader follows: an error of the reader, not of the server
        ("[" * 100_000 + "]" * 100_000, "cannot be read"),
    ],
)
def test_a_report_that_is_not_there_or_is_none_is_said_and_the_nets_stay(tmp_path, report, said):
    gds = _written(tmp_path)
    if report is not None:
        _report_beside(gds, report)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert [row["net"] for row in found["nets"]] == ["n_a_to_b", "n_c_to_d"]
    assert found["measure"] == "path"  # the file was measured: that needs no report
    assert all(row["crossings"] is None for row in found["nets"])
    (note,) = found["notes"]
    assert said in note and len(note) < 600


def test_a_report_larger_than_is_read_is_said(tmp_path, monkeypatch):
    gds = _written(tmp_path)
    _report_beside(gds)
    monkeypatch.setattr(module, "MAX_REPORT_BYTES", 100)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    (note,) = found["notes"]
    assert "more than the 100 that are read" in note and found["circuit_checked"] is False


def test_numbers_json_does_not_know_are_no_numbers_of_the_page(tmp_path):
    """Review of 259, point 6: `NaN`, `Infinity` and a number no float holds end nothing."""
    gds = _written(tmp_path)
    text = json.dumps(report_of(gds))
    text = text.replace("0.0016", "NaN").replace(
        "[12.5, 40.00049]", "[Infinity, 1" + "0" * 400 + "]"
    )
    text = text.replace('"spread_tolerance_um": 0.002', '"spread_tolerance_um": -Infinity')
    assert "NaN" in text and "Infinity, 1000" in text and "-Infinity" in text
    _report_beside(gds, text)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["groups"][0]["spread_um"] is None
    assert found["findings"][0]["at"] is None and found["findings"][0]["kind"]
    assert found["lengths"] is not None and found["lengths"]["tolerance_um"] is None
    json.dumps(found, allow_nan=False)


def test_a_report_with_parts_of_another_shape_gives_what_it_has(tmp_path):
    gds = _written(tmp_path)
    _report_beside(
        gds,
        {
            "connectivity": {
                "summary": {"gds_file": str(gds), "nets": 2},
                "crossings": [],
                "nets": "none",
                "findings": [{"kind": "amiss"}, "no table"],
            },
            "lengths": {
                "summary": {"gds_file": str(gds), "groups": "many", "spreads_judged": "yes"},
                "failures": "none",
                "groups": [{"name": "g"}],
            },
        },
    )

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["findings"] == [{"kind": "amiss", "text": "", "nets": [], "at": None}]
    (group,) = found["groups"]
    assert group["spread_um"] is None and group["within_tolerance"] is None
    assert found["lengths"] == {
        "failures": [],
        "groups": None,
        "over_tolerance": None,
        "declared_unmatched": None,
        "tolerance_um": None,
        "judged": False,
    }
    assert all(row["crossings"] == 0 and row["connected"] is None for row in found["nets"])


def test_a_net_the_report_says_nothing_of_is_not_called_unconnected(tmp_path):
    """First review of 259, point 9: unknown stays unknown, it is no finding."""
    gds = _written(tmp_path)
    report = report_of(gds)
    report["connectivity"]["nets"] = [{"net": "n_a_to_b"}, {"net": "n_c_to_d", "connected": "no"}]
    _report_beside(gds, report)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert [row["connected"] for row in found["nets"]] == [None, None]


def test_a_layout_that_cannot_be_measured_is_said_and_the_report_is_still_shown(tmp_path):
    gds = tmp_path / "routed.gds"
    gds.write_text("no layout")
    _report_beside(gds)

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    assert found["measure"] == "" and found["total_um"] is None
    (note,) = found["notes"]
    assert "the lengths cannot be measured" in note
    by_net = {row["net"]: row for row in found["nets"]}
    assert by_net["n_a_to_b"]["length_um"] is None and by_net["n_a_to_b"]["crossings"] == 2
    assert len(found["findings"]) == 2


def test_a_layout_that_is_gone_is_said_as_that(tmp_path):
    """Review of 259, point 8: not as a run that wrote no report."""
    gds = _written(tmp_path)
    _report_beside(gds)
    gds.unlink()

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    measuring, belonging = found["notes"]
    assert "the lengths cannot be measured" in measuring
    assert "the layout is not there any more" in belonging
    assert "wrote no report" not in belonging and found["circuit_checked"] is False


def test_a_net_whose_ports_the_file_lacks_has_no_length_and_the_reason(tmp_path):
    """The layout of the test holds centre lines and no component: no port of a net is in it."""
    found = result_data(_written(tmp_path), "mine", _CIRCUIT_OF_TWO)

    row = found["nets"][0]
    assert row["length_um"] is None and row["pieces"] == 0 and row["pieces_um"] is None
    assert row["why"]
    assert found["measure"] == "path" and found["total_um"] == 0.0


def test_a_circuit_whose_nets_cannot_be_named_says_nothing_per_net(tmp_path):
    gds = _written(tmp_path)
    _report_beside(gds)
    unnamed = circuit_of(("", "a,o2", "b,o1"))

    found = result_data(gds, "mine", unnamed)

    assert found["nets"] == [] and found["total_um"] is None
    assert "the nets of the circuit cannot be named" in found["notes"][0]
    # the report counts two nets and no net is known: it is not shown as this circuit's
    assert found["circuit_checked"] is False


def test_a_given_gds_that_cannot_be_read_is_said_and_the_file_is_still_measured(tmp_path):
    gds = _written(tmp_path)
    given = tmp_path / "given.gds"
    given.write_text("no layout")

    found = result_data(gds, "mine", _CIRCUIT_OF_TWO, given)

    assert "what the given GDS draws itself is not known" in found["notes"][0]
    assert found["measure"] == "path"


def test_what_was_found_is_written_as_strict_json_whole_or_not_at_all(tmp_path):
    gds = _written(tmp_path)
    _report_beside(gds)
    found = result_data(gds, "mine", _CIRCUIT_OF_TWO)

    child.write_found(found, tmp_path / "found.json")

    assert json.loads((tmp_path / "found.json").read_text()) == found
    assert not (tmp_path / "found.json.part").exists()
    with pytest.raises(ValueError, match="Out of range float"):
        child.write_found({**found, "total_um": math.nan}, tmp_path / "other.json")
    assert not (tmp_path / "other.json").exists()


@pytest.fixture(scope="module")
def routed(tmp_path_factory: pytest.TempPathFactory) -> tuple[Path, object]:
    """The small circuit of the tests, routed once as the page routes it: its directory and result."""
    directory = tmp_path_factory.mktemp("routed")
    before = Path.cwd()
    os.chdir(directory)
    try:
        Path("mine.py").write_text(_CIRCUIT)
        result = child.result_of("mine.py", [])
        found = child.found_by(result, "mine.py")
    finally:
        os.chdir(before)
    return directory, found


@pytest.mark.e2e
def test_a_routed_net_has_the_length_the_command_lengths_measures(routed):
    directory, found = routed
    gds = directory / "build" / "routed_mine.gds"
    circuit = photonic_router.read_circuit(str(directory / "mine.py"))

    (row,) = found["nets"]
    measured = GdsFileView.read(gds).net_lengths(net_ends_of_schematic(circuit.schematic))["n0"]
    assert measured.length_um is not None
    assert row["length_um"] == round(measured.length_um, 3)
    # from a,o2 at (20, 0) to b,o1 at (120, 60): no route is shorter than the straight line
    assert row["length_um"] >= math.hypot(100, 60)
    assert (row["pieces"], row["pieces_um"], row["why"]) == (0, None, "")
    # the report the run wrote beside its layout is taken: it names this layout and is not older
    assert (row["crossings"], row["connected"]) == (0, True)
    assert found["circuit_checked"] is True and found["findings"] == []
    assert found["lengths"] is None and found["groups"] == [] and found["notes"] == []
    assert found["measure"] == "path" and found["total_um"] == row["length_um"]


@pytest.mark.e2e
def test_a_run_without_a_layout_found_nothing(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)

    result = child.result_of("not_there.py", [])

    assert result.gds_file is None and child.found_by(result, "not_there.py") is None


@pytest.mark.e2e
def test_a_net_through_a_crossing_grid_has_no_length_and_no_piece_is_in_the_sum(tmp_path, capsys):
    """`benes_4x4_flat` with `tiles`, as the page runs it: 4 of its 40 nets are drawn in pieces.

    (A standard run of it places its two crossings itself and draws every net as one line.)
    Review of 259, point 4: the sum is the one the command `lengths` prints, to its digits.
    """
    result = child.result_of(
        "benes_4x4_flat", ["--configuration=tiles", f"--output-dir={tmp_path}"]
    )
    assert result.gds_file is not None

    found = child.found_by(result, "benes_4x4_flat")

    assert found is not None
    in_pieces = [row for row in found["nets"] if row["pieces"]]
    whole = [row for row in found["nets"] if row["length_um"] is not None]
    assert (len(found["nets"]), len(whole), len(in_pieces)) == (40, 36, 4)
    for row in in_pieces:
        assert row["length_um"] is None and row["pieces"] == 2
        assert row["pieces_um"] is not None and row["pieces_um"] > 0
        assert "through a crossing grid" in row["why"]
        assert row["crossings"] == 1 and row["connected"] is True
    assert sum(row["crossings"] for row in found["nets"]) == 4  # two crossings, two nets each
    assert found["findings"] == [] and found["notes"] == []
    capsys.readouterr()
    report_net_lengths("benes_4x4_flat", result.gds_file)
    (printed,) = re.findall(r" total_um=(\S+) ", capsys.readouterr().out)
    assert f"{found['total_um']:.3f}" == printed
    # the pieces of the four nets are 2,506 um more: they are not in it
    assert sum(row["pieces_um"] for row in in_pieces) > 1000


@pytest.mark.e2e
def test_the_process_of_a_run_writes_what_it_found_beside_its_result(tmp_path, monkeypatch):
    """`child.main` as the server starts it, without the watch on its parent."""
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    monkeypatch.setattr(child, "end_with_the_parent", lambda parent: None)
    order: list[str] = []
    real_found, real_result = child.write_found, child.write_whole
    monkeypatch.setattr(
        child, "write_found", lambda found, file: (order.append("found"), real_found(found, file))
    )
    monkeypatch.setattr(
        child,
        "write_whole",
        lambda result, file: (order.append("result"), real_result(result, file)),
    )
    (tmp_path / "run").mkdir()

    code = child.main(["1", str(tmp_path / "run" / "result.pickle"), "mine.py"])

    assert code == 0
    # the result says "ended": what was found is there before it
    assert order == ["found", "result"]
    found = json.loads((tmp_path / "run" / "found.json").read_text())
    assert [row["net"] for row in found["nets"]] == ["n0"] and found["circuit_checked"] is True
