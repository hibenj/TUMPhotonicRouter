"""What a run found out about its layout, as data (`photonic_router.ui.result_data`)."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import photonic_router
import pytest
from photonic_router.ui import child
from photonic_router.ui.circuit_data import circuit_data
from photonic_router.ui.result_data import ends_of, report_file_of, result_data
from photonic_router.verify.gds_lengths import GdsFileView, net_ends_of_schematic

from tests.test_route_file import _CIRCUIT
from tests.test_ui_routes_data import _written

_NETS = [
    {"name": "n_a_to_b", "from": "a,o2", "to": "b,o1"},
    {"name": "n_c_to_d", "from": "c,o2", "to": "d,o1"},
]
#: a report of the file check as a run writes it, with every part the page shows
_REPORT = {
    "connectivity": {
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
        "groups": [
            {
                "name": "combiner",
                "kind": "group",
                "spread_um": 0.00449,
                "between": "n_a_to_b at 205.7 um and n_c_to_d at 205.704 um",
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


def _report_beside(gds: Path, report: object = _REPORT, name: str = "mine") -> Path:
    """Write `report` where the run `name` that wrote `gds` writes its report, after the layout."""
    file = report_file_of(gds, name)
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(report if isinstance(report, str) else json.dumps(report))
    return file


def test_the_report_is_looked_for_beside_the_layout_under_the_name_of_the_run(tmp_path):
    assert (
        report_file_of(tmp_path / "out" / "routed_Mine.gds", "Mine")
        == tmp_path / "out" / "verification" / "mine_gds_verification.json"
    )


def test_the_ends_of_a_net_are_its_two_ports_and_a_net_without_them_is_left_out():
    ends, left_out = ends_of(
        [
            *_NETS,
            {"name": "bare", "from": "a", "to": "b,o1"},
            {"name": "n_a_to_b", "from": "x,o1", "to": "y,o1"},  # a second net of the name
        ]
    )

    assert ends == {"n_a_to_b": (("a", "o2"), ("b", "o1")), "n_c_to_d": (("c", "o2"), ("d", "o1"))}
    assert left_out == ["bare", "n_a_to_b"]


def test_crossings_connection_findings_and_groups_are_read_from_the_report(tmp_path):
    gds = _written(tmp_path)
    _report_beside(gds)

    found = result_data(gds, "mine", _NETS)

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
    assert [(group["name"], group["kind"], group["spread_um"]) for group in found["groups"]] == [
        ("combiner", "group", 0.004),
        ("output_arrivals", "outputs", 3.25),
    ]
    assert [group["within_tolerance"] for group in found["groups"]] == [True, False]
    assert found["notes"] == [] and found["checked"] is True
    json.dumps(found)  # plain data


def test_a_net_the_report_says_nothing_of_is_not_called_unconnected(tmp_path):
    """Second review round of 259, point 9: unknown stays unknown, it is no finding."""
    gds = _written(tmp_path)
    _report_beside(
        gds,
        {
            "connectivity": {
                "nets": [{"net": "n_a_to_b"}, {"net": "n_c_to_d", "connected": "no"}],
                "findings": [],
            }
        },
    )

    found = result_data(gds, "mine", _NETS)

    assert [row["connected"] for row in found["nets"]] == [None, None]


def test_the_findings_of_a_report_are_given_for_a_circuit_no_net_of_which_is_measured(tmp_path):
    """The page lists findings by `checked`, not by what a net row says."""
    gds = _written(tmp_path)
    _report_beside(gds)

    found = result_data(gds, "mine", [])

    assert found["nets"] == [] and found["checked"] is True and len(found["findings"]) == 2


def test_a_report_without_lengths_has_no_groups(tmp_path):
    """A run without matching writes the check of the circuit only."""
    gds = _written(tmp_path)
    _report_beside(gds, {"connectivity": _REPORT["connectivity"]})

    found = result_data(gds, "mine", _NETS)

    assert found["groups"] == [] and len(found["findings"]) == 2 and found["notes"] == []


def test_a_report_older_than_the_layout_is_of_an_earlier_run_and_is_said_not_shown(tmp_path):
    gds = _written(tmp_path)
    report = _report_beside(gds)
    written = gds.stat().st_mtime_ns
    os.utime(report, ns=(written - 1_000_000_000, written - 1_000_000_000))

    found = result_data(gds, "mine", _NETS)

    assert found["findings"] == [] and found["groups"] == [] and found["checked"] is False
    assert all(row["crossings"] is None and row["connected"] is None for row in found["nets"])
    (note,) = found["notes"]
    assert "older than the layout" in note and str(report) in note


@pytest.mark.parametrize(
    ("report", "said"),
    [
        (None, "wrote no report"),
        ("{ no json", "cannot be read"),
        ("[1, 2]", "is not a table"),
    ],
)
def test_a_report_that_is_not_there_or_is_none_is_said(tmp_path, report, said):
    gds = _written(tmp_path)
    if report is not None:
        _report_beside(gds, report)

    found = result_data(gds, "mine", _NETS)

    assert [row["net"] for row in found["nets"]] == ["n_a_to_b", "n_c_to_d"]
    assert all(row["crossings"] is None for row in found["nets"])
    (note,) = found["notes"]
    assert said in note


def test_a_report_with_parts_of_another_shape_gives_what_it_has(tmp_path):
    gds = _written(tmp_path)
    _report_beside(
        gds,
        {
            "connectivity": {
                "crossings": [],
                "nets": "none",
                "findings": [{"kind": "not_checked"}],
            },
            "lengths": {"groups": [{"name": "g"}]},
        },
    )

    found = result_data(gds, "mine", _NETS)

    assert found["findings"] == [{"kind": "not_checked", "text": "", "nets": [], "at": None}]
    (group,) = found["groups"]
    assert group["spread_um"] is None and group["within_tolerance"] is None
    assert all(row["crossings"] == 0 and row["connected"] is None for row in found["nets"])


def test_a_layout_that_cannot_be_measured_is_said_and_the_report_is_still_shown(tmp_path):
    gds = tmp_path / "routed.gds"
    gds.write_text("no layout")
    _report_beside(gds)

    found = result_data(gds, "mine", _NETS)

    assert found["measure"] == ""
    (note,) = found["notes"]
    assert "the lengths cannot be measured" in note
    by_net = {row["net"]: row for row in found["nets"]}
    assert by_net["n_a_to_b"]["length_um"] is None and by_net["n_a_to_b"]["crossings"] == 2
    assert len(found["findings"]) == 2


def test_a_net_whose_ports_the_file_lacks_has_no_length_and_the_reason(tmp_path):
    """The layout of the test holds centre lines and no component: no port of a net is in it."""
    found = result_data(_written(tmp_path), "mine", _NETS)

    row = found["nets"][0]
    assert row["length_um"] is None and row["pieces"] == 0 and row["pieces_um"] is None
    assert row["why"]
    assert found["measure"] == "path"


@pytest.fixture(scope="module")
def routed(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """The small circuit of the tests, routed once: the directory it was routed in."""
    directory = tmp_path_factory.mktemp("routed")
    before = Path.cwd()
    os.chdir(directory)
    try:
        Path("mine.py").write_text(_CIRCUIT)
        photonic_router.route_file("mine.py")
    finally:
        os.chdir(before)
    return directory


@pytest.mark.e2e
def test_a_routed_net_has_the_length_the_command_lengths_measures(routed):
    gds = routed / "build" / "routed_mine.gds"
    circuit = photonic_router.read_circuit(str(routed / "mine.py"))

    found = result_data(gds, "mine", circuit_data(circuit)["nets"])

    (row,) = found["nets"]
    measured = GdsFileView.read(gds).net_lengths(net_ends_of_schematic(circuit.schematic))["n0"]
    assert measured.length_um is not None
    assert row["length_um"] == round(measured.length_um, 3)
    # from a,o2 at (20, 0) to b,o1 at (120, 60): no route is shorter than the straight line
    assert row["length_um"] >= math.hypot(100, 60)
    assert (row["pieces"], row["pieces_um"], row["why"]) == (0, None, "")
    # the report the run wrote beside its layout is taken: it is not older than the layout
    assert (row["crossings"], row["connected"]) == (0, True)
    assert found["findings"] == [] and found["groups"] == [] and found["notes"] == []
    assert found["measure"] == "path"


@pytest.mark.e2e
def test_a_net_through_a_crossing_grid_has_no_length_and_the_sum_of_its_pieces(tmp_path):
    """`benes_4x4_flat` with `tiles`, as the page runs it: 4 of its 40 nets are drawn in pieces.

    (A standard run of it places its two crossings itself and draws every net as one line.)
    """
    result = child.result_of(
        "benes_4x4_flat", ["--configuration=tiles", f"--output-dir={tmp_path}"]
    )
    gds = result.gds_file
    assert gds is not None
    circuit = photonic_router.read_circuit("benes_4x4_flat")

    found = result_data(gds, "benes_4x4_flat", circuit_data(circuit)["nets"])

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
