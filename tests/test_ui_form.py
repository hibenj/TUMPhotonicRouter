"""The settings the page offers (`photonic_router.ui.form`)."""

from __future__ import annotations

import re
from pathlib import Path

import pytest
from photonic_router.run_arguments import (
    build_arg_parser,
    configuration_flags,
    configurations,
    run_settings,
)
from photonic_router.ui import form
from photonic_router.ui.form import FLAGS_OF_THE_PAGE, arguments_of, form_fields, form_for

from tests.test_route_file import _CIRCUIT


def test_every_setting_of_the_page_is_a_flag_of_the_command_line_described_from_its_parser():
    fields = {field["flag"]: field for field in form_fields()}

    assert list(fields) == [flag for _group, flag in FLAGS_OF_THE_PAGE]
    assert fields["bend-radius-um"] == {
        "flag": "bend-radius-um",
        "group": "technology",
        "kind": "number",
        "default": "5.0",
        "toml": False,
        "choices": [],
        "help": fields["bend-radius-um"]["help"],
    }
    assert fields["bend-radius-um"]["help"].startswith("Minimum optical waveguide bend radius")
    assert (fields["crossings"]["kind"], fields["crossings"]["default"]) == ("yes_no", "")
    assert fields["include-heater-obstacles"]["default"] == "true"
    assert fields["electrical-pad-side"]["choices"] == ["top", "bottom"]
    assert fields["output-dir"]["kind"] == "text" and fields["output-dir"]["default"] == "build"


def test_the_configurations_offered_are_the_three_of_today():
    (configuration,) = [field for field in form_fields() if field["flag"] == "configuration"]

    assert configuration["choices"] == ["discover", "guided", "tiles"]


def test_a_setting_the_command_line_does_not_have_is_said(monkeypatch):
    monkeypatch.setattr(form, "FLAGS_OF_THE_PAGE", (("task", "no-such-flag"),))

    with pytest.raises(LookupError, match="--no-such-flag"):
        form_fields()


def test_a_filled_form_is_the_arguments_of_the_command_line():
    arguments = arguments_of(
        {"bend-radius-um": " 10 ", "crossings": "", "configuration": "tiles"},
        "router.search.astar_timeout_ms=2000\n\n  crossing_plan.max_loss = 2 \n",
    )

    assert arguments == [
        "--bend-radius-um=10",
        "--configuration=tiles",
        "--set=router.search.astar_timeout_ms=2000",
        "--set=crossing_plan.max_loss = 2",
    ]
    # the parser of the command line takes them as they are
    parsed = build_arg_parser(for_a_caller=True).parse_args(["x", *arguments])
    assert parsed.bend_radius_um == 10.0 and parsed.configuration == "tiles"
    assert parsed.set == ["router.search.astar_timeout_ms=2000", "crossing_plan.max_loss = 2"]


@pytest.mark.parametrize(
    ("flag", "value", "dest", "taken"),
    [
        ("chip-add-x-um", "-0.1", "chip_add_x_um", -0.1),
        ("chip-add-y-um", "-1e-1", "chip_add_y_um", -0.1),
        ("output-dir", "-o", "output_dir", Path("-o")),
        ("output-dir", "--set", "output_dir", Path("--set")),
    ],
)
def test_a_value_that_begins_with_a_dash_is_a_value(flag, value, dest, taken):
    """One token per flag: the parser does not read the value as the next flag."""
    parsed = build_arg_parser(for_a_caller=True).parse_args(["x", *arguments_of({flag: value})])

    assert getattr(parsed, dest) == taken


def test_the_setting_the_page_shows_as_its_example_is_a_setting(tmp_path, monkeypatch):
    """The placeholder of the text field, through the code that sets a run up."""
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    html = (Path(form.__file__).parent / "page.html").read_text(encoding="utf-8")
    (example,) = re.findall(r'id="settings"[^>]*placeholder="([^"]+)"', html)

    taken = run_settings(
        ["mine.py", *arguments_of({}, example)], toml_flags=[], toml_settings={}, for_a_caller=True
    )

    assert example == "router.search.astar_timeout_ms=2000"
    assert taken.config.router.search.astar_timeout_ms == 2000


def test_an_empty_form_is_no_argument():
    assert arguments_of({}, "") == []
    assert arguments_of({flag: "" for _group, flag in FLAGS_OF_THE_PAGE}, "\n") == []


@pytest.mark.parametrize("flag", ["debug-svgs", "show-klayout", "set", "--bend-radius-um"])
def test_a_flag_the_page_does_not_offer_is_refused(flag):
    with pytest.raises(ValueError, match="not a setting of the page"):
        arguments_of({flag: "true"})


@pytest.mark.parametrize("line", ["nonsense", "=3", "  = "])
def test_a_line_that_is_not_an_assignment_is_refused(line):
    with pytest.raises(ValueError, match="path=value"):
        arguments_of({}, line)


def test_for_a_circuit_the_form_says_what_its_run_takes_and_what_its_toml_sets(
    tmp_path, monkeypatch
):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    Path("mine.toml").write_text(
        "[flags]\nbend-radius-um = 8.0\ncrossings = false\nconfiguration = 'tiles'\n"
    )

    form_of_it = form_for("mine.py")
    assert form_of_it["note"] == ""
    fields = {field["flag"]: field for field in form_of_it["fields"]}

    assert (fields["bend-radius-um"]["default"], fields["bend-radius-um"]["toml"]) == ("8.0", True)
    assert (fields["crossings"]["default"], fields["crossings"]["toml"]) == ("false", True)
    assert (fields["configuration"]["default"], fields["configuration"]["toml"]) == ("tiles", True)
    # what the `.toml` does not set is the default of the command line, and not marked
    assert (fields["grid-size-um"]["default"], fields["grid-size-um"]["toml"]) == ("2.0", False)
    assert [field["flag"] for field in fields.values() if field["toml"]] == [
        "bend-radius-um",
        "configuration",
        "crossings",
    ]


def test_without_a_toml_and_without_a_circuit_the_form_is_the_one_of_the_parser(
    tmp_path, monkeypatch
):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    assert form_for("mine.py") == {"fields": form_fields(), "note": ""}
    assert form_for(None) == {"fields": form_fields(), "note": ""}


@pytest.mark.parametrize(
    ("toml", "named"),
    [("[flags]\nno-such-flag = 1\n", "no-such-flag"), ("[flags]\nbend-radius-um = 'abc'\n", "abc")],
)
def test_a_toml_that_cannot_be_taken_is_said_by_the_form(tmp_path, monkeypatch, toml, named):
    """The form then shows the defaults of the parser, which no run of the circuit takes: it says so."""
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    Path("mine.toml").write_text(toml)

    form_of_it = form_for("mine.py")

    assert form_of_it["fields"] == form_fields()
    assert named in form_of_it["note"] and "a run is refused" in form_of_it["note"]
    assert "cannot be taken" in form_for("not_there.py")["note"]


def test_the_configurations_the_page_offers_are_the_ones_of_the_parser_without_the_older_names():
    (action,) = [a for a in build_arg_parser()._actions if a.dest == "configuration"]
    (field,) = [f for f in form_fields() if f["flag"] == "configuration"]

    assert field["choices"] == list(configurations())
    assert set(field["choices"]) < set(action.choices or ())
    for name in field["choices"]:  # each is a name with flags of its own
        assert configuration_flags(["--configuration", name])
