"""The settings the page offers (`photonic_router.ui.form`)."""

from __future__ import annotations

from pathlib import Path

import pytest
from photonic_router.run_arguments import build_arg_parser
from photonic_router.ui import form
from photonic_router.ui.form import FLAGS_OF_THE_PAGE, arguments_of, fields_for, form_fields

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
        "router.search.timeout_s=30\n\n  crossing_plan.max_loss = 2 \n",
    )

    assert arguments == [
        "--bend-radius-um",
        "10",
        "--configuration",
        "tiles",
        "--set",
        "router.search.timeout_s=30",
        "--set",
        "crossing_plan.max_loss = 2",
    ]
    # the parser of the command line takes them as they are
    parsed = build_arg_parser(for_a_caller=True).parse_args(["x", *arguments])
    assert parsed.bend_radius_um == 10.0 and parsed.configuration == "tiles"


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

    fields = {field["flag"]: field for field in fields_for("mine.py")}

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

    assert fields_for("mine.py") == form_fields()
    assert fields_for(None) == form_fields()


@pytest.mark.parametrize(
    "toml", ["[flags]\nno-such-flag = 1\n", "[flags]\nbend-radius-um = 'abc'\n"]
)
def test_a_toml_that_cannot_be_taken_leaves_the_form_of_the_parser(tmp_path, monkeypatch, toml):
    """The run says the error when it is asked for; the form is still shown."""
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    Path("mine.toml").write_text(toml)

    assert fields_for("mine.py") == form_fields()
    assert fields_for("not_there.py") == form_fields()
