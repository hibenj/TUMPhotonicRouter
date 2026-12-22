"""The settings the page offers, and what a filled form is as arguments of a run.

The page shows two groups of the settings of a run (issue 241): what the
technology asks for and what this circuit asks for. Each is a flag of the
command line, and a field of the form is described from the parser of that
flag (`run_arguments.build_arg_parser`): its default, its choices, its help
text. Nothing about a setting is written a second time here but its group.

Every other setting is reached through one text field, one `path=value` per
line: the `--set` of the command line.

For a loaded circuit the form says what its run would take
(`form_for`): the default of a field is then the value an empty form
runs with, the `.toml` beside the circuit and the configuration applied,
and a field that `.toml` sets is marked.

A filled form becomes the arguments the command line would be given
(`arguments_of`), so a run of the page is the run of the command line with
those arguments: a field left empty is not passed, and the `.toml` beside the
circuit and the defaults apply to it as they do there.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Literal, TypedDict

from photonic_router.circuits import CircuitError, find_circuit
from photonic_router.run_arguments import (
    build_arg_parser,
    configurations,
    flags_as_arguments,
    run_settings,
)

Group = Literal["technology", "task"]

#: The flags of the two groups, in the order the page shows them.
FLAGS_OF_THE_PAGE: tuple[tuple[Group, str], ...] = (
    ("technology", "bend-radius-um"),
    ("technology", "allow-45-degree-turns"),
    ("technology", "grid-size-um"),
    ("technology", "waveguide-clearance-um"),
    ("technology", "heater-clearance-um"),
    ("technology", "include-heater-obstacles"),
    ("task", "configuration"),
    ("task", "crossings"),
    ("task", "chip-add-x-um"),
    ("task", "chip-add-y-um"),
    ("task", "path-length-matching"),
    ("task", "path-length-match-outputs"),
    ("task", "path-length-output-scope"),
    ("task", "path-length-meander-height-um"),
    ("task", "electrical-routing"),
    ("task", "electrical-pad-side"),
    ("task", "output-dir"),
)


class Field(TypedDict):
    """One field of the form."""

    flag: str
    group: Group
    #: what the page shows for it: a number field, yes or no, one of `choices`, or text
    kind: Literal["number", "yes_no", "choice", "text"]
    #: what a run takes for an empty field, as the command line would be given it; "" when
    #: nothing is set for it: the default of the flag, or for a loaded circuit (`form_for`)
    #: what its `.toml` and the configuration make of it
    default: str
    #: whether the `.toml` beside the loaded circuit sets this flag
    toml: bool
    choices: list[str]
    help: str


def _as_given(value: object) -> str:
    """A default of the parser as the text the command line takes for it."""
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def form_fields() -> list[Field]:
    """The fields of the form, each described from the parser of its flag.

    Raises:
        LookupError: a flag of `FLAGS_OF_THE_PAGE` is not a flag of the parser.
    """
    actions = {
        option.removeprefix("--"): action
        for action in build_arg_parser(for_a_caller=True)._actions
        for option in action.option_strings
    }
    fields: list[Field] = []
    for group, flag in FLAGS_OF_THE_PAGE:
        if flag not in actions:
            raise LookupError(f"the page offers --{flag}, which the command line does not have")
        action = actions[flag]
        kind: Literal["number", "yes_no", "choice", "text"] = "text"
        choices: list[str] = []
        if flag == "configuration":
            # `--configuration` takes older names too; the page offers the ones of today
            kind, choices = "choice", list(configurations())
        elif action.choices is not None:
            kind, choices = "choice", [str(choice) for choice in action.choices]
        elif action.type is float or action.type is int:
            kind = "number"
        elif getattr(action.type, "__name__", "") == "_parse_bool_flag":
            kind = "yes_no"
        fields.append(
            Field(
                flag=flag,
                group=group,
                kind=kind,
                default=_as_given(action.default),
                toml=False,
                choices=choices,
                help=" ".join((action.help or "").split()),
            )
        )
    return fields


class Form(TypedDict):
    """The form of the page for one circuit."""

    fields: list[Field]
    #: Why the fields do not say what a run of the circuit takes, when they do not: the
    #: `.toml` beside it cannot be taken. "" otherwise. The page shows it above the fields.
    note: str


def form_for(source: str | None) -> Form:
    """The form for the circuit `source`: for each field, what a run of it takes when it is empty.

    The run is set up as the command line sets it up, with no argument but
    the circuit. Without a circuit the fields are the ones of
    `form_fields`. For a circuit whose `.toml` cannot be taken they are
    too, and the form says so in its `note`, with the error: the fields
    then show the defaults of the command line, which no run of this
    circuit takes, since every run of it is refused until the `.toml` is
    put right.
    """
    fields = form_fields()
    if source is None:
        return Form(fields=fields, note="")
    try:
        found = find_circuit(source)
        taken = run_settings(
            [source],
            toml_flags=flags_as_arguments(found.flags),
            toml_settings=found.settings,
            for_a_caller=True,
        ).args
    except (CircuitError, ValueError) as refused:
        return Form(
            fields=fields,
            note=(
                f"What is set beside this circuit cannot be taken ({refused}). The fields show "
                "the defaults of the command line; a run is refused until that is put right."
            ),
        )
    for field in fields:
        dest = field["flag"].replace("-", "_")
        field["default"] = _as_given(getattr(taken, dest))
        field["toml"] = field["flag"] in found.flags
    return Form(fields=fields, note="")


def arguments_of(values: Mapping[str, str], settings: str = "") -> list[str]:
    """The arguments of the command line for a filled form.

    `values` is flag to text, as the page sends it; a field left empty is
    not passed. `settings` is the text field of the other settings, one
    `path=value` per line; each line becomes one `--set`. Every flag is one
    token with its value (`--flag=value`).

    Raises:
        ValueError: `values` names a flag the page does not offer, or a
            line of `settings` is not `path=value`. Whether a value fits
            its flag is the parser's to say, when the run is set up.
    """
    offered = {flag for _group, flag in FLAGS_OF_THE_PAGE}
    arguments: list[str] = []
    for flag, value in values.items():
        if flag not in offered:
            raise ValueError(f"'{flag}' is not a setting of the page")
        text = str(value).strip()
        if text:
            # one token: a value that begins with `-` (`-0.1`) is then not read as a flag
            arguments.append(f"--{flag}={text}")
    for line in settings.splitlines():
        assignment = line.strip()
        if not assignment:
            continue
        path, equals, _value = assignment.partition("=")
        if not equals or not path.strip():
            raise ValueError(f"'{assignment}' is not `path=value`")
        arguments.append(f"--set={assignment}")
    return arguments
