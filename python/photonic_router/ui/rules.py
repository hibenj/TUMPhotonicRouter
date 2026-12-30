"""The rules of a change that the page checks before it is saved, said once.

The server checks every change when it is saved (`changes.py`). The page
checks four things at once, so that the user is not told at the save
what was wrong ten changes ago: the name of an added instance, a name
that is taken, a port that has a net, and a port the router does not
join. It does not hold these rules itself: the server sends the pattern
of a name and the four sentences with every loaded circuit
(`for_the_page`), and refuses with the same sentences.

A sentence is a function here, and what the page gets is that function
called with `{name}` for the name: one text, whoever says it.

Needs nothing beyond the router's own dependencies.
"""

from __future__ import annotations

import re
from typing import TypedDict

#: what a name is made of: the name of an instance that is added, and the name a circuit or
#: a placement is saved under. Narrower than a word of a netlist: an end of a net is
#: written `<instance>,<port>`, and a name is a file name too
_OF_A_NAME = "A-Za-z0-9_"
NAME = re.compile(f"[{_OF_A_NAME}]+")


def no_name_of_an_instance(name: str) -> str:
    """For a name that is not of letters, digits and `_`."""
    return f"'{name}' names no instance: give a name of letters, digits and '_'"


def instance_is_there(taken: str) -> str:
    """For a name an instance has already, whatever its capitals; `taken` is that instance."""
    return f"the circuit has an instance '{taken}' already; a netlist does not tell capitals apart"


def port_has_a_net(end: str, net: str) -> str:
    """For an end (`instance,port`) that is an end of the net `net` already."""
    return f"'{end}' is an end of the net '{net}' already; a port has one net"


def no_net_ends_at(end: str, why: str) -> str:
    """For an end at a port the router does not join; `why` is the rule and what the port is
    (`circuit_data.why_no_net`)."""
    return f"no net ends at '{end}': {why}"


class ForThePage(TypedDict):
    """What the page checks a change by; a sentence has `{key}` where the page puts what it
    is about."""

    #: the pattern of a name, and of a sign that is no part of one
    name: str
    not_of_a_name: str
    #: `{name}`
    no_name_of_an_instance: str
    #: `{taken}`
    instance_is_there: str
    #: `{end}`, `{net}`
    port_has_a_net: str
    #: `{end}`, `{why}`
    no_net_ends_at: str


def for_the_page() -> ForThePage:
    """The pattern of a name and each sentence as the page gets them."""
    return {
        "name": NAME.pattern,
        "not_of_a_name": f"[^{_OF_A_NAME}]",
        "no_name_of_an_instance": no_name_of_an_instance("{name}"),
        "instance_is_there": instance_is_there("{taken}"),
        "port_has_a_net": port_has_a_net("{end}", "{net}"),
        "no_net_ends_at": no_net_ends_at("{end}", "{why}"),
    }
