"""`benchmark_metadata.component_internal_delay_um` and the active PDK (issue 181).

The function asked gdsfactory for the component and, when that raised,
activated the generic PDK and read an attribute `cell` of it, which a
`gdsfactory.Pdk` does not have: it could give no component that way, and
its one effect was to replace the PDK that was active. Measured before
the change: with a foreign PDK active the generic one was active
afterwards; with no PDK active the first component asked for got no
length and the second got its own.
"""

from __future__ import annotations

import subprocess
import sys
from collections.abc import Iterator

import gdsfactory as gf
import pytest
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.pdk import Pdk
from photonic_router import benchmark_metadata


@pytest.fixture
def generic_pdk_afterwards() -> Iterator[None]:
    """Leave the generic PDK active when the test ends, whatever it activated."""
    try:
        yield
    finally:
        get_generic_pdk().activate(force=True)


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_a_pdk_that_cannot_build_the_component_stays_active_and_gives_no_length() -> None:
    generic = get_generic_pdk()
    foreign = Pdk(
        name="without_a_heater",
        cells={"straight": gf.components.straight},
        cross_sections=dict(generic.cross_sections),
        layers=generic.layers,
    )
    foreign.activate()

    assert benchmark_metadata.component_internal_delay_um("straight_heater_metal") is None
    assert gf.get_active_pdk() is foreign
    # and a component it does build is read from it
    assert benchmark_metadata.component_internal_delay_um("straight") == 10.0
    assert gf.get_active_pdk() is foreign


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_with_the_generic_pdk_active_the_length_of_the_component_is_read() -> None:
    generic = get_generic_pdk()
    generic.activate()

    assert benchmark_metadata.component_internal_delay_um("straight_heater_metal") == 320.0
    assert benchmark_metadata.component_internal_delay_um("no_such_component") is None
    assert gf.get_active_pdk() is generic


def test_with_no_pdk_active_the_first_component_asked_for_has_its_length() -> None:
    """In a process of its own: a PDK that was activated cannot be taken back."""
    script = (
        "import gdsfactory as gf\n"
        "from photonic_router import benchmark_metadata as m\n"
        "try:\n"
        "    gf.get_active_pdk(); print('a PDK was active')\n"
        "except ValueError:\n"
        "    print('none active')\n"
        "print(m.component_internal_delay_um('straight_heater_metal'))\n"
        "print(gf.get_active_pdk().name)\n"
    )
    ran = subprocess.run(
        [sys.executable, "-c", script], capture_output=True, text=True, check=False
    )

    assert ran.returncode == 0, ran.stderr[-600:]
    assert ran.stdout.split() == ["none", "active", "320.0", "generic"]
