"""Write `chip.gds`: a small interferometer, placed and not routed.

Four grating couplers, two 2x2 couplers (`mmi2x2`) and, in the upper
arm, a phase section that is a cell of this script (`phase_section`).
"""

from __future__ import annotations

import gdsfactory as gf

gf.gpdk.PDK.activate()


@gf.cell
def phase_section(length: float = 60.0) -> gf.Component:
    """A straight piece of waveguide with a metal strip over it."""
    c = gf.Component()
    waveguide = c.add_ref(gf.components.straight(length=length))
    c.add_polygon([(5, -2), (length - 5, -2), (length - 5, 2), (5, 2)], layer=(47, 0))
    c.add_ports(waveguide.ports)
    return c


chip = gf.Component("chip")
coupler = gf.components.grating_coupler_te()
for name, y in (("in_1", 63.5), ("in_2", -63.5)):
    chip.add_ref(coupler, name=name).rotate(180).move((0, y))
for name, y in (("out_1", 63.5), ("out_2", -63.5)):
    chip.add_ref(coupler, name=name).move((800, y))
chip.add_ref(gf.components.mmi2x2(), name="split").move((150, 0))
chip.add_ref(phase_section(), name="phase").move((350, 80))
chip.add_ref(gf.components.mmi2x2(), name="join").move((600, 0))
chip.write_gds("chip.gds")
