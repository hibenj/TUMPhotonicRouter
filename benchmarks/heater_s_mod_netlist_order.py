"""`heater_s_mod` with its nets declared in the order of its netlist: a yardstick case.

The ninth case of the yardstick for path-length matching (design note
0010, section 4.4b; decision 0017). The instances, placements, nets, net
names and tables are those of `heater_s_mod`; only the order in which
the nets are declared differs. It is the order a SPICE netlist of the
circuit gives them, which is the order the reader of a GDS hands on
(`circuits/gds_source.py`): the order in which the nets first appear on
the instance lines, the instances as the circuit declares them and the
ports of an instance in the order of its cell.

Nets of one depth are routed in the order they are declared, so the
order moves routes, and with them whether a meander finds room.

Its state is pinned in `docs/plm_yardstick.json` and is no verdict on a
change: a case of the yardstick does not have to route, and a change of
its state is a re-pin with its reason.
"""

from __future__ import annotations

import gdsfactory as gf
from gdsfactory.schematic import Net, Schematic

from benchmarks import heater_s_mod

NODE_TYPES = heater_s_mod.NODE_TYPES
INTERNAL_DELAYS_UM = heater_s_mod.INTERNAL_DELAYS_UM


def nets_in_netlist_order(schematic: Schematic) -> list[Net]:
    """The nets of `schematic` in the order of their first appearance on the instance lines.

    An instance line of the netlist names the net at every port of one
    instance; the lines are in the order of the schematic's instances and
    the ports of a line in the order of the instance's cell. A net that
    no port of an instance names stays behind the others, in its place
    among them.
    """
    net_of_port = {str(end): net for net in schematic.nets for end in (net.p1, net.p2)}
    port_names_of: dict[str, tuple[str, ...]] = {}
    ordered: dict[int, Net] = {}
    for name, instance in schematic.netlist.instances.items():
        key = f"{instance.component}:{sorted((instance.settings or {}).items())}"
        if key not in port_names_of:
            cell = gf.get_component(instance.component, settings=instance.settings)
            port_names_of[key] = tuple(str(port.name) for port in cell.ports)
        for port in port_names_of[key]:
            net = net_of_port.get(f"{name},{port}")
            if net is not None:
                ordered.setdefault(id(net), net)
    for net in schematic.nets:
        ordered.setdefault(id(net), net)
    return list(ordered.values())


def build_schematic() -> Schematic:
    """Build `heater_s_mod` and declare its nets in the order of its netlist."""
    written = heater_s_mod.build_schematic()
    schematic = Schematic()
    for name, instance in written.netlist.instances.items():
        schematic.add_instance(name, instance, written.placements[name])
    for net in nets_in_netlist_order(written):
        schematic.add_net(net)
    return schematic
