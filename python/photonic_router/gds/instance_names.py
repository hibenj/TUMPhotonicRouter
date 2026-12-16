"""The name of an instance of a GDS, from the file alone.

One copy of the rule for the reader of a GDS circuit
(`circuits/gds_source.py`), which names the instances of the netlist by
it, and for the view of a written file (`verify/gds_lengths.py`), which
has to find those instances again in the result: a file whose instances
carry no name is written back with its instances as they were read.
"""

from __future__ import annotations

import klayout.db as kdb

#: the GDS property that holds the name of an instance (kfactory's `PROPID.NAME`)
NAME_PROPERTY = 0


def name_of_instance(instance: kdb.Instance) -> str:
    """The name of `instance`: its property 0, or one made of its cell and its place.

    The made-up name is the one kfactory gives an instance without a
    name, so that a name of the netlist a user wrote from kfactory's
    names stays valid: `<cell>_<x>_<y>` with the place in database
    units, `_A<angle>` for an angle that is not 0 (`90`, or `22p5` for
    a broken one) and `_M` for a mirrored instance. Two instances of one
    cell at one place, angle and mirror get one name; the callers say so.
    """
    given = instance.property(NAME_PROPERTY)
    if given is not None:
        return str(given)
    name = f"{instance.cell.name}_{instance.trans.disp.x}_{instance.trans.disp.y}"
    angle = instance.cplx_trans.angle
    if angle != 0:
        name += f"_A{int(angle)}" if angle.is_integer() else f"_A{str(angle).replace('.', 'p')}"
    if instance.cplx_trans.is_mirror():
        name += "_M"
    return name
