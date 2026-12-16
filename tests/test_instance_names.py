"""The name of an instance of a GDS (`gds.instance_names`): the rule the reader of a GDS
circuit and the view of a written file share."""

from __future__ import annotations

from pathlib import Path

import kfactory as kf
import klayout.db as kdb
import pytest
from photonic_router.gds.instance_names import name_of_instance
from photonic_router.verify.gds_connectivity import check_written_connectivity

from tests.fixtures.written_gds import PathOfFile, write_gds


@pytest.mark.parametrize(
    ("trans", "name"),
    [
        (kdb.ICplxTrans(1.0, 0.0, False, 1500, -2000), "part_1500_-2000"),
        (kdb.ICplxTrans(1.0, 90.0, False, 0, 0), "part_0_0_A90"),
        # a broken angle is written with `p` for the point, to the digits Python prints
        (kdb.ICplxTrans(1.0, 22.5, False, 3000, 4000), "part_3000_4000_A22p5"),
        (kdb.ICplxTrans(1.0, 180.0, True, 0, 7000), "part_0_7000_A180_M"),
        (kdb.ICplxTrans(1.0, 0.0, True, 0, 7000), "part_0_7000_M"),
    ],
)
def test_an_instance_without_a_name_is_named_by_its_cell_and_place_as_kfactory_names_it(
    trans: kdb.ICplxTrans, name: str
) -> None:
    layout = kf.KCLayout(f"names_{name}")
    try:
        top, part = layout.kcell("top"), layout.kcell("part")
        placed = top.create_inst(part, trans)
        assert name_of_instance(placed.instance) == placed.name
        assert placed.name.startswith(name)
        assert "." not in placed.name
        placed.name = "given"
        assert name_of_instance(placed.instance) == "given" == placed.name
    finally:
        layout.delete()


def test_two_instances_without_a_name_at_one_place_are_a_finding_at_the_net_that_names_them(
    tmp_path: Path,
) -> None:
    """Both get the one made-up name; no port is picked for the net."""
    line = [(0, 0), (100_000, 0)]
    file = write_gds(
        tmp_path / "f.gds", [line], {"a": (0, 0), "b": (100_000, 0)}, paths=[PathOfFile("n", line)]
    )
    layout = kdb.Layout()
    layout.read(str(file))
    top = layout.top_cell()
    for instance in list(top.each_inst()):
        instance.delete_property(0)
    (first,) = [instance for instance in top.each_inst() if instance.trans.disp.x == 0]
    top.insert(kdb.CellInstArray(first.cell_index, first.trans))
    layout.write(str(file))
    nets = {"n": (("pin_0_0", "o1"), ("pin_100000_0", "o1"))}

    check = check_written_connectivity(file, nets, {"pin_0_0", "pin_100000_0"})

    (finding,) = check.findings
    assert (finding.kind, finding.text) == (
        "not_connected",
        "n: the file has two instances named pin_0_0",
    )

    # without the second instance the same file holds the net under the made-up names
    layout.top_cell().erase(next(i for i in layout.top_cell().each_inst() if i.trans.disp.x == 0))
    layout.write(str(file))
    assert check_written_connectivity(file, nets, {"pin_0_0", "pin_100000_0"}).passed
