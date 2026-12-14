"""A meander is drawn inside the routable box, like a route (issue 167).

The check of the verification reads the centre line of a record, which
holds the meander (`tests/test_photonic_verification.py` has a meander
that leaves the box). The test reads the written file instead of the
records: the route layer of the top cell against the box the verification
is given.
"""

from __future__ import annotations

import contextlib
import io
from pathlib import Path

import klayout.db as kdb
import photonic_router.verify.photonic_verification as verification
import pytest
from photonic_router.cli import main

pytestmark = [pytest.mark.integration, pytest.mark.e2e]


@pytest.mark.parametrize("circuit", ["cascade_8_compact", "heater_s_mod"])
def test_the_drawn_waveguides_of_a_matched_circuit_stay_in_the_routable_box(
    circuit: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Before the planner was given the keep-out, one comb lay 18.7 and 3.5 um outside."""
    seen: dict[str, tuple[float, float, float, float]] = {}
    check = verification._verify_routes_inside_routable_bbox

    def capture(*args: object, **kwargs: object) -> int:
        box = kwargs["routable_bbox_um"]
        assert isinstance(box, tuple)
        seen["box"] = box
        return check(*args, **kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(verification, "_verify_routes_inside_routable_bbox", capture)
    with contextlib.redirect_stdout(io.StringIO()):
        main([circuit])

    layout = kdb.Layout()
    layout.read(str(Path("build") / f"routed_{circuit}.gds"))
    top = layout.top_cells()[0]
    drawn = kdb.Region(top.shapes(layout.find_layer(1, 0))).bbox()
    dbu = layout.dbu
    xmin, ymin, xmax, ymax = seen["box"]
    assert not drawn.empty()
    assert drawn.left * dbu >= xmin
    assert drawn.bottom * dbu >= ymin
    assert drawn.right * dbu <= xmax
    assert drawn.top * dbu <= ymax
