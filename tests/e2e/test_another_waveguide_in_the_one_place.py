"""Change the one place for the width and the layer of a route, and everything follows.

`routing_layers.ROUTE_WIDTH_UM` and `ROUTE_LAYER` are the one place
(issue 241). The defaults that read them are bound when the package is
imported, so the change is made in a process of its own
(`tests/fixtures/run_with_another_waveguide.py`): 0.45 um on layer 3/0
instead of 0.5 um on layer 1/0, the waveguide of an open PDK that
today's reader refuses. Nothing else is changed, and a circuit whose
ports are that waveguide is read, routed, drawn, verified and measured.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

pytestmark = [pytest.mark.integration, pytest.mark.e2e]

SCRIPT = Path(__file__).parents[1] / "fixtures" / "run_with_another_waveguide.py"
WIDTH_UM = 0.45
LAYER = [3, 0]


@pytest.fixture(scope="module")
def said(tmp_path_factory: pytest.TempPathFactory) -> dict[str, object]:
    """What the package says and does with the other waveguide in its one place."""
    folder = tmp_path_factory.mktemp("another_waveguide")
    ran = subprocess.run(
        [sys.executable, str(SCRIPT), str(folder)], capture_output=True, text=True, check=False
    )
    lines = [line for line in ran.stdout.splitlines() if line.startswith("SAID ")]
    assert ran.returncode == 0 and lines, (ran.stdout[-1500:], ran.stderr[-1500:])
    result: dict[str, object] = json.loads(lines[-1].removeprefix("SAID "))
    return result


@pytest.mark.parametrize(
    "place",
    [
        "the one place",
        "the options of a run",
        "the drawing",
        "the verifier",
        "the reader of a GDS",
    ],
)
def test_the_width_and_the_layer_follow(said: dict[str, object], place: str) -> None:
    assert said[place] == [WIDTH_UM, LAYER], place


def test_the_tiles_follow_with_the_width(said: dict[str, object]) -> None:
    assert said["the tiles"] == WIDTH_UM


def test_the_reader_of_the_written_file_follows_with_the_layer(said: dict[str, object]) -> None:
    assert said["the reader of the written file"] == LAYER


def test_the_obstacle_layers_follow(said: dict[str, object]) -> None:
    # the layer of the routes is the optical obstacle layer, for the map and for the verifier
    assert said["the optical obstacle layers"] == [LAYER]
    assert said["the verifier's obstacle layers"] == [LAYER]
    assert said["the obstacle layers of the route layer"] == [LAYER]
    # and layer 1/0 is then a layer like any other: itself, without the optical ones
    assert said["the obstacle layers of layer 1/0"] == [[1, 0]]


def test_a_circuit_of_that_waveguide_is_read_routed_and_drawn_on_it(
    said: dict[str, object],
) -> None:
    run = str(said["the run"])
    assert " ok=yes nets=1 " in run and " verifier_errors=0 " in run, run
    # the polygons on the layer of the one place, the paths on their own; nothing on 1/0
    assert said["layers the top cell draws on"] == [LAYER, [201, 0]]
    assert said["widths of the paths, um"] == [WIDTH_UM]
    # the overview of a run reads the routes from that layer
    assert said["routes the overview draws"] == 1


def test_the_checks_of_the_written_file_measure_and_pass(said: dict[str, object]) -> None:
    lengths = str(said["the lengths"])
    # the polygon equals its path widened by the width of the one place
    assert " nets=1 measured=1 not_measured=0 " in lengths, lengths
    assert " drawing_checked=1 drawing_unequal=0 shapes_of_no_net=0" in lengths, lengths
    check = str(said["the check of the circuit"])
    assert " passed=yes nets=1 connected=1 " in check and " findings=0 " in check, check
