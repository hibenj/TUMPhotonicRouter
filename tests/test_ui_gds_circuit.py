"""A circuit read from a GDS on the local page: what its run found out, and the page of that run.

The circuit is the example of the user guide (`docs/examples/own_gds`):
its script writes `chip.gds`, and its nets and settings are in the two
files beside it. It is routed once for this module, as the process of a
run of the page routes it.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip("starlette", reason="the optional extra `ui` is not installed")

from photonic_router.run_result import RunResult
from photonic_router.ui import child
from photonic_router.ui import run as runs
from photonic_router.ui.result_data import ResultData
from photonic_router.ui.server import Session

from tests import test_ui_page_in_a_browser as browser
from tests.test_ui_run import Process

pytestmark = pytest.mark.e2e

#: the page of `session`, served as for the other tests with a browser
served = browser.served

REPO_ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = REPO_ROOT / "docs" / "examples" / "own_gds"
_ENVIRONMENT = dict(
    os.environ,
    BROWSER="/bin/true",
    PYTHONPATH=os.pathsep.join([str(REPO_ROOT / "python"), str(REPO_ROOT)]),
)


@pytest.fixture(scope="module")
def routed(tmp_path_factory: pytest.TempPathFactory) -> tuple[Path, RunResult, ResultData]:
    """The folder with the chip, the result of its run and what the run found out."""
    folder = tmp_path_factory.mktemp("own_gds")
    for name in ("make_chip.py", "chip.cir", "chip.toml"):
        shutil.copy(EXAMPLE / name, folder / name)
    made = subprocess.run(
        [sys.executable, "make_chip.py"],
        cwd=folder,
        env=_ENVIRONMENT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert made.returncode == 0, made.stderr[-2000:]
    source = str(folder / "chip.gds")
    result = child.result_of(source, [f"--output-dir={folder / 'out'}"], folder / "layout_name")
    assert result.ok and result.gds_file is not None, result.error
    found = child.found_by(result, source)
    assert found is not None
    return folder, result, found


def test_what_a_run_of_a_gds_circuit_found_is_what_the_command_lengths_measures(routed):
    folder, result, found = routed
    measured = subprocess.run(
        [sys.executable, "-m", "photonic_router", "lengths", "chip.gds", str(result.gds_file)],
        cwd=folder,
        env=_ENVIRONMENT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert measured.returncode == 0, measured.stderr[-2000:]
    said = measured.stdout + measured.stderr
    by_command = {
        net: float(um) for net, um in re.findall(r"^(\w+): (\d+\.\d+) um", said, re.MULTILINE)
    }
    (total,) = re.findall(r"LENGTHS .* nets=7 measured=7 .*total_um=(\d+\.\d+) measure=(\w+)", said)

    assert found["notes"] == [] and found["circuit_checked"] is True and found["findings"] == []
    assert found["lengths"] is None  # the chip matches no lengths
    assert (
        sorted(by_command) == sorted(row["net"] for row in found["nets"]) and len(by_command) == 7
    )
    for row in found["nets"]:
        assert row["length_um"] == pytest.approx(by_command[row["net"]], abs=0.0006), row
        assert row["connected"] is True and row["crossings"] == 0 and row["pieces"] == 0
    assert (f"{found['total_um']:.3f}", found["measure"]) == total
    assert Path((folder / "layout_name").read_text()) == result.gds_file.resolve()


@pytest.fixture
def session(routed, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Session:
    """A page with the chip loaded and its run ended, as the process of the run left it."""
    folder, result, found = routed
    monkeypatch.chdir(folder)
    session = Session()
    session.load("chip.gds")
    run = runs.Run(source="chip.gds", arguments=(), directory=tmp_path, process=Process())  # type: ignore[arg-type]
    child.write_found(found, run.found_file)
    child.write_whole(result, run.result_file)
    run.process.code = 0  # type: ignore[attr-defined]
    session.run = run
    return session


@pytest.mark.skipif(browser._CHROME is None, reason="no Chrome or Chromium is installed")
def test_the_page_of_a_gds_circuit_shows_its_routes_and_what_its_run_found(
    routed,
    session,
    served,
    tmp_path,
):
    _folder, _result, found = routed

    document = browser._document(served, tmp_path / "profile")

    outcome = browser._text(document, "outcome")
    assert "In order." in outcome and "have no route" not in outcome
    assert f"Lengths: 7 of 7 nets measured, {found['total_um']:.3f} um in all." in outcome
    assert "The check of the written file has no finding: the circuit is in it." in outcome
    assert "7 nets" in browser._one(document, "counts")
    lines = re.findall(r"(\d+\.\d{3}) um · 0 crossings", browser._one(document, "nets"))
    assert sorted(lines) == sorted(f"{row['length_um']:.3f}" for row in found["nets"])
    assert json.loads(session.run.found())["total_um"] == found["total_um"]
