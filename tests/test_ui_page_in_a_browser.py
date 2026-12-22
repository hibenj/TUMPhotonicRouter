"""The script of the page, run by a browser: the one test that executes `page.html`.

A windowless Chrome with a profile of its own under the directory of the
test reads the page from a server in this process and prints the document
as the script left it. Skipped where no Chrome is installed. It shows
what the tests of the server cannot: that the script runs to its end
under the content security policy of the page, draws the lists, follows
a run that has ended and says what its layout holds.
"""

from __future__ import annotations

import dataclasses
import re
import shutil
import subprocess
import threading
import time
from collections.abc import Iterator
from pathlib import Path

import pytest

pytest.importorskip("starlette", reason="the optional extra `ui` is not installed")

import uvicorn
from photonic_router.flow_stats import RoutingFlowStats
from photonic_router.run_result import result_of_run
from photonic_router.ui import child
from photonic_router.ui import run as runs
from photonic_router.ui.server import Session, address, create_app, free_port

from tests.test_route_file import _CIRCUIT
from tests.test_ui_routes_data import _written
from tests.test_ui_run import Process

_CHROME = next(
    (
        found
        for name in ("google-chrome", "google-chrome-stable", "chromium", "chromium-browser")
        if (found := shutil.which(name))
    ),
    None,
)

pytestmark = [
    pytest.mark.e2e,
    pytest.mark.skipif(_CHROME is None, reason="no Chrome or Chromium is installed"),
]


@pytest.fixture
def session(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Session:
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    session = Session()
    session.load("mine.py")
    return session


@pytest.fixture
def served(session: Session) -> Iterator[str]:
    """The address of the page of `session`, served from a thread of this process."""
    port = free_port()
    server = uvicorn.Server(
        uvicorn.Config(create_app(session), host="127.0.0.1", port=port, log_level="warning")
    )
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()
    end = time.monotonic() + 20
    while not server.started and time.monotonic() < end:
        time.sleep(0.05)
    assert server.started
    yield address(session, port)
    server.should_exit = True
    thread.join(20)


def _document(url: str, profile: Path) -> str:
    """The document of `url` after its script ran, from a Chrome without a window."""
    assert _CHROME is not None
    shown = subprocess.run(
        [
            _CHROME,
            "--headless=new",
            "--no-first-run",
            "--disable-gpu",
            "--no-sandbox",
            f"--user-data-dir={profile}",
            "--virtual-time-budget=20000",
            "--dump-dom",
            url,
        ],
        capture_output=True,
        text=True,
        timeout=120,
        check=False,
    )
    assert shown.returncode == 0, shown.stderr[-2000:]
    return shown.stdout


def _text(document: str, element: str) -> str:
    """The text from the element with the id `element` to the end of the page, its tags taken out."""
    _before, found, after = document.partition(f'id="{element}"')
    assert found, f"the page has no element {element}"
    return re.sub(r"<[^>]+>", " ", after.partition("<script")[0])


def _one(document: str, element: str) -> str:
    """The text of the element with the id `element`, which holds no element of its tag."""
    (inner,) = re.findall(rf'<(\w+)[^>]*\bid="{element}"[^>]*>(.*?)</\1>', document, re.DOTALL)
    return re.sub(r"<[^>]+>", " ", inner[1])


def test_the_script_of_the_page_shows_the_loaded_circuit(session, served, tmp_path):
    document = _document(served, tmp_path / "profile")

    assert session.circuit is not None
    assert "mine" in _one(document, "name")
    for instance in session.circuit["instances"]:
        assert instance["name"] in _one(document, "instances")
    for net in session.circuit["nets"]:
        assert net["name"] in _one(document, "nets")
    # the form was built from what the server says of the flags
    assert "bend radius (um)" in _text(document, "technology")
    assert _one(document, "outcome").strip() == ""  # no run, nothing said of one


def test_the_script_of_the_page_follows_a_run_that_ended_and_says_what_it_wrote(
    session, served, tmp_path
):
    run_directory = tmp_path / "run"
    run_directory.mkdir()
    run = runs.Run(source="mine.py", arguments=(), directory=run_directory, process=Process())  # type: ignore[arg-type]
    result = result_of_run(RoutingFlowStats(benchmark_name="mine"), error=None)
    child.write_whole(dataclasses.replace(result, gds_file=_written(tmp_path)), run.result_file)
    run.process.code = 0  # type: ignore[attr-defined]
    session.run = run

    document = _document(served, tmp_path / "profile")

    outcome = _text(document, "outcome")
    assert "In order" in outcome
    # the layout of the test holds routes of other nets: the nets of the circuit stay lines
    assert "1 of 1 nets have no route in the layout" in outcome
    assert "could not be fetched" not in outcome
