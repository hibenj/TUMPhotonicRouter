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
import html
import json
import os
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
from photonic_router.ui import child, server
from photonic_router.ui import run as runs
from photonic_router.ui.server import Session, address, create_app, free_port

from tests.test_route_file import _CIRCUIT
from tests.test_ui_result_data import _report_beside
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
        timeout=60,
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


def _a_run_that_ended(session: Session, tmp_path: Path) -> Path:
    """Give `session` a run that ended in order and wrote a layout with two routes; the layout."""
    run_directory = tmp_path / "run"
    run_directory.mkdir()
    run = runs.Run(source="mine.py", arguments=(), directory=run_directory, process=Process())  # type: ignore[arg-type]
    result = result_of_run(RoutingFlowStats(benchmark_name="mine"), error=None)
    gds = _written(tmp_path)
    child.write_whole(dataclasses.replace(result, gds_file=gds), run.result_file)
    run.process.code = 0  # type: ignore[attr-defined]
    session.run = run
    return gds


def test_the_script_of_the_page_follows_a_run_that_ended_and_says_what_it_wrote(
    session, served, tmp_path
):
    _a_run_that_ended(session, tmp_path)

    document = _document(served, tmp_path / "profile")

    outcome = _text(document, "outcome")
    assert "In order" in outcome
    # the layout of the test holds routes of other nets: the nets of the circuit stay lines
    assert "1 of 1 nets have no route in the layout" in outcome
    assert "could not be fetched" not in outcome


# --- the page played by a script of the test ------------------------------------
#
# The page is served with a second script after its own, under the same policy (it carries the
# nonce of the answer). It sees what the script of the page declares, plays a user or a server
# that fails, and writes what it saw into the document as `PROBE{...}`.

_PLAY = """
(async () => {
  const wait = (ms) => new Promise((done) => setTimeout(done, ms));
  const said = {};
  try { %s } catch (error) { said.error = String(error && error.stack || error); }
  const out = document.createElement("div");
  out.id = "probe"; out.textContent = "PROBE" + JSON.stringify(said);
  document.body.append(out);
})();
"""


@pytest.fixture
def played(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    """Have the page served with a script of the test after its own; returns what it reported."""

    def play(url: str, script: str) -> dict[str, object]:
        page = tmp_path / "played.html"
        page.write_text(
            server._PAGE.read_text(encoding="utf-8").replace(
                "</body>", '<script nonce="{{nonce}}">' + _PLAY % script + "</script></body>"
            ),
            encoding="utf-8",
        )
        monkeypatch.setattr(server, "_PAGE", page)
        document = _document(url, tmp_path / "profile")
        (reported,) = re.findall(r"PROBE(\{.*?\})</div>", document, re.DOTALL)
        said = json.loads(html.unescape(reported))
        assert "error" not in said, said["error"]
        return said

    return play


def test_the_token_leaves_the_address_is_kept_for_the_tab_and_the_page_loads_again(
    session, served, played
):
    """Second review of 256, point 1: the token only in the storage of the tab and in a header."""
    said = played(
        served,
        """
        for (let i = 0; i < 100 && !circuit; i++) await wait(50);
        if (!sessionStorage.getItem("again")) {
          sessionStorage.setItem("again", "address:" + location.search);   // the address as it is after the script ran
          location.reload();
          await new Promise(() => {});   // this document ends here
        }
        said.address_after_the_first_load = sessionStorage.getItem("again");
        said.address = location.href;
        said.kept = sessionStorage.getItem("token");
        said.name = $("name").textContent;
        said.server = $("server").hidden ? "" : $("server").textContent;
        """,
    )

    assert said["address_after_the_first_load"] == "address:"
    assert "token" not in str(said["address"]) and said["kept"] == session.token
    assert "mine" in str(said["name"]) and said["server"] == ""  # loaded again, and let in


def test_a_page_opened_without_the_token_says_how_to_get_the_address(session, served, played):
    said = played(
        served.split("?")[0],
        """
        await wait(500);
        said.server = $("server").hidden ? "" : $("server").textContent;
        said.name = $("name").textContent;
        """,
    )

    assert "does not have the token" in str(said["server"]) and "?token=" in str(said["server"])
    assert said["name"] == "No circuit"


def test_routes_that_arrive_after_the_circuit_was_loaded_again_are_not_drawn(
    session, served, played, tmp_path
):
    """The answer with the routes is held until the circuit is shown anew: they are of the earlier one."""
    _a_run_that_ended(session, tmp_path)

    said = played(
        served,
        """
        const real = window.fetch;
        let release, asked = 0;
        const held = new Promise((done) => { release = done; });
        window.fetch = async (path, options) => {
          const answer = await real(path, options);
          if (path === "/api/routes") { asked += 1; await held; }
          return answer;
        };
        for (let i = 0; i < 200 && !asked; i++) await wait(50);
        said.asked = asked;
        describe(await (await real("/api/circuit", {headers: {"X-Token": TOKEN}})).json());
        release();
        await wait(500);
        said.routes = routes === null ? "none" : "drawn";
        said.outcome = $("outcome").textContent;
        """,
    )

    assert said["asked"] == 1 and said["routes"] == "none"
    assert "have no route" not in str(said["outcome"])


def test_a_server_that_does_not_answer_is_said_and_asked_again(session, served, played, tmp_path):
    """Two requests for the state of the run fail; the page says so, asks again and then shows the run."""
    _a_run_that_ended(session, tmp_path)

    said = played(
        served,
        """
        const real = window.fetch;
        let failed = 0;
        window.fetch = async (path, options) => {
          if (path === "/api/run" && failed < 2) { failed += 1; throw new TypeError("no connection"); }
          return real(path, options);
        };
        for (let i = 0; i < 200 && !failed; i++) await wait(50);
        await wait(100);
        said.progress = $("progress").textContent;
        said.route_disabled = $("route").disabled;
        for (let i = 0; i < 400 && !routes; i++) await wait(50);
        said.failed = failed;
        said.outcome = $("outcome").textContent;
        said.server_after = $("server").hidden ? "" : $("server").textContent;
        """,
    )

    assert "not known" in str(said["progress"]) and "Asking again" in str(said["progress"])
    assert said["route_disabled"] is False
    assert said["failed"] == 2 and "In order" in str(said["outcome"]) and said["server_after"] == ""


# --- what a run found out about its layout ---------------------------------------

#: a report of the file check about the net `n0` of the circuit of the tests
_REPORT_OF_N0 = {
    "connectivity": {
        "crossings": {"crossing_0001_0_1": ["n0", "another"], "bend_3": ["n0"]},
        "nets": [{"net": "n0", "connected": False, "through": []}],
        "findings": [
            {
                "kind": "meet_without_crossing",
                "text": "n0 and another meet without a crossing",
                "nets": ["n0", "another"],
                "instances": [],
                "at_um": [60.0, 30.0],
            },
            {
                "kind": "not_connected",
                "text": "n0: the file does not join a,o2 and b,o1",
                "nets": ["n0"],
                "instances": [],
                "at_um": None,
            },
        ],
    },
    "lengths": {
        "groups": [
            {
                "name": "combiner",
                "kind": "group",
                "spread_um": 0.004,
                "between": "n0 at 1 um and another at 1.004 um",
                "within_tolerance": True,
                "declared_unmatched": False,
            },
            {
                "name": "output_arrivals",
                "kind": "outputs",
                "spread_um": 3.25,
                "between": "x and y",
                "within_tolerance": False,
                "declared_unmatched": False,
            },
        ]
    },
}


def test_the_page_says_of_each_net_what_the_run_found_and_marks_the_findings(
    session, served, played, tmp_path
):
    _report_beside(_a_run_that_ended(session, tmp_path), _REPORT_OF_N0)

    said = played(
        served,
        """
        for (let i = 0; i < 200 && !found; i++) await wait(50);
        said.net = $("nets").querySelector("small.found").textContent;
        said.amiss = $("nets").querySelector("small.found").className;
        said.outcome = $("outcome").textContent;
        const findings = [...$("outcome").querySelectorAll("ul li")];
        said.findings = findings.map((li) => li.firstChild.textContent);
        // the first finding has a place: a click shows it, with its ring around the centre
        findings[0].click();
        await wait(300);
        said.view = [view.x, view.y];
        drawNow();   // a window that is not shown is given no frame to draw in
        const ratio = window.devicePixelRatio || 1;
        const [x, y] = pixelOf(60, 30);
        said.ring = [...pen.getImageData(Math.round((x + FINDING_RING) * ratio), Math.round(y * ratio), 1, 1).data];
        said.beside = [...pen.getImageData(Math.round((x + 3 * FINDING_RING) * ratio), Math.round((y + 3 * FINDING_RING) * ratio), 1, 1).data];
        // the second has none and names a net: a click picks the net
        findings[1].click();
        await wait(100);
        said.picked = picked;
        said.groups = [...$("outcome").querySelectorAll("table.summary")].map((t) => t.textContent).join("|");
        """,
    )

    # the layout of the test holds no port of the net: it has no length; the report gives the rest
    assert said["net"] == "not measured · 1 crossing · not connected in the file"
    assert "amiss" in str(said["amiss"])
    assert "The check of the written file has 2 findings" in str(said["outcome"])
    assert said["findings"] == ["meet_without_crossing", "not_connected"]
    assert said["view"] == [60, 30]
    red, green, blue, alpha = said["ring"]  # type: ignore[misc]
    assert red > 100 and green < 80 and blue < 80 and alpha > 0, said["ring"]  # the ink of an error
    assert said["beside"] != said["ring"]
    assert said["picked"] == {"what": "net", "name": "n0"}
    assert "Matched groups: 2, 1 over tolerance" in str(said["outcome"])
    assert "combiner0.004 umin tolerance" in str(said["groups"])
    assert "the outputs3.250 umover tolerance" in str(said["groups"])


def test_the_page_says_when_no_report_belongs_to_the_layout(session, served, tmp_path):
    gds = _a_run_that_ended(session, tmp_path)
    report = _report_beside(gds, _REPORT_OF_N0)
    written = gds.stat().st_mtime_ns
    os.utime(report, ns=(written - 1_000_000_000, written - 1_000_000_000))

    document = _document(served, tmp_path / "profile")

    outcome = _text(document, "outcome")
    assert "no report of the file check belongs to this layout" in outcome
    assert "older than the layout" in outcome and "is not shown" in outcome
    assert "The check of the written file has" not in outcome
    assert "crossing" not in _one(document, "nets")


def test_the_page_shows_the_length_of_a_net_of_a_real_run(session, served, tmp_path):
    """The circuit of the tests routed as the page routes it, then the page of that run."""
    run_directory = tmp_path / "run"
    run_directory.mkdir()
    run = runs.Run(source="mine.py", arguments=(), directory=run_directory, process=Process())  # type: ignore[arg-type]
    result = child.result_of("mine.py", [f"--output-dir={tmp_path / 'out'}"])
    assert result.gds_file is not None
    child.write_whole(result, run.result_file)
    run.process.code = 0  # type: ignore[attr-defined]
    session.run = run

    document = _document(served, tmp_path / "profile")

    outcome = _text(document, "outcome")
    assert "In order" in outcome
    assert "Lengths: 1 of 1 nets measured" in outcome
    assert "The check of the written file has no finding." in outcome
    (length,) = re.findall(r"(\d+\.\d{3}) um · 0 crossings", _one(document, "nets"))
    assert float(length) >= 116.619  # from (20, 0) to (120, 60): no route is shorter
