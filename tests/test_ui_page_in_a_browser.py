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
from photonic_router.ui.result_data import result_data
from photonic_router.ui.server import Session, address, create_app, free_port

from tests.test_route_file import _CIRCUIT
from tests.test_ui_result_data import _report_beside, circuit_of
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
    _found_out(session, _a_run_that_ended(session, tmp_path), None)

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


@pytest.mark.parametrize("path", ["/api/routes", "/api/result"])
def test_a_refusal_read_after_the_circuit_was_shown_anew_is_not_said(
    session, served, played, tmp_path, path
):
    """The server refuses, and what it says is read only after the circuit is shown anew.

    Reading what an answer says waits like the answer does: the page asks whether the
    answer is still wanted after that wait, not before it.
    """
    _a_run_that_ended(session, tmp_path)

    said = played(
        served,
        f'const refused = "{path}";'
        """
        const real = window.fetch;
        let release, asked = 0;
        const held = new Promise((done) => { release = done; });
        window.fetch = async (path, options) => {
          if (path !== refused) return real(path, options);
          asked += 1;
          return {ok: false, status: 404, json: async () => { await held; return {error: "gone"}; }};
        };
        for (let i = 0; i < 200 && !asked; i++) await wait(50);
        await wait(100);   // the page has the answer and reads what it says
        said.asked = asked;
        describe(await (await real("/api/circuit", {headers: {"X-Token": TOKEN}})).json());
        release();
        await wait(500);
        said.outcome = $("outcome").textContent;
        """,
    )

    assert said["asked"] == 1
    assert "could not be fetched" not in str(said["outcome"]) and "gone" not in str(said["outcome"])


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


def _report_of_n0(gds: Path) -> dict:
    """A report of the file check about the net `n0` of the circuit of the tests, routed to `gds`."""
    return {
        "connectivity": {
            "summary": {"gds_file": str(gds), "nets": 1},
            "crossings": {"crossing_0001_0_1": ["n0", "another"], "bend_3": ["n0"]},
            "nets": [{"net": "n0", "connected": False, "through": []}],
            "findings": [
                {
                    "kind": "meet_without_crossing",
                    "text": "n0 and another meet without a crossing",
                    "nets": ["n0", "another"],
                    "at_um": [60.0, 30.0],
                },
                {
                    "kind": "not_connected",
                    "text": "n0: the file does not join a,o2 and b,o1",
                    "nets": ["n0"],
                    "at_um": None,
                },
            ],
        },
        "lengths": {
            "summary": {
                "gds_file": str(gds),
                "groups": 1,
                "groups_over_tolerance": 1,
                "groups_declared_unmatched": 0,
                "spread_tolerance_um": 0.002,
                "spreads_judged": True,
            },
            "failures": ["outputs: the arrivals spread 0.002400 um, over the tolerance"],
            "groups": [
                {
                    "name": "combiner",
                    "kind": "group",
                    "spread_um": 0.0016,
                    "between": "n0 at 1 um and another at 1.0016 um",
                    "within_tolerance": True,
                    "declared_unmatched": False,
                },
                {
                    "name": "output_arrivals",
                    "kind": "outputs",
                    "spread_um": 0.0024,
                    "between": "x and y",
                    "within_tolerance": False,
                    "declared_unmatched": False,
                },
            ],
        },
    }


def _found_out(session: Session, gds: Path, report: dict | None) -> None:
    """Have the run of `session` have written what it found out about `gds`, as its process does."""
    if report is not None:
        _report_beside(gds, report)
    assert session.run is not None
    found = result_data(gds, "mine", circuit_of(("n0", "a,o2", "b,o1")))
    child.write_found(found, session.run.found_file)


def test_the_page_says_of_each_net_what_the_run_found_and_marks_the_findings(
    session, served, played, tmp_path
):
    gds = _a_run_that_ended(session, tmp_path)
    _found_out(session, gds, _report_of_n0(gds))

    said = played(
        served,
        """
        for (let i = 0; i < 200 && !found; i++) await wait(50);
        said.net = $("nets").querySelector("small.found").textContent;
        said.amiss = $("nets").querySelector("small.found").className;
        said.outcome = [...$("outcome").children].map((element) => element.textContent);
        const findings = [...$("outcome").querySelectorAll("ul li")].filter((li) => li.tabIndex === 0);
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
        const groups = $("outcome").querySelector("details[open] table.summary");
        said.groups = groups ? [...groups.rows].map((row) => [...row.cells].map((cell) => cell.textContent)) : null;
        """,
    )

    # the layout of the test holds no port of the net: it has no length; the report gives the rest
    assert said["net"] == "not measured · 1 crossing · not connected in the file"
    assert "amiss" in str(said["amiss"])
    outcome = [str(line) for line in said["outcome"]]  # type: ignore[union-attr]
    assert (
        "The check of the circuit in the written file has 2 findings, marked red in the drawing:"
        in outcome
    )
    assert said["findings"] == ["meet_without_crossing", "not_connected"]
    assert said["view"] == [60, 30]
    red, green, blue, alpha = said["ring"]  # type: ignore[misc]
    assert red > 100 and green < 80 and blue < 80 and alpha > 0, said["ring"]  # the ink of an error
    assert said["beside"] != said["ring"]
    assert said["picked"] == {"what": "net", "name": "n0"}
    # review of 259, point 3: the count of the run (one group, not the two rows), the tolerance,
    # and a spread with the digits it is judged by: 0.0024 um is over 2 nm and reads as that
    assert "Matched groups: 1, 1 over the tolerance of 0.002 um; and the outputs:" in outcome
    assert said["groups"] == [
        ["combiner", "0.001600 um", "in tolerance"],
        ["the outputs", "0.002400 um", "over tolerance"],
    ]
    # review of 259, point 1: what does not hold of the lengths is listed, and nothing says
    # that the check found nothing
    assert "The check of the lengths in the written file has 1 failure:" in outcome
    assert any("the arrivals spread 0.002400 um" in line for line in outcome)
    assert not any("has no finding" in line for line in outcome)


def test_no_finding_is_said_only_of_a_check_that_found_nothing_in_any_part(
    session, served, played, tmp_path
):
    """Review of 259, point 1: a failed check of the lengths beside a circuit that is in the file."""
    gds = _a_run_that_ended(session, tmp_path)
    report = _report_of_n0(gds)
    report["connectivity"]["findings"] = []
    # nothing else amiss: no group over the tolerance, only what the check says does not hold
    report["lengths"]["summary"]["groups_over_tolerance"] = 0
    report["lengths"]["groups"][1]["within_tolerance"] = True
    _found_out(session, gds, report)

    with_failures = played(
        served,
        """
        for (let i = 0; i < 200 && !found; i++) await wait(50);
        said.outcome = $("outcome").textContent;
        """,
    )

    assert "has 1 failure" in str(with_failures["outcome"])
    assert "has no finding" not in str(with_failures["outcome"])


def test_no_finding_is_not_said_beside_a_group_over_the_tolerance(session, served, tmp_path):
    gds = _a_run_that_ended(session, tmp_path)
    report = _report_of_n0(gds)
    report["connectivity"]["findings"] = []
    report["lengths"]["failures"] = []
    _found_out(session, gds, report)

    outcome = _text(_document(served, tmp_path / "profile"), "outcome")

    assert "1 over the tolerance of 0.002 um" in outcome and "has no finding" not in outcome


def test_a_check_that_found_nothing_says_so_and_names_its_parts(session, served, tmp_path):
    gds = _a_run_that_ended(session, tmp_path)
    report = _report_of_n0(gds)
    report["connectivity"]["findings"] = []
    report["lengths"]["failures"] = []
    report["lengths"]["summary"]["groups_over_tolerance"] = 0
    _found_out(session, gds, report)

    document = _document(served, tmp_path / "profile")

    assert (
        "The check of the written file has no finding: the circuit is in it, and its lengths hold."
        in _text(document, "outcome")
    )


def test_the_page_says_when_no_report_belongs_to_the_layout(session, served, tmp_path):
    gds = _a_run_that_ended(session, tmp_path)
    report = _report_beside(gds, _report_of_n0(gds))
    written = gds.stat().st_mtime_ns
    os.utime(report, ns=(written - 1_000_000_000, written - 1_000_000_000))
    _found_out(session, gds, None)

    document = _document(served, tmp_path / "profile")

    outcome = _text(document, "outcome")
    assert "no report of the file check belongs to this layout" in outcome
    assert "older than the layout" in outcome and "is not shown" in outcome
    assert "has no finding" not in outcome and "findings" not in outcome
    assert "crossing" not in _one(document, "nets")  # unknown, not 0


def test_what_a_run_found_that_arrives_for_another_circuit_or_run_is_not_shown(
    session, served, played, tmp_path
):
    """Review of 259, point 2: the answer is held until the circuit is shown anew.

    The routes arrive, the result is on its way; then the circuit is loaded
    again. The earlier run's result must not be shown, nor an error about it.
    """
    gds = _a_run_that_ended(session, tmp_path)
    _found_out(session, gds, _report_of_n0(gds))

    said = played(
        served,
        """
        const real = window.fetch;
        let release, asked = 0;
        const held = new Promise((done) => { release = done; });
        window.fetch = async (path, options) => {
          const answer = await real(path, options);
          if (path === "/api/result") { asked += 1; await held; }
          return answer;
        };
        for (let i = 0; i < 200 && !asked; i++) await wait(50);
        said.asked = asked;
        describe(await (await real("/api/circuit", {headers: {"X-Token": TOKEN}})).json());
        release();
        await wait(500);
        said.found = found === null ? "none" : "shown";
        said.outcome = $("outcome").textContent;
        said.lines = $("nets").querySelectorAll("small.found").length;
        """,
    )

    assert said["asked"] == 1 and said["found"] == "none" and said["lines"] == 0
    assert "could not be fetched" not in str(said["outcome"])
    assert "Lengths" not in str(said["outcome"])


def test_the_result_is_not_asked_for_once_another_circuit_is_shown_and_is_shown_once(
    session, served, played, tmp_path
):
    """Review of 259, point 2: the routes are held, the circuit is loaded again, nothing follows.

    Then a second call of `follow` while the first waits: one of them shows the result.
    """
    gds = _a_run_that_ended(session, tmp_path)
    _found_out(session, gds, _report_of_n0(gds))

    said = played(
        served,
        """
        const real = window.fetch;
        let release, routes_asked = 0, result_asked = 0;
        let held = new Promise((done) => { release = done; });
        window.fetch = async (path, options) => {
          const answer = await real(path, options);
          if (path === "/api/routes") { routes_asked += 1; await held; }
          if (path === "/api/result") result_asked += 1;
          return answer;
        };
        for (let i = 0; i < 200 && !routes_asked; i++) await wait(50);
        describe(await (await real("/api/circuit", {headers: {"X-Token": TOKEN}})).json());
        release();
        await wait(500);
        said.asked_after_loading = result_asked;
        said.outcome_after_loading = $("outcome").textContent;
        // the page as it is after loading: follow twice, the first held at its routes
        held = new Promise((done) => { release = done; });
        follow();
        for (let i = 0; i < 200 && routes_asked < 2; i++) await wait(50);
        follow();
        await wait(300);
        release();
        for (let i = 0; i < 200 && !found; i++) await wait(50);
        await wait(300);
        said.lengths_lines = [...$("outcome").children].filter((element) => element.textContent.startsWith("Lengths")).length;
        said.net_lines = $("nets").querySelectorAll("small.found").length;
        """,
    )

    assert said["asked_after_loading"] == 0 and "could not be fetched" not in str(
        said["outcome_after_loading"]
    )
    assert said["lengths_lines"] == 1 and said["net_lines"] == 1


def test_the_page_shows_the_length_of_a_net_of_a_real_run(session, served, tmp_path):
    """The circuit of the tests routed as the page routes it, then the page of that run."""
    run_directory = tmp_path / "run"
    run_directory.mkdir()
    run = runs.Run(source="mine.py", arguments=(), directory=run_directory, process=Process())  # type: ignore[arg-type]
    result = child.result_of("mine.py", [f"--output-dir={tmp_path / 'out'}"])
    assert result.gds_file is not None
    found = child.found_by(result, "mine.py")
    assert found is not None
    child.write_found(found, run.found_file)
    child.write_whole(result, run.result_file)
    run.process.code = 0  # type: ignore[attr-defined]
    session.run = run

    document = _document(served, tmp_path / "profile")

    outcome = _text(document, "outcome")
    assert "In order" in outcome
    (total,) = re.findall(r"Lengths: 1 of 1 nets measured, (\d+\.\d{3}) um in all\.", outcome)
    assert "The check of the written file has no finding: the circuit is in it." in outcome
    (length,) = re.findall(r"(\d+\.\d{3}) um · 0 crossings", _one(document, "nets"))
    assert float(length) >= 116.619  # from (20, 0) to (120, 60): no route is shorter
    assert total == length  # the sum the server sent, of one net


# --- the gaps named after the smallest cut (issue 42) ------------------------------


def test_stop_on_the_page_ends_a_real_run_and_a_second_look_says_it_once(session, served, played):
    """The buttons of the page with a real process: "Route", then "Stop", then `follow` twice."""
    try:
        said = played(
            served,
            """
            $("route").click();
            for (let i = 0; i < 400 && $("stop").hidden; i++) await wait(25);
            said.while_running = {stop: !$("stop").hidden, route: $("route").disabled, load: $("load").disabled};
            $("stop").click();
            for (let i = 0; i < 400 && !$("progress").textContent.startsWith("Stopped"); i++) await wait(25);
            follow(); follow();
            await wait(1500);
            said.progress = $("progress").textContent;
            said.outcome = [...$("outcome").children].map((element) => element.textContent);
            said.after = {stop: !$("stop").hidden, route: $("route").disabled, load: $("load").disabled};
            said.server = $("server").hidden ? "" : $("server").textContent;
            """,
        )
        run = session.run
        assert run is not None
        state = run.state()
    finally:
        session.close()

    assert said["while_running"] == {"stop": True, "route": True, "load": True}
    assert str(said["progress"]).startswith("Stopped after ")
    (line,) = said["outcome"]  # type: ignore[misc]
    assert line.startswith("The run was stopped and has no result.")
    assert said["after"] == {"stop": False, "route": False, "load": False} and said["server"] == ""
    assert state["status"] == "stopped" and run.stop_asked


def test_a_request_that_is_never_answered_ends_at_its_limit_and_is_asked_again(
    session, served, played, tmp_path
):
    """A server that hangs: the request for the state of the run gets no answer at all, once."""
    _a_run_that_ended(session, tmp_path)

    said = played(
        served,
        """
        for (let i = 0; i < 400 && !routes; i++) await wait(50);   // the page has shown its run
        const real = window.fetch;
        let hung = 0, ended = 0, answered = 0;
        window.fetch = (path, options) => {
          if (path !== "/api/run") return real(path, options);
          if (hung) { answered += 1; return real(path, options); }
          hung += 1;
          // no answer, as from a process that is stopped: only the limit of the page ends it
          return new Promise((_answer, refuse) => {
            options.signal.addEventListener("abort", () => { ended += 1; refuse(new DOMException("aborted", "AbortError")); });
          });
        };
        const begun = Date.now();
        follow();
        for (let i = 0; i < 600 && !ended; i++) await wait(50);
        said.waited_ms = Date.now() - begun;
        await wait(100);
        said.server = $("server").hidden ? "" : $("server").textContent;
        said.progress = $("progress").textContent;
        said.route_disabled = $("route").disabled;
        for (let i = 0; i < 400 && !answered; i++) await wait(50);
        await wait(1000);
        said.hung = hung; said.ended = ended; said.answered = answered;
        said.progress_after = $("progress").textContent;
        said.outcome = $("outcome").textContent;
        said.server_after = $("server").hidden ? "" : $("server").textContent;
        """,
    )

    assert said["hung"] == 1 and said["ended"] == 1
    assert 10_000 <= said["waited_ms"] < 11_000  # type: ignore[operator]
    assert said["server"] == (
        "The server did not answer within 10 s. Its terminal shows whether it still runs."
    )
    assert "not known" in str(said["progress"]) and "Asking again" in str(said["progress"])
    assert said["route_disabled"] is False
    assert said["answered"] == 1 and str(said["progress_after"]).startswith("Ended after ")
    assert "In order" in str(said["outcome"]) and said["server_after"] == ""


def test_findings_are_listed_when_nothing_can_be_said_per_net(session, served, played, tmp_path):
    """What the run found has no row of a net and a finding of a net the circuit does not have."""
    gds = _a_run_that_ended(session, tmp_path)
    report = _report_of_n0(gds)
    report["connectivity"]["findings"][1]["nets"] = ["a net of another reading"]
    _found_out(session, gds, report)
    assert session.run is not None
    found = json.loads(session.run.found_file.read_text())
    found.update(
        nets=[],
        total_um=None,
        notes=["the nets of the circuit cannot be named, so nothing is said per net: x"],
    )
    session.run.found_file.write_text(json.dumps(found))

    said = played(
        served,
        """
        for (let i = 0; i < 200 && !found; i++) await wait(50);
        said.per_net = $("nets").querySelectorAll("small.found").length;
        said.listed = $("nets").children.length;
        said.outcome = [...$("outcome").children].map((element) => element.textContent);
        const findings = [...$("outcome").querySelectorAll("ul li")].filter((li) => li.tabIndex === 0);
        said.findings = findings.map((li) => li.firstChild.textContent);
        const before = [view.x, view.y, view.scale];
        findings[1].click();   // no place and no net of this circuit: nothing to show
        await wait(100);
        said.picked = picked;
        said.moved = [view.x, view.y, view.scale].some((value, i) => value !== before[i]);
        findings[0].click();   // a place: shown as ever
        await wait(100);
        said.view = [view.x, view.y];
        """,
    )

    assert said["per_net"] == 0 and said["listed"] == 1
    outcome = " | ".join(said["outcome"])  # type: ignore[arg-type]
    assert "the nets of the circuit cannot be named" in outcome and "Lengths:" not in outcome
    assert "has 2 findings" in outcome and "has no finding" not in outcome
    assert said["findings"] == ["meet_without_crossing", "not_connected"]
    assert said["picked"] is None and said["moved"] is False
    assert said["view"] == [60, 30]


def test_the_list_of_the_largest_circuit_says_of_every_net_what_was_found(
    session, served, played, tmp_path
):
    """The 2,176 nets of `benes_64x64_flat`, each with its second line; what was found is made up."""
    loaded = session.load("benes_64x64_flat")
    names = [net["name"] for net in loaded["nets"]]
    gds = _a_run_that_ended(session, tmp_path)
    rows = [
        {
            "net": name,
            "length_um": None if i % 500 == 0 else 100.0 + i,
            "pieces": 2 if i % 500 == 0 else 0,
            "pieces_um": 50.5 if i % 500 == 0 else None,
            "why": "the two ports are not joined by one polygon" if i % 500 == 0 else "",
            "crossings": i % 3,
            "connected": i != 7,
        }
        for i, name in enumerate(names)
    ]
    found = result_data(gds, "mine", circuit_of(("n0", "a,o2", "b,o1")))
    whole = [row["length_um"] for row in rows if row["length_um"] is not None]
    found.update(nets=rows, total_um=round(sum(whole), 3), notes=[], circuit_checked=True)  # type: ignore[typeddict-item]
    assert session.run is not None
    child.write_found(found, session.run.found_file)

    began = time.monotonic()
    said = played(
        served,
        """
        for (let i = 0; i < 400 && !found; i++) await wait(50);
        const lines = [...$("nets").querySelectorAll("small.found")];
        said.lines = lines.length; said.listed = $("nets").children.length;
        said.first = lines[0].textContent; said.second = lines[1].textContent; said.last = lines[lines.length - 1].textContent;
        said.amiss = [...$("nets").querySelectorAll("small.found.amiss")].map((small) => small.parentElement.dataset.name);
        said.titled = lines.filter((small) => small.title).length;
        said.outcome = [...$("outcome").children].map((element) => element.textContent);
        """,
    )
    took = time.monotonic() - began

    assert len(names) == 2176 and said["lines"] == said["listed"] == 2176
    assert (
        said["first"]
        == "no length: 2 pieces through a crossing grid, the pieces alone 50.500 um · 0 crossings"
    )
    assert said["second"] == "101.000 um · 1 crossing"
    assert said["last"] == "2275.000 um · 0 crossings"
    assert said["amiss"] == [names[7]] and said["titled"] == 5
    (lengths,) = [line for line in said["outcome"] if line.startswith("Lengths:")]  # type: ignore[union-attr]
    assert lengths.startswith(
        f"Lengths: 2171 of 2176 nets measured, {sum(whole):.3f} um in all. 5 nets run"
    )
    assert took < 30, f"the page of 2,176 nets took {took:.1f} s to show"
