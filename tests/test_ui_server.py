"""The server of the local page (`photonic_router.ui.server`), asked without a browser."""

from __future__ import annotations

import dataclasses
import os
import re
from pathlib import Path

import pytest

pytest.importorskip("starlette", reason="the optional extra `ui` is not installed")
pytest.importorskip("httpx", reason="the test client of starlette needs httpx")

from photonic_router import __main__ as program
from photonic_router.flow_stats import RoutingFlowStats
from photonic_router.run_result import result_of_run
from photonic_router.ui import child, server
from photonic_router.ui import run as runs
from photonic_router.ui.server import Session, address, circuits_to_pick, create_app, free_port
from starlette.testclient import TestClient

from tests.test_route_file import _CIRCUIT
from tests.test_ui_result_data import _report_beside
from tests.test_ui_routes_data import _written
from tests.test_ui_run import Process, Program


@pytest.fixture
def session() -> Session:
    return Session()


@pytest.fixture
def page(session: Session, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> TestClient:
    """A client that asks as the page does: from 127.0.0.1 and with the token."""
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    return TestClient(
        create_app(session), base_url="http://127.0.0.1", headers={"X-Token": session.token}
    )


@pytest.fixture
def started(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> list[runs.Run]:
    """Runs are started with a process that only stands for one; the list holds them."""
    made: list[runs.Run] = []

    def start(source: str, arguments: list[str]) -> runs.Run:
        directory = tmp_path / f"run{len(made)}"
        directory.mkdir()
        made.append(
            runs.Run(
                source=source, arguments=tuple(arguments), directory=directory, process=Process()
            )  # type: ignore[arg-type]
        )
        return made[-1]

    monkeypatch.setattr(runs, "start", start)
    return made


def _ends_with_a_layout(run: runs.Run, tmp_path: Path) -> Path:
    """Have the process of `run` end as one that wrote a layout with two routes."""
    gds = _written(tmp_path)
    result = result_of_run(RoutingFlowStats(benchmark_name="mine"), error=None)
    child.write_whole(dataclasses.replace(result, gds_file=gds), run.result_file)
    run.process.code = 0  # type: ignore[attr-defined]
    return gds


def test_the_page_is_a_shell_that_holds_nothing_of_its_session(page, session):
    """Second review of 256, point 1: the page is given without the token and without a token."""
    page.post("/api/circuit", json={"path": "mine.py"})
    stranger = TestClient(create_app(session), base_url="http://127.0.0.1")

    for answer in (page.get("/"), stranger.get("/"), stranger.get(f"/?token={session.token}")):
        assert answer.status_code == 200
        assert answer.headers["content-type"].startswith("text/html")
        assert session.token not in answer.text and "{{token}}" not in answer.text
        assert "mine.py" not in answer.text  # nothing of the loaded circuit either
        assert "set-cookie" not in answer.headers
        assert f'<script nonce="{_nonce(answer)}">' in answer.text
    assert "sessionStorage" in page.get("/").text and "history.replaceState" in page.get("/").text


def _nonce(answer) -> str:
    (nonce,) = set(re.findall(r"'nonce-([^']+)'", answer.headers["content-security-policy"]))
    return nonce


@pytest.mark.parametrize(
    "path", ["/api/circuit", "/api/circuits", "/api/form", "/api/run", "/api/routes", "/api/result"]
)
def test_a_request_without_the_token_is_refused(page, path):
    answer = page.get(path, headers={"X-Token": "guessed"})

    assert answer.status_code == 403
    assert "token" in answer.json()["error"]


@pytest.mark.parametrize("path", ["/api/circuit", "/api/run", "/api/run/stop", "/api/klayout"])
def test_nothing_is_loaded_started_stopped_or_opened_without_the_token(
    page, session, started, monkeypatch, path
):
    opened: list[Path] = []
    monkeypatch.setattr(runs, "open_in_klayout", opened.append)
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post(
        path, json={"path": "mine.py", "values": {}, "settings": ""}, headers={"X-Token": "guessed"}
    )

    assert answer.status_code == 403
    assert started == [] and opened == [] and session.run is None


_ROUTES_WITH_THE_TOKEN = [
    ("GET", "/api/circuits"),
    ("GET", "/api/circuit"),
    ("POST", "/api/circuit"),
    ("GET", "/api/form"),
    ("GET", "/api/run"),
    ("POST", "/api/run"),
    ("POST", "/api/run/stop"),
    ("GET", "/api/routes"),
    ("GET", "/api/result"),
    ("POST", "/api/klayout"),
]


@pytest.mark.parametrize(("method", "path"), _ROUTES_WITH_THE_TOKEN)
def test_the_token_in_the_address_of_a_request_or_in_a_cookie_opens_no_route(
    session, page, started, monkeypatch, method, path
):
    """Only the header counts: a browser sends an address and cookies of its own accord, no header."""
    opened: list[Path] = []
    monkeypatch.setattr(runs, "open_in_klayout", opened.append)
    page.post("/api/circuit", json={"path": "mine.py"})
    stranger = TestClient(
        create_app(session),
        base_url="http://127.0.0.1",
        cookies={"token": session.token, "photonic-router-page-80": session.token},
    )

    answer = stranger.request(
        method, f"{path}?token={session.token}", json=_FORM if method == "POST" else None
    )

    assert answer.status_code == 403 and "token" in answer.json()["error"]
    assert started == [] and opened == [] and session.run is None
    assert address(session, 8000) == f"http://127.0.0.1:8000/?token={session.token}"


_ROUTES = [
    ("GET", "/"),
    ("GET", "/api/circuits"),
    ("GET", "/api/circuit"),
    ("POST", "/api/circuit"),
    ("GET", "/api/form"),
    ("GET", "/api/run"),
    ("POST", "/api/run"),
    ("POST", "/api/run/stop"),
    ("GET", "/api/routes"),
    ("GET", "/api/result"),
    ("POST", "/api/klayout"),
]
_FORM = {"path": "mine.py", "values": {}, "settings": ""}


@pytest.mark.parametrize(("method", "path"), _ROUTES)
@pytest.mark.parametrize(
    "host", ["evil.example", "127.0.0.1.evil.example", "localhost.evil.example"]
)
def test_a_request_under_another_host_name_is_refused(
    session, page, started, monkeypatch, method, path, host
):
    opened: list[Path] = []
    monkeypatch.setattr(runs, "open_in_klayout", opened.append)
    other = TestClient(
        create_app(session), base_url=f"http://{host}", headers={"X-Token": session.token}
    )

    answer = other.request(method, path, json=_FORM if method == "POST" else None)

    assert answer.status_code == 403 and "127.0.0.1" in answer.json()["error"]
    assert session.circuit is None and started == [] and opened == []


@pytest.mark.parametrize(("method", "path"), _ROUTES_WITH_THE_TOKEN)
def test_a_request_with_no_token_at_all_is_refused(
    session, page, started, monkeypatch, method, path
):
    opened: list[Path] = []
    monkeypatch.setattr(runs, "open_in_klayout", opened.append)
    page.post("/api/circuit", json={"path": "mine.py"})
    stranger = TestClient(create_app(session), base_url="http://127.0.0.1")

    answer = stranger.request(method, path, json=_FORM if method == "POST" else None)

    assert answer.status_code == 403 and "token" in answer.json()["error"]
    assert started == [] and opened == [] and session.run is None


def test_every_answer_says_how_it_is_to_be_treated_and_the_page_what_it_may_do(page, session):
    """No address goes to another site, nothing is guessed a script, the page runs its own script only."""
    answers = [page.get("/"), page.get("/api/circuit"), page.get("/", headers={"X-Token": "no"})]

    for answer in answers:
        assert answer.headers["referrer-policy"] == "no-referrer"
        assert answer.headers["x-content-type-options"] == "nosniff"
    policy = answers[0].headers["content-security-policy"]
    (nonce,) = set(re.findall(r"'nonce-([^']+)'", policy))
    assert "default-src 'none'" in policy and "connect-src 'self'" in policy
    assert "unsafe" not in policy and "frame-ancestors 'none'" in policy
    html = answers[0].text
    assert f'<script nonce="{nonce}">' in html and f'<style nonce="{nonce}">' in html
    assert html.count("<script") == 1 and html.count("<style") == 1 and "{{nonce}}" not in html
    assert " style=" not in html and "innerHTML" not in html  # nothing the policy would refuse
    assert nonce not in page.get("/").headers["content-security-policy"]  # one per answer


def test_a_large_answer_is_compressed(page):
    answer = page.get("/", headers={"Accept-Encoding": "gzip"})

    assert answer.headers["content-encoding"] == "gzip"
    assert "content-encoding" not in page.get("/api/run").headers  # a few bytes


@pytest.mark.parametrize("path", ["/api/circuit", "/api/run"])
@pytest.mark.parametrize("body", [b"not json", b"\xff\xfe", b"", b"[1, 2]", b'"text"'])
def test_a_body_that_is_no_form_is_refused_and_is_no_error_of_the_server(page, started, path, body):
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post(path, content=body, headers={"Content-Type": "application/json"})

    assert answer.status_code == 400 and answer.json()["error"]
    assert started == []


def test_without_a_circuit_the_answer_says_so(page):
    assert page.get("/api/circuit").json() == {"source": None, "circuit": None}
    assert page.get("/api/image").status_code == 404  # the server draws nothing


def test_a_circuit_is_loaded_and_sent_as_data(page, session):
    answer = page.post("/api/circuit", json={"path": "mine.py"})

    assert answer.status_code == 200
    assert answer.json()["source"] == "mine.py"
    sent = answer.json()["circuit"]
    assert sent["name"] == "mine"
    assert [(i["name"], i["component"]) for i in sent["instances"]] == [
        ("a", "straight"),
        ("b", "straight"),
    ]
    assert sent["nets"] == [{"name": "n0", "from": "a,o2", "to": "b,o1"}]
    assert sent["warnings"] == []
    assert set(sent["kinds"]) == {i["kind"] for i in sent["instances"]}
    assert page.get("/api/circuit").json() == answer.json()


def test_a_circuit_that_cannot_be_read_is_said_and_the_loaded_one_stays(page, session):
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post("/api/circuit", json={"path": "not_there.py"})

    assert answer.status_code == 400
    assert answer.json()["kind"] == "CircuitError"
    assert "not_there.py" in answer.json()["error"]
    assert page.get("/api/circuit").json()["circuit"]["name"] == "mine"
    assert page.post("/api/circuit", json={"path": "  "}).status_code == 400


def test_the_page_draws_what_it_is_sent_and_asks_for_no_image(page):
    """The names the page reads are the names of the data (`circuit_data.py`)."""
    html = page.get("/").text

    assert "<canvas" in html and "/api/image" not in html and "<img" not in html
    for name in ("kinds", "instances", "nets", "warnings", "outline", "ports", "mirror", "angle"):
        assert f".{name}" in html, name


def test_the_circuits_offered_are_the_files_of_the_directory_then_the_benchmarks(tmp_path):
    for name in ("b.gds", "a.py", "_private.py", "notes.txt"):
        (tmp_path / name).write_text("")
    (tmp_path / "folder.py").mkdir()

    offered = circuits_to_pick(tmp_path)

    assert offered[:2] == ["a.py", "b.gds"]
    assert "benes_16x16" in offered[2:] and "__init__" not in offered


def test_a_free_port_is_a_port():
    assert 1024 <= free_port() <= 65535


def test_the_command_says_a_circuit_it_cannot_read_and_serves_nothing(
    tmp_path, monkeypatch, capsys
):
    monkeypatch.chdir(tmp_path)

    with pytest.raises(SystemExit) as ended:
        program.main(["ui", "not_there.py"])

    assert ended.value.code == 2
    assert "ui: " in capsys.readouterr().err


def test_a_token_beyond_ascii_is_refused_like_any_wrong_token(session, page):
    """Review of 255: comparing text beyond ASCII raised, and the answer was a 500."""
    stranger = TestClient(create_app(session), base_url="http://127.0.0.1")

    answer = stranger.get("/api/circuit", params={"token": "schl\u00fcssel"})

    assert answer.status_code == 403
    assert "token" in answer.json()["error"]


def test_a_circuit_with_a_net_at_a_port_the_layout_lacks_is_refused_with_its_class(page, session):
    """The page shows no circuit the run would refuse; the loaded one stays."""
    page.post("/api/circuit", json={"path": "mine.py"})
    Path("broken.py").write_text(_CIRCUIT.replace('p2="b,o1"', 'p2="b,o9"'))

    answer = page.post("/api/circuit", json={"path": "broken.py"})

    assert answer.status_code == 400
    assert answer.json()["kind"] == "CircuitContentError"
    assert "the layout has no b,o9" in answer.json()["error"]
    assert session.circuit is not None and session.circuit["name"] == "mine"


def test_a_package_missing_that_is_not_of_the_extra_is_not_called_the_extra(monkeypatch):
    """Review of 255: only starlette and uvicorn are what `pip install '...[ui]'` brings."""
    import builtins

    real_import = builtins.__import__

    def without(name: str, *args: object, **kwargs: object) -> object:
        if name == "photonic_router.ui" or name.startswith("photonic_router.ui."):
            raise ModuleNotFoundError("No module named 'klayout'", name="klayout")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", without)

    with pytest.raises(ModuleNotFoundError, match="klayout"):
        program.main(["ui"])


def test_the_extra_missing_is_said_with_the_way_to_install_it(monkeypatch, capsys):
    import builtins

    real_import = builtins.__import__

    def without(name: str, *args: object, **kwargs: object) -> object:
        if name == "photonic_router.ui" or name.startswith("photonic_router.ui."):
            raise ModuleNotFoundError("No module named 'uvicorn'", name="uvicorn")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", without)

    with pytest.raises(SystemExit) as ended:
        program.main(["ui"])

    assert ended.value.code == 2
    assert "uvicorn is not installed" in capsys.readouterr().err


def test_the_form_is_the_settings_of_the_page(page):
    fields = page.get("/api/form").json()["fields"]

    assert [field["flag"] for field in fields][:2] == ["bend-radius-um", "allow-45-degree-turns"]
    assert {field["group"] for field in fields} == {"technology", "task"}


def test_the_form_of_a_loaded_circuit_says_what_its_toml_sets(page):
    Path("mine.toml").write_text("[flags]\nbend-radius-um = 8.0\n")
    page.post("/api/circuit", json={"path": "mine.py"})

    (radius,) = [f for f in page.get("/api/form").json()["fields"] if f["flag"] == "bend-radius-um"]

    assert (radius["default"], radius["toml"]) == ("8.0", True)


def test_before_the_first_run_there_is_none(page):
    assert page.get("/api/run").json() == {"run": None}
    assert page.get("/api/routes").status_code == 404
    assert page.post("/api/klayout").status_code == 404
    assert page.post("/api/run/stop").json() == {"run": None}


def test_a_run_needs_a_circuit(page, started):
    answer = page.post("/api/run", json={"values": {}, "settings": ""})

    assert answer.status_code == 400 and "no circuit is loaded" in answer.json()["error"]
    assert started == []


def test_a_run_is_started_with_the_form_as_arguments_of_the_command_line(page, started):
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post(
        "/api/run",
        json={
            "values": {"bend-radius-um": "10", "crossings": ""},
            "settings": "router.search.astar_timeout_ms=2000",
        },
    )

    assert answer.status_code == 200 and answer.json()["run"]["status"] == "running"
    (run,) = started
    assert run.source == "mine.py"
    assert run.arguments == ("--bend-radius-um=10", "--set=router.search.astar_timeout_ms=2000")
    assert page.get("/api/run").json()["run"]["status"] == "running"


@pytest.mark.parametrize(
    "body",
    [
        {"values": {"debug-svgs": "true"}, "settings": ""},
        {"values": {}, "settings": "nonsense"},
        {"values": [], "settings": ""},
        {"settings": 3},
        ["not", "a", "form"],
    ],
)
def test_a_form_that_cannot_be_taken_starts_nothing(page, started, body):
    page.post("/api/circuit", json={"path": "mine.py"})

    assert page.post("/api/run", json=body).status_code == 400
    assert started == []


def test_one_session_has_one_run_and_its_circuit_stays_while_it_goes_on(page, session, started):
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})

    second = page.post("/api/run", json={"values": {}, "settings": ""})
    other = page.post("/api/circuit", json={"path": "benes_8x8"})

    assert second.status_code == 409 and other.status_code == 409
    assert "a run goes on" in other.json()["error"]
    assert len(started) == 1 and session.source == "mine.py"


def test_a_run_is_stopped_and_the_next_one_can_begin(page, started):
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})

    stopped = page.post("/api/run/stop").json()["run"]
    again = page.post("/api/run", json={"values": {}, "settings": ""})

    assert stopped["status"] == "stopped" and started[0].process.asked == ["terminate"]  # type: ignore[attr-defined]
    assert again.status_code == 200 and len(started) == 2
    assert not started[0].directory.exists()  # what the session kept of the run before


def test_the_routes_of_the_written_layout_are_sent_and_read_once(
    page, started, tmp_path, monkeypatch
):
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    assert page.get("/api/routes").status_code == 404  # the run goes on
    gds = _ends_with_a_layout(started[0], tmp_path)

    state = page.get("/api/run").json()["run"]
    routes = page.get("/api/routes").json()["routes"]
    gds.unlink()
    again = page.get("/api/routes").json()["routes"]

    assert state["status"] == "done" and state["result"]["gds_file"] == str(gds)
    assert sorted(piece["net"] for piece in routes) == ["n_a_to_b", "n_c_to_d__via1"]
    assert again == routes
    # the cell the layout has beyond the two components of the circuit
    assert [part["cell"] for part in page.get("/api/routes").json()["added"]] == ["piece"]


def test_loading_a_circuit_drops_the_run_of_the_one_before(page, session, started, tmp_path):
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    _ends_with_a_layout(started[0], tmp_path)

    page.post("/api/circuit", json={"path": "mine.py"})

    assert session.run is None and page.get("/api/routes").status_code == 404
    assert not started[0].directory.exists()


def test_the_button_opens_the_written_layout_once_and_nothing_else(
    page, started, tmp_path, monkeypatch
):
    opened: list[Path] = []
    program = Program()
    monkeypatch.setattr(runs, "open_in_klayout", lambda file: opened.append(file) or program)
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    assert page.post("/api/klayout").status_code == 404  # nothing is written yet
    gds = _ends_with_a_layout(started[0], tmp_path)

    first = page.post("/api/klayout", json={"path": "/etc/passwd"})
    second = page.post("/api/klayout")
    program.code = 0  # the user closed KLayout
    third = page.post("/api/klayout")

    assert first.json() == {"file": str(gds), "started": True}
    assert second.json() == {"file": str(gds), "started": False}  # no second window of one file
    assert third.json() == {"file": str(gds), "started": True}
    assert opened == [gds, gds]


def test_a_circuit_read_while_a_run_was_started_does_not_end_that_run(
    page, session, started, monkeypatch
):
    """Reading takes seconds: the check is made again when the circuit is put in (point 11)."""
    page.post("/api/circuit", json={"path": "mine.py"})
    real = server.read_circuit

    def read_while_a_run_is_started(source):
        circuit = real(source)
        session.start([])
        return circuit

    monkeypatch.setattr(server, "read_circuit", read_while_a_run_is_started)

    answer = page.post("/api/circuit", json={"path": "mine.py"})

    assert answer.status_code == 409 and "a run goes on" in answer.json()["error"]
    (run,) = started
    assert run.process.asked == [] and session.run is run and run.directory.exists()  # type: ignore[attr-defined]


def test_a_written_layout_that_cannot_be_read_is_said_and_is_no_error_of_the_server(
    page, started, tmp_path
):
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    gds = _ends_with_a_layout(started[0], tmp_path)
    gds.write_text("no layout any more")

    answer = page.get("/api/routes")

    assert answer.status_code == 200
    assert answer.json()["routes"] == [] and "cannot be read" in answer.json()["error"]


def test_a_result_file_that_is_no_result_is_a_state_of_the_run_with_every_request(page, started):
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    started[0].result_file.write_bytes(b"not a pickle")
    started[0].process.code = 0  # type: ignore[attr-defined]

    answers = [page.get("/api/run"), page.get("/api/run")]

    assert [answer.status_code for answer in answers] == [200, 200]
    assert answers[1].json()["run"]["status"] == "lost"
    assert "cannot be read" in answers[1].json()["run"]["note"]
    assert page.get("/api/routes").status_code == 404
    assert page.post("/api/klayout").status_code == 404


def test_without_klayout_the_button_names_the_file(page, started, tmp_path, monkeypatch):
    monkeypatch.setattr(runs.shutil, "which", lambda _program: None)
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    gds = _ends_with_a_layout(started[0], tmp_path)

    answer = page.post("/api/klayout")

    assert answer.status_code == 400 and str(gds) in answer.json()["error"]


def test_closing_the_session_ends_its_run(page, session, started):
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})

    session.close()

    assert started[0].process.asked == ["terminate"] and session.run is None  # type: ignore[attr-defined]


def test_the_page_asks_for_the_form_the_run_and_the_routes_it_draws(page):
    html = page.get("/").text

    for asked in (
        "/api/form",
        "/api/run",
        "/api/run/stop",
        "/api/routes",
        "/api/result",
        "/api/klayout",
    ):
        assert f'"{asked}"' in html, asked
    for name in (
        "stages",
        "note",
        "seconds",
        "status",
        "last_lines",
        "exit_code",
        "gds_file",
        "not_in_order",
    ):
        assert f".{name}" in html, name  # the names of `run.StateOfRun` and `run.ResultOfRun`
    for name in ("flag", "group", "kind", "default", "toml", "choices", "help"):
        assert f"field.{name}" in html, name  # the names of `form.Field`
    for name in ("points", "width", "net"):
        assert f"piece.{name}" in html, name  # the names of `routes_data.RoutePiece`
    assert "written.routes" in html and "written.added" in html and "part.box" in html
    assert "written.error" in html and ".started" in html
    assert "run.net" not in html  # where the router is within a stage is not said (point 3)
    for name in ("length_um", "pieces", "pieces_um", "why", "crossings", "connected"):
        assert f"row.{name}" in html, name  # the names of `result_data.NetOfResult`
    for name in ("name", "kind", "spread_um", "between", "within_tolerance", "declared_unmatched"):
        assert f"group.{name}" in html, name  # the names of `result_data.Group`
    for name in ("kind", "text", "nets", "at"):
        assert f"finding.{name}" in html, name  # the names of `result_data.Finding`
    for name in ("nets", "groups", "findings", "checked", "measure", "notes"):
        assert f"found.{name}" in html, name  # the names of `result_data.ResultData`


def test_the_form_says_when_what_is_set_beside_the_circuit_cannot_be_taken(page):
    page.post("/api/circuit", json={"path": "mine.py"})
    assert page.get("/api/form").json()["note"] == ""
    Path("mine.toml").write_text("[flags]\nbend-radius-um = 'abc'\n")

    form = page.get("/api/form").json()

    assert "abc" in form["note"] and len(form["fields"]) == 17
    assert "answer.note" in page.get("/").text


def test_routes_read_for_a_run_are_not_kept_for_the_run_that_followed(
    page, session, started, tmp_path, monkeypatch
):
    """Reading a layout takes seconds: a run started meanwhile must not get the routes of the one before."""
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    _ends_with_a_layout(started[0], tmp_path)
    real = server.written_data
    reads: list[Path] = []

    def read_while_the_next_run_starts(gds_file, placed):
        reads.append(gds_file)
        if len(reads) == 1:
            session.start(
                []
            )  # the first run has ended: a second is started while its layout is read
        return real(gds_file, placed)

    monkeypatch.setattr(server, "written_data", read_while_the_next_run_starts)

    of_the_first = session.written()

    assert of_the_first is not None and len(of_the_first["routes"]) == 2
    assert session.run is started[1]
    assert session.written() is None  # the second run wrote nothing yet; nothing was kept for it
    assert page.get("/api/routes").status_code == 404


def test_what_a_run_found_out_is_sent_and_read_once(page, started, tmp_path):
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    assert page.get("/api/result").status_code == 404  # the run goes on
    gds = _ends_with_a_layout(started[0], tmp_path)
    report = _report_beside(gds)

    found = page.get("/api/result").json()
    report.unlink()
    gds.unlink()
    again = page.get("/api/result").json()

    # the net of the circuit; the layout of the test holds no port of it, so it has no length
    assert [(row["net"], row["length_um"]) for row in found["nets"]] == [("n0", None)]
    assert [finding["kind"] for finding in found["findings"]] == [
        "meet_without_crossing",
        "not_connected",
    ]
    assert [group["name"] for group in found["groups"]] == ["combiner", "output_arrivals"]
    assert again == found


def test_a_layout_whose_report_is_of_an_earlier_run_is_said_with_the_result(
    page, started, tmp_path
):
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    gds = _ends_with_a_layout(started[0], tmp_path)
    report = _report_beside(gds)
    written = gds.stat().st_mtime_ns
    os.utime(report, ns=(written - 1_000_000_000, written - 1_000_000_000))

    found = page.get("/api/result").json()

    assert found["findings"] == [] and "older than the layout" in found["notes"][0]


def test_without_a_run_or_a_layout_nothing_was_found_out(page, started):
    assert page.get("/api/result").status_code == 404  # no circuit
    page.post("/api/circuit", json={"path": "mine.py"})
    assert page.get("/api/result").status_code == 404  # no run
    page.post("/api/run", json={"values": {}, "settings": ""})
    result = result_of_run(RoutingFlowStats(benchmark_name="mine"), error=None)
    child.write_whole(result, started[0].result_file)  # a run that ended and wrote no layout
    started[0].process.code = 0

    answer = page.get("/api/result")

    assert answer.status_code == 404 and "no run of this circuit" in answer.json()["error"]


def test_what_was_found_out_for_a_run_is_not_kept_for_the_run_that_followed(
    page, session, started, tmp_path, monkeypatch
):
    """Measuring a layout takes seconds: a run started meanwhile must not get the result of the one before."""
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    _ends_with_a_layout(started[0], tmp_path)
    real = server.result_data
    reads: list[Path] = []

    def read_while_the_next_run_starts(gds_file, name, nets):
        reads.append(gds_file)
        if len(reads) == 1:
            session.start([])  # the first run has ended: a second is started while it is measured
        return real(gds_file, name, nets)

    monkeypatch.setattr(server, "result_data", read_while_the_next_run_starts)

    of_the_first = session.found()

    assert of_the_first is not None and len(of_the_first["nets"]) == 1
    assert session.run is started[1]
    assert session.found() is None  # the second run wrote nothing yet; nothing was kept for it
    assert page.get("/api/result").status_code == 404
