"""The server of the local page (`photonic_router.ui.server`), asked without a browser."""

from __future__ import annotations

import dataclasses
from pathlib import Path

import pytest

pytest.importorskip("starlette", reason="the optional extra `ui` is not installed")
pytest.importorskip("httpx", reason="the test client of starlette needs httpx")

from photonic_router import __main__ as program
from photonic_router.flow_stats import RoutingFlowStats
from photonic_router.run_result import result_of_run
from photonic_router.ui import child
from photonic_router.ui import run as runs
from photonic_router.ui.server import Session, address, circuits_to_pick, create_app, free_port
from starlette.testclient import TestClient

from tests.test_route_file import _CIRCUIT
from tests.test_ui_routes_data import _written
from tests.test_ui_run import Process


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


def test_the_page_is_served_with_the_token_of_its_session(page, session):
    answer = page.get("/")

    assert answer.status_code == 200
    assert answer.headers["content-type"].startswith("text/html")
    assert f'const TOKEN = "{session.token}";' in answer.text
    assert "{{token}}" not in answer.text


@pytest.mark.parametrize(
    "path", ["/", "/api/circuit", "/api/circuits", "/api/form", "/api/run", "/api/routes"]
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


def test_the_token_is_also_taken_from_the_address(session, page):
    stranger = TestClient(create_app(session), base_url="http://127.0.0.1")

    assert stranger.get("/").status_code == 403
    assert stranger.get(f"/?token={session.token}").status_code == 200
    assert address(session, 8000) == f"http://127.0.0.1:8000/?token={session.token}"


def test_a_request_under_another_host_name_is_refused(session, page):
    other = TestClient(
        create_app(session), base_url="http://evil.example", headers={"X-Token": session.token}
    )

    assert other.get("/").status_code == 403
    assert other.post("/api/circuit", json={"path": "mine.py"}).status_code == 403
    assert session.circuit is None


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
            "settings": "router.search.timeout_s=30",
        },
    )

    assert answer.status_code == 200 and answer.json()["run"]["status"] == "running"
    (run,) = started
    assert run.source == "mine.py"
    assert run.arguments == ("--bend-radius-um", "10", "--set", "router.search.timeout_s=30")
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


def test_the_button_opens_the_written_layout_and_nothing_else(page, started, tmp_path, monkeypatch):
    opened: list[Path] = []
    monkeypatch.setattr(runs, "open_in_klayout", opened.append)
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    assert page.post("/api/klayout").status_code == 404  # nothing is written yet
    gds = _ends_with_a_layout(started[0], tmp_path)

    answer = page.post("/api/klayout", json={"path": "/etc/passwd"})

    assert answer.json() == {"opened": str(gds)} and opened == [gds]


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

    for asked in ("/api/form", "/api/run", "/api/run/stop", "/api/routes", "/api/klayout"):
        assert f'"{asked}"' in html, asked
    for name in (
        "stages",
        "net",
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
