"""The server of the local page (`photonic_router.ui.server`), asked without a browser."""

from __future__ import annotations

import struct
from pathlib import Path

import pytest

pytest.importorskip("starlette", reason="the optional extra `ui` is not installed")
pytest.importorskip("httpx", reason="the test client of starlette needs httpx")

from photonic_router import __main__ as program
from photonic_router.ui.server import Session, address, circuits_to_pick, create_app, free_port
from starlette.testclient import TestClient

from tests.test_route_file import _CIRCUIT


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


def test_the_page_is_served_with_the_token_of_its_session(page, session):
    answer = page.get("/")

    assert answer.status_code == 200
    assert answer.headers["content-type"].startswith("text/html")
    assert f'const TOKEN = "{session.token}";' in answer.text
    assert "{{token}}" not in answer.text


@pytest.mark.parametrize("path", ["/", "/api/circuit", "/api/circuits", "/api/image"])
def test_a_request_without_the_token_is_refused(page, path):
    answer = page.get(path, headers={"X-Token": "guessed"})

    assert answer.status_code == 403
    assert "token" in answer.json()["error"]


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
    assert session.view is None


def test_without_a_circuit_the_description_says_so_and_there_is_no_image(page):
    assert page.get("/api/circuit").json() == {"name": None}
    assert page.get("/api/image").status_code == 404


def test_a_circuit_is_loaded_and_described(page, session):
    answer = page.post("/api/circuit", json={"path": "mine.py"})

    assert answer.status_code == 200
    described = answer.json()
    assert described["name"] == "mine" and described["source"] == "mine.py"
    assert [i["name"] for i in described["instances"]] == ["a", "b"]
    assert described["instances"][0]["component"] == "straight"
    assert described["nets"] == [
        {
            "name": "n0",
            "from": "a,o2",
            "to": "b,o1",
            "line": pytest.approx([20.0, 0.0, 120.0, 60.0]),
        }
    ]
    assert described["warnings"] == []
    assert len(described["box"]) == 4
    assert page.get("/api/circuit").json() == described


def test_a_circuit_that_cannot_be_read_is_said_and_the_loaded_one_stays(page, session):
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post("/api/circuit", json={"path": "not_there.py"})

    assert answer.status_code == 400
    assert answer.json()["kind"] == "CircuitError"
    assert "not_there.py" in answer.json()["error"]
    assert page.get("/api/circuit").json()["name"] == "mine"
    assert page.post("/api/circuit", json={"path": "  "}).status_code == 400


def test_an_image_is_a_png_of_the_size_asked_for_and_says_what_it_shows(page):
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.get(
        "/api/image", params={"x0": 0, "y0": 0, "x1": 100, "y1": 50, "w": 320, "h": 200}
    )

    assert answer.status_code == 200
    assert answer.headers["content-type"] == "image/png"
    assert struct.unpack(">II", answer.content[16:24]) == (320, 200)
    shown = [float(value) for value in answer.headers["x-box"].split(",")]
    assert shown == pytest.approx([0.0, -6.25, 100.0, 56.25])


def test_an_image_without_a_box_shows_the_whole_circuit(page):
    box = page.post("/api/circuit", json={"path": "mine.py"}).json()["box"]

    answer = page.get("/api/image", params={"w": 300, "h": 300})

    shown = [float(value) for value in answer.headers["x-box"].split(",")]
    assert shown[0] <= box[0] + 1e-6 and shown[2] >= box[2] - 1e-6
    assert shown[2] - shown[0] == pytest.approx(shown[3] - shown[1])


def test_an_image_asked_for_with_words_is_a_wrong_request(page):
    page.post("/api/circuit", json={"path": "mine.py"})

    assert page.get("/api/image", params={"w": "wide"}).status_code == 400
    assert page.get("/api/image", params={"x0": 0}).status_code == 400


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


@pytest.mark.parametrize("x0", ["nan", "inf", "-inf"])
def test_an_image_of_a_box_that_is_not_finite_is_a_wrong_request(page, x0):
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.get("/api/image", params={"x0": x0, "y0": 0, "x1": 10, "y1": 10})

    assert answer.status_code == 400


def test_a_circuit_with_a_net_at_a_port_the_layout_lacks_is_refused_with_its_class(page, session):
    """The page shows no circuit the run would refuse; the loaded one stays."""
    page.post("/api/circuit", json={"path": "mine.py"})
    Path("broken.py").write_text(_CIRCUIT.replace('p2="b,o1"', 'p2="b,o9"'))

    answer = page.post("/api/circuit", json={"path": "broken.py"})

    assert answer.status_code == 400
    assert answer.json()["kind"] == "CircuitContentError"
    assert "the layout has no b,o9" in answer.json()["error"]
    assert session.view is not None and session.view.name == "mine"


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
