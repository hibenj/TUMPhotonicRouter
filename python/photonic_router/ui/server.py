"""The server of the local page: one circuit, read and drawn on request.

`create_app(session)` is a Starlette application with five routes: the
page, the circuits a user can pick (`/api/circuits`), the circuit that
is loaded (`/api/circuit`, read with GET and loaded with POST) and an
image of it (`/api/image`).

Who may ask. The server reads and runs the Python file a request names,
as the command line does for its user, so a request has to come from
that user's page:

- every request carries the token of the session, in the header
  `X-Token` or in the query (`?token=`); the address `serve` prints
  holds it. Another user of the same machine can reach 127.0.0.1 and
  does not have the token.
- the `Host` of a request is 127.0.0.1 or localhost. A page of another
  site whose name is made to resolve to 127.0.0.1 is refused by it.

Needs `starlette` and `uvicorn` (the optional extra `ui`).
"""

from __future__ import annotations

import importlib.util
import math
import secrets
import socket
import sys
import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import TypedDict

import uvicorn
from starlette.applications import Starlette
from starlette.concurrency import run_in_threadpool
from starlette.middleware import Middleware
from starlette.middleware.base import BaseHTTPMiddleware, RequestResponseEndpoint
from starlette.requests import Request
from starlette.responses import HTMLResponse, JSONResponse, Response
from starlette.routing import Route

from photonic_router.circuits import CircuitError, read_circuit
from photonic_router.ui.view import Box, CircuitView

_PAGE = Path(__file__).with_name("page.html")
_ALLOWED_HOSTS = frozenset({"127.0.0.1", "localhost"})
#: the size of an image when a request names none
_DEFAULT_PIXELS = (1200, 700)


@dataclass
class Session:
    """What one running page works on: the circuit that is loaded, and who may ask."""

    token: str = field(default_factory=lambda: secrets.token_urlsafe(16))
    #: the source the loaded circuit was read from, as the user gave it
    source: str | None = None
    view: CircuitView | None = None
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    def load(self, source: str) -> CircuitView:
        """Read the circuit `source` (a name, a Python file or a GDS) and make it the loaded one.

        Raises:
            CircuitError: the circuit cannot be read; the circuit that was
                loaded before stays.
        """
        view = CircuitView(read_circuit(source))
        with self._lock:
            self.source, self.view = source, view
        return view


class _InstanceEntry(TypedDict):
    name: str
    component: str
    box: list[float]


_NetEntry = TypedDict("_NetEntry", {"name": str, "from": str, "to": str, "line": list[float]})


class _Description(TypedDict, total=False):
    """The loaded circuit as the page lists it; without a circuit only `name`, which is null."""

    name: str | None
    source: str | None
    box: list[float]
    instances: list[_InstanceEntry]
    nets: list[_NetEntry]
    warnings: list[str]


def _description(session: Session) -> _Description:
    """The loaded circuit as the page lists it; `name` is null when none is loaded."""
    view = session.view
    if view is None:
        return {"name": None}
    return {
        "name": view.name,
        "source": session.source,
        "box": view.box.as_list(),
        "instances": [
            {"name": instance.name, "component": instance.component, "box": instance.box.as_list()}
            for instance in view.instances
        ],
        "nets": [
            {"name": net.name, "from": net.source, "to": net.target, "line": net.line.as_list()}
            for net in view.nets
        ],
        "warnings": list(view.warnings),
    }


def circuits_to_pick(directory: Path) -> list[str]:
    """The circuits a page offers: the files of `directory`, then the names of the benchmarks.

    A file is a `.py` or a `.gds` directly in `directory`; a benchmark is a
    module of the package `benchmarks`, when that package can be found.
    Whether each one is a circuit is known when it is read.
    """
    files = sorted(
        path.name
        for path in directory.iterdir()
        if path.is_file() and path.suffix in {".py", ".gds"} and not path.name.startswith("_")
    )
    benchmarks: list[str] = []
    found = importlib.util.find_spec("benchmarks")
    if found is not None and found.submodule_search_locations:
        for location in found.submodule_search_locations:
            benchmarks += [
                path.stem for path in Path(location).glob("*.py") if not path.name.startswith("_")
            ]
    return [*files, *sorted(set(benchmarks))]


class _OnlyThePage(BaseHTTPMiddleware):
    """Refuse a request without the token of the session or from another host name."""

    def __init__(self, app: object, token: str) -> None:
        super().__init__(app)  # type: ignore[arg-type]
        self._token = token

    async def dispatch(self, request: Request, call_next: RequestResponseEndpoint) -> Response:
        host = request.headers.get("host", "").rsplit(":", 1)[0]
        if host not in _ALLOWED_HOSTS:
            return JSONResponse({"error": "this server answers 127.0.0.1 only"}, status_code=403)
        given = request.headers.get("x-token") or request.query_params.get("token") or ""
        # as bytes: `compare_digest` takes no text beyond ASCII
        if not secrets.compare_digest(given.encode(), self._token.encode()):
            return JSONResponse(
                {
                    "error": "the token of the session is missing; open the address the server printed"
                },
                status_code=403,
            )
        return await call_next(request)


def _coordinate(text: str) -> float:
    """A coordinate of the layout as a request names it.

    Raises:
        ValueError: `text` is no number, or one that is not finite.
    """
    value = float(text)
    if not math.isfinite(value):
        raise ValueError(f"{text} is not a coordinate")
    return value


def create_app(session: Session, directory: Path | None = None) -> Starlette:
    """The application of one session; `directory` is where circuits are offered from."""
    directory = directory or Path.cwd()

    def page(_request: Request) -> Response:
        html = _PAGE.read_text(encoding="utf-8").replace("{{token}}", session.token)
        return HTMLResponse(html, headers={"Cache-Control": "no-store"})

    def circuits(_request: Request) -> Response:
        return JSONResponse({"circuits": circuits_to_pick(directory)})

    def circuit(_request: Request) -> Response:
        return JSONResponse(_description(session))

    async def load(request: Request) -> Response:
        body = await request.json()
        source = str(body.get("path", "")).strip() if isinstance(body, dict) else ""
        if not source:
            return JSONResponse({"error": "no circuit was named", "kind": "CircuitError"}, 400)
        try:
            # read in a worker: a large circuit must not hold the other requests
            await run_in_threadpool(session.load, source)
        except CircuitError as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 400)
        return JSONResponse(_description(session))

    def image(request: Request) -> Response:
        view = session.view
        if view is None:
            return JSONResponse({"error": "no circuit is loaded"}, status_code=404)
        query = request.query_params
        try:
            box = (
                Box(*(_coordinate(query[key]) for key in ("x0", "y0", "x1", "y1")))
                if "x0" in query
                else view.box
            )
            width = int(query.get("w", _DEFAULT_PIXELS[0]))
            height = int(query.get("h", _DEFAULT_PIXELS[1]))
        except (KeyError, ValueError):
            return JSONResponse({"error": "x0, y0, x1, y1, w and h are numbers"}, status_code=400)
        png, shown = view.image(box, width, height)
        return Response(
            png,
            media_type="image/png",
            headers={
                "X-Box": ",".join(repr(value) for value in shown.as_list()),
                "Cache-Control": "no-store",
            },
        )

    return Starlette(
        routes=[
            Route("/", page),
            Route("/api/circuits", circuits),
            Route("/api/circuit", circuit, methods=["GET"]),
            Route("/api/circuit", load, methods=["POST"]),
            Route("/api/image", image),
        ],
        middleware=[Middleware(_OnlyThePage, token=session.token)],
    )


def free_port() -> int:
    """A port of 127.0.0.1 that is free now."""
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return int(probe.getsockname()[1])


def address(session: Session, port: int) -> str:
    """The address of the page of `session`, with its token."""
    return f"http://127.0.0.1:{port}/?token={session.token}"


def serve(source: str | None = None, port: int = 0) -> None:
    """Serve the page on 127.0.0.1 until the process is interrupted.

    `source` is loaded first when it is given. `port` 0 takes a free one.
    The address is printed and no browser is opened.

    Raises:
        CircuitError: `source` cannot be read; nothing is served.
    """
    session = Session()
    if source:
        session.load(source)
    port = port or free_port()
    # the one line a user needs, as the program's output and not as a log record
    sys.stdout.write(f"photonic router page: {address(session, port)}\n")
    sys.stdout.write("(no browser is opened; Ctrl+C ends the server)\n")
    sys.stdout.flush()
    uvicorn.run(create_app(session), host="127.0.0.1", port=port, log_level="warning")
