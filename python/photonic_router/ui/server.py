"""The server of the local page: one circuit, read, sent as data and routed.

`create_app(session)` is a Starlette application. Its routes:

    /                 the page
    /api/circuits     the circuits a user can pick
    /api/circuit      the circuit that is loaded (GET), load one (POST)
    /api/form         the settings the page offers, with what a run of the
                      loaded circuit takes for each (`form.fields_for`)
    /api/run          the run of the loaded circuit (GET), start one (POST)
    /api/run/stop     end the run that goes on (POST)
    /api/routes       the routes of the layout the last run wrote, and the
                      components it added
    /api/klayout      open that layout in KLayout (POST)

The page draws what it is sent (`circuit_data`, `routes_data`); the server
draws nothing. A run happens in a process of its own (`run`, `child`), so
that the server answers while it goes on and can end it. One session has
one circuit and one run.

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
import secrets
import socket
import sys
import threading
from dataclasses import dataclass, field
from pathlib import Path

import uvicorn
from starlette.applications import Starlette
from starlette.concurrency import run_in_threadpool
from starlette.middleware import Middleware
from starlette.middleware.base import BaseHTTPMiddleware, RequestResponseEndpoint
from starlette.requests import Request
from starlette.responses import HTMLResponse, JSONResponse, Response
from starlette.routing import Route

from photonic_router.circuits import CircuitError, read_circuit
from photonic_router.ui import run as runs
from photonic_router.ui.circuit_data import CircuitData, circuit_data, placed_boxes
from photonic_router.ui.form import arguments_of, fields_for
from photonic_router.ui.routes_data import Written, written_data

_PAGE = Path(__file__).with_name("page.html")
_ALLOWED_HOSTS = frozenset({"127.0.0.1", "localhost"})


@dataclass
class Session:
    """What one running page works on: the circuit that is loaded, and who may ask."""

    token: str = field(default_factory=lambda: secrets.token_urlsafe(16))
    #: the source the loaded circuit was read from, as the user gave it
    source: str | None = None
    #: the loaded circuit as the page draws it; None when none is loaded
    circuit: CircuitData | None = None
    #: the run of the loaded circuit: the one that goes on, or the last one; None before the first
    run: runs.Run | None = None
    _written: Written | None = None
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    def load(self, source: str) -> CircuitData:
        """Read the circuit `source` (a name, a Python file or a GDS) and make it the loaded one.

        The last run belongs to the circuit that was loaded before and is
        discarded with it; the layout it wrote stays where it was written.

        Raises:
            CircuitError: the circuit cannot be read, or a net of it ends
                where the layout has no port; the circuit that was loaded
                before stays.
            RunGoesOnError: a run goes on; the circuit it routes stays.
        """
        if self.run_goes_on():
            raise RunGoesOnError("a run goes on; stop it before another circuit is loaded")
        data = circuit_data(read_circuit(source))
        with self._lock:
            if self.run is not None:
                self.run.discard()
            self.source, self.circuit, self.run, self._written = source, data, None, None
        return data

    def run_goes_on(self) -> bool:
        """Whether the process of a run lives."""
        with self._lock:
            return self.run is not None and self.run.process.poll() is None

    def start(self, arguments: list[str]) -> runs.Run:
        """Start a run of the loaded circuit with the arguments of the command line `arguments`.

        Raises:
            LookupError: no circuit is loaded.
            RunGoesOnError: a run goes on already; one session has one run.
        """
        with self._lock:
            if self.source is None:
                raise LookupError("no circuit is loaded")
            if self.run is not None:
                if self.run.process.poll() is None:
                    raise RunGoesOnError("a run goes on; stop it before the next one")
                self.run.discard()
            self.run, self._written = runs.start(self.source, arguments), None
            return self.run

    def written(self) -> Written | None:
        """What the last run wrote, as the page draws it; None when it wrote no layout.

        Read from the file once per run.
        """
        with self._lock:
            run, circuit = self.run, self.circuit
            if run is None or circuit is None:
                return None
            if self._written is not None:
                return self._written
        result = run.result()
        if result is None or result.gds_file is None:
            return None
        written = written_data(result.gds_file, placed_boxes(circuit))
        with self._lock:
            if self.run is run:
                self._written = written
        return written

    def close(self) -> None:
        """End a run that goes on and remove what the session kept of its runs."""
        with self._lock:
            if self.run is not None:
                self.run.discard()
                self.run = None

    def described(self) -> JSONResponse:
        """The loaded circuit and its source for the page; `circuit` is null when none is loaded."""
        with self._lock:
            return JSONResponse({"source": self.source, "circuit": self.circuit})


class RunGoesOnError(RuntimeError):
    """The session has a run whose process lives, and what was asked needs it ended."""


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


@dataclass(frozen=True)
class _Answers:
    """What the routes of one session answer; each method is the handler of one route."""

    session: Session
    #: where circuits are offered from
    directory: Path

    def page(self, _request: Request) -> Response:
        html = _PAGE.read_text(encoding="utf-8").replace("{{token}}", self.session.token)
        return HTMLResponse(html, headers={"Cache-Control": "no-store"})

    def circuits(self, _request: Request) -> Response:
        return JSONResponse({"circuits": circuits_to_pick(self.directory)})

    def circuit(self, _request: Request) -> Response:
        return self.session.described()

    async def load(self, request: Request) -> Response:
        body = await request.json()
        source = str(body.get("path", "")).strip() if isinstance(body, dict) else ""
        if not source:
            return JSONResponse({"error": "no circuit was named", "kind": "CircuitError"}, 400)
        try:
            # read in a worker: a large circuit must not hold the other requests
            await run_in_threadpool(self.session.load, source)
        except CircuitError as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 400)
        except RunGoesOnError as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 409)
        return self.session.described()

    def form(self, _request: Request) -> Response:
        # for the loaded circuit: what its run takes, its `.toml` applied
        return JSONResponse({"fields": fields_for(self.session.source)})

    def state_of_run(self, _request: Request) -> Response:
        run = self.session.run
        return JSONResponse({"run": None if run is None else run.state()})

    async def start_run(self, request: Request) -> Response:
        body = await request.json()
        values = body.get("values", {}) if isinstance(body, dict) else None
        settings = body.get("settings", "") if isinstance(body, dict) else None
        if not isinstance(values, dict) or not isinstance(settings, str):
            return JSONResponse({"error": "a run is asked for with `values` and `settings`"}, 400)
        try:
            run = self.session.start(arguments_of(values, settings))
        except (ValueError, LookupError) as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 400)
        except RunGoesOnError as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 409)
        return JSONResponse({"run": run.state()})

    async def stop_run(self, _request: Request) -> Response:
        run = self.session.run
        if run is not None:
            # ending a process can take seconds; the other requests go on
            await run_in_threadpool(run.stop)
        return JSONResponse({"run": None if run is None else run.state()})

    async def routes(self, _request: Request) -> Response:
        # reading a large layout takes seconds; the other requests go on
        written = await run_in_threadpool(self.session.written)
        if written is None:
            return JSONResponse({"error": "no run of this circuit has written a layout"}, 404)
        return JSONResponse(written)

    def klayout(self, _request: Request) -> Response:
        run = self.session.run
        result = None if run is None else run.result()
        if result is None or result.gds_file is None:
            return JSONResponse({"error": "no run of this circuit has written a layout"}, 404)
        try:
            runs.open_in_klayout(result.gds_file)
        except runs.NoKLayoutError as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 400)
        return JSONResponse({"opened": str(result.gds_file)})


def create_app(session: Session, directory: Path | None = None) -> Starlette:
    """The application of one session; `directory` is where circuits are offered from."""
    answers = _Answers(session, directory or Path.cwd())
    return Starlette(
        routes=[
            Route("/", answers.page),
            Route("/api/circuits", answers.circuits),
            Route("/api/circuit", answers.circuit, methods=["GET"]),
            Route("/api/circuit", answers.load, methods=["POST"]),
            Route("/api/form", answers.form),
            Route("/api/run", answers.state_of_run, methods=["GET"]),
            Route("/api/run", answers.start_run, methods=["POST"]),
            Route("/api/run/stop", answers.stop_run, methods=["POST"]),
            Route("/api/routes", answers.routes),
            Route("/api/klayout", answers.klayout, methods=["POST"]),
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
    try:
        uvicorn.run(create_app(session), host="127.0.0.1", port=port, log_level="warning")
    finally:
        session.close()  # a run that goes on ends with the server
