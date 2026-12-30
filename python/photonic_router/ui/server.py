"""The server of the local page: one circuit, read, sent as data and routed.

`create_app(session)` is a Starlette application. Its routes:

    /                 the page
    /api/circuits     the circuits a user can pick
    /api/circuit      the circuit that is loaded (GET), load one (POST)
    /api/placement    save the loaded circuit with the instances the user
                      moved, turned or mirrored as a placement file, and
                      load that file (POST; `placing`)
    /api/changes      save the loaded circuit with the nets and instances
                      the user added or removed as a whole circuit (a GDS,
                      its netlist and its `.toml`), and load that (POST;
                      `changes`)
    /api/kinds        the kinds of the PDK a component can be added of, and
                      how many it does not offer and why (`pdk_kinds`)
    /api/kind         one of them as the page draws it (`?name=`)
    /api/form         the settings the page offers, with what a run of the
                      loaded circuit takes for each (`form.form_for`)
    /api/run          the run of the loaded circuit (GET), start one (POST)
    /api/run/stop     end the run that goes on (POST)
    /api/routes       the routes of the layout the last run wrote, and the
                      components it added
    /api/result       what the last run found out about that layout: per net
                      its length and crossings, the matched groups, the
                      findings of the file check (`result_data`), as the
                      process of the run wrote it
    /api/klayout      open that layout in KLayout (POST)

The page draws what it is sent (`circuit_data`, `routes_data`, `result_data`); the server
draws nothing. A run happens in a process of its own (`run`, `child`), so
that the server answers while it goes on and can end it. One session has
one circuit and one run.

Who may ask. The server reads and runs the Python file a request names,
as the command line does for its user, so a request has to come from
that user's page:

- every request for data or for an action carries the token of the
  session in the header `X-Token`. The address `serve` prints holds the
  token; the script of the page takes it from there and keeps it for
  its tab. The page itself is served without the token and holds
  nothing of the session. Another user of the same machine, and
  another service on another port of it, can reach 127.0.0.1 and do
  not have the token; a browser sends it to nobody of its own accord.
- the `Host` of a request is 127.0.0.1 or localhost. A page of another
  site whose name is made to resolve to 127.0.0.1 is refused by it.

Needs `starlette` and `uvicorn` (the optional extra `ui`).
"""

from __future__ import annotations

import importlib.util
import secrets
import signal
import socket
import subprocess
import sys
import threading
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import NamedTuple, NoReturn, TypedDict, cast

import tomllib
import uvicorn
from starlette.applications import Starlette
from starlette.concurrency import run_in_threadpool
from starlette.middleware import Middleware
from starlette.middleware.base import BaseHTTPMiddleware, RequestResponseEndpoint
from starlette.middleware.gzip import GZipMiddleware
from starlette.requests import Request
from starlette.responses import HTMLResponse, JSONResponse, Response
from starlette.routing import Route

from photonic_router.circuits import CircuitError, read_circuit
from photonic_router.circuits.placement_file import CIRCUIT, ENDING, is_a_finite_number
from photonic_router.ui import rules
from photonic_router.ui import run as runs
from photonic_router.ui.changes import Added, Changes, circuit_file_named, save_changed
from photonic_router.ui.circuit_data import CircuitData, circuit_data, placed_boxes
from photonic_router.ui.form import arguments_of, form_for
from photonic_router.ui.pdk_kinds import kind_of_the_pdk, kinds_of_the_pdk
from photonic_router.ui.placing import (
    PlacementThereError,
    Placing,
    Turn,
    file_named,
    placing_of,
    save_moves,
)
from photonic_router.ui.routes_data import Written, written_data

_PAGE = Path(__file__).with_name("page.html")
_ALLOWED_HOSTS = frozenset({"127.0.0.1", "localhost"})
#: Sent with every answer: no address of the page (it holds the token until
#: the page takes it out) goes to another site, and nothing is guessed to be
#: a script.
_HEADERS_OF_EVERY_ANSWER = {
    "Referrer-Policy": "no-referrer",
    "X-Content-Type-Options": "nosniff",
}
#: What the page may do: run its one script and use its one style sheet (both
#: carry the nonce of the answer), and ask this server. Nothing from elsewhere.
_POLICY_OF_THE_PAGE = (
    "default-src 'none'; script-src 'nonce-{nonce}'; style-src 'nonce-{nonce}'; "
    "connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'"
)
#: answers under this many bytes are not compressed
_COMPRESS_FROM_BYTES = 1024


@dataclass
class Session:
    """What one running page works on: the circuit that is loaded, and who may ask."""

    token: str = field(default_factory=lambda: secrets.token_urlsafe(16))
    #: the source the loaded circuit was read from, as the user gave it
    source: str | None = None
    #: the loaded circuit as the page draws it; None when none is loaded
    circuit: CircuitData | None = None
    #: what the page is told about placing the loaded circuit by hand; None when none is loaded
    placing: Placing | None = None
    #: the run of the loaded circuit: the one that goes on, or the last one; None before the first
    run: runs.Run | None = None
    _written: Written | None = None
    #: the file this session last opened in KLayout, and the program it started for it
    _klayout: tuple[Path, subprocess.Popen[bytes]] | None = None
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    def load(self, source: str) -> CircuitData:
        """Read the circuit `source` and make it the loaded one.

        `source` is a name, a Python file, a GDS or a placement file.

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
        circuit = read_circuit(source)
        data = circuit_data(circuit)
        placing = placing_of(
            source,
            circuit.schematic.placements,
            own_shapes=circuit.description is not None and circuit.description.own_shapes,
        )
        with self._lock:
            if self.run is not None:
                # reading took its time: a run that was started meanwhile is not ended for it
                if self.run.process.poll() is None:
                    raise RunGoesOnError("a run goes on; stop it before another circuit is loaded")
                self.run.discard()
            self.source, self.circuit, self.run, self._written = source, data, None, None
            self.placing = placing
        return data

    def save_placement(
        self,
        name: str,
        moves: dict[str, tuple[float, float]],
        directory: Path,
        *,
        replace: bool,
        turns: dict[str, tuple[float, bool]] | None = None,
    ) -> Path:
        """Save the loaded circuit with `moves` applied as a placement file and load that file.

        `name` is the file as the user names it (`placing.file_named`, from
        `directory`); `moves` is instance name to how far the page moved
        it, in micrometres; `turns` is instance name to the angle and
        the mirror the page now draws it with, for one that was turned
        or mirrored. The loaded circuit is not written; the file that is
        written becomes the loaded circuit, and the run of the one
        before is discarded with it.

        Raises:
            LookupError: no circuit is loaded.
            RunGoesOnError: a run goes on; the circuit it routes stays.
                Nothing is written, unless the run was started while
                the file was being written: then the file is there and
                is not loaded.
            CircuitError: the file cannot be named or written, or the
                moves do not fit the circuit; nothing is written and the
                loaded circuit stays.
            PlacementThereError: the file is there and `replace` is false.
        """
        with self._lock:
            source, drawn = self.source, self.circuit
        if source is None or drawn is None:
            raise LookupError("no circuit is loaded")
        if self.run_goes_on():
            raise RunGoesOnError("a run goes on; stop it before the placement is saved")
        target = file_named(name, directory)
        save_moves(
            source, moves, target, replace=replace, turns=_turns_as_drawn(drawn, moves, turns or {})
        )
        self.load(str(target))
        return target

    def save_changes(
        self,
        name: str,
        directory: Path,
        sent: ChangesAsSent,
    ) -> tuple[Path, tuple[str, ...]]:
        """Save the loaded circuit with the changes `sent` applied (nets and instances
        removed and added, moves and turns) as a whole circuit, and load it.

        A Python circuit is saved so when a net or an instance was added
        or removed; a circuit given as a GDS always, also for places
        alone.

        `name` is the circuit as the user names it
        (`changes.circuit_file_named`, in `directory`). The loaded
        circuit is not written, and no file is written over. The GDS
        that is written becomes the loaded circuit, and the run of the
        one before is discarded with it. Returns the file and what of the
        circuit the written form does not keep, in sentences.

        Raises:
            LookupError: no circuit is loaded.
            RunGoesOnError: a run goes on; nothing is written.
            CircuitError: the circuit cannot be named, a file of its
                name is there, or the changes do not fit the circuit or
                do not come back as they were given
                (`changes.save_changed`); nothing is written and the
                loaded circuit stays.
        """
        with self._lock:
            source, drawn = self.source, self.circuit
        if source is None or drawn is None:
            raise LookupError("no circuit is loaded")
        if self.run_goes_on():
            raise RunGoesOnError("a run goes on; stop it before the circuit is saved")
        target = circuit_file_named(name, directory)
        not_kept = save_changed(
            source,
            Changes(
                moves=sent.moves,
                turns=_turns_as_drawn(drawn, sent.moves, sent.turns),
                removed_nets=sent.removed_nets,
                drawn_nets=sent.drawn_nets,
                removed_instances=sent.removed_instances,
                added=_added_as_drawn(drawn, sent.added_instances),
            ),
            target,
        )
        self.load(str(target))
        return target, not_kept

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

    def found(self) -> str | None:
        """What the last run found out about the layout it wrote, as JSON text; None without one.

        The process of the run measured it and wrote it (`child`): the
        server reads a small file and measures nothing.
        """
        with self._lock:
            run = self.run
        return None if run is None else run.found()

    def open_in_klayout(self, gds_file: Path) -> bool:
        """Open `gds_file` in KLayout unless the KLayout this session started for it still runs.

        Returns whether a program was started. A press of the button after
        the first is then no second window of the same file.

        Raises:
            runs.NoKLayoutError: KLayout is not there, or ended as soon as it began.
        """
        with self._lock:
            if self._klayout is not None:
                file, program = self._klayout
                if file == gds_file and program.poll() is None:
                    return False
            self._klayout = (gds_file, runs.open_in_klayout(gds_file))
            return True

    def close(self) -> None:
        """End a run that goes on and remove what the session kept of its runs."""
        with self._lock:
            if self.run is not None:
                self.run.discard()
                self.run = None

    def described(self, saved: Path | None = None, not_kept: tuple[str, ...] = ()) -> JSONResponse:
        """The loaded circuit and its source for the page; `circuit` is null when none is loaded.

        `placing` says what the page needs for placing by hand, and `saved`
        the file an answer to saving wrote; `not_kept` is what of the circuit
        a file that was saved whole does not hold, in sentences.
        """
        with self._lock:
            return JSONResponse(
                {
                    "source": self.source,
                    "circuit": self.circuit,
                    "placing": None if self.placing is None else asdict(self.placing),
                    "saved": None if saved is None else str(saved),
                    "not_kept": list(not_kept),
                    # what the page checks a change by before it is saved (`rules.py`)
                    "rules": rules.for_the_page(),
                }
            )


class RunGoesOnError(RuntimeError):
    """The session has a run whose process lives, and what was asked needs it ended."""


def circuits_to_pick(directory: Path) -> list[str]:
    """The circuits a page offers: the files of `directory`, then the names of the benchmarks.

    A file is a `.py` or a `.gds` directly in `directory`, or a placement
    file there (a `.toml` that says `circuit` and is not the file beside
    a circuit of its name); a benchmark is a module of the package
    `benchmarks`, when that package can be found. Whether each one is a
    circuit that can be read is known when it is read.
    """
    files = sorted(
        path.name
        for path in directory.iterdir()
        if path.is_file()
        and not path.name.startswith("_")
        and (path.suffix in {".py", ".gds"} or _is_a_placement_file(path))
    )
    benchmarks: list[str] = []
    found = importlib.util.find_spec("benchmarks")
    if found is not None and found.submodule_search_locations:
        for location in found.submodule_search_locations:
            benchmarks += [
                path.stem for path in Path(location).glob("*.py") if not path.name.startswith("_")
            ]
    return [*files, *sorted(set(benchmarks))]


def _is_a_placement_file(path: Path) -> bool:
    """Whether `path` is offered as a placement file: a `.toml` that says `circuit` at its top
    and is not the file beside a circuit of its name.

    Whether its places can be taken is known when it is read, as for any
    circuit: a placement file with a mistake is offered, and loading it
    says the mistake. A `.toml` that is no TOML says nothing of itself
    and is not offered.
    """
    if path.suffix != ENDING or any(path.with_suffix(e).exists() for e in (".py", ".gds")):
        return False
    try:
        return CIRCUIT in tomllib.loads(path.read_text(encoding="utf-8"))
    except (ValueError, OSError):  # no TOML, no text, a number Python does not take
        return False


def _turns_as_drawn(
    drawn: CircuitData,
    moves: dict[str, tuple[float, float]],
    turns: dict[str, tuple[float, bool]],
) -> dict[str, Turn]:
    """Where the page draws each instance of `turns`: where `drawn` has it, plus its move, turned so.

    Raises:
        CircuitError: `turns` names an instance the circuit does not have.
    """
    instances = {instance["name"]: instance for instance in drawn["instances"]}
    as_drawn: dict[str, Turn] = {}
    for name, (angle, mirror) in turns.items():
        if name not in instances:
            raise CircuitError(f"the circuit has no instance '{name}'")
        instance = instances[name]
        dx, dy = moves.get(name, (0.0, 0.0))
        as_drawn[name] = Turn(
            x=instance["x"] + dx,
            y=instance["y"] + dy,
            angle=angle,
            mirror=mirror,
            cell_left=drawn["kinds"][instance["kind"]]["box"][0],
        )
    return as_drawn


class ChangesAsSent(NamedTuple):
    """What a request to save the circuit whole gives as its changes, each part checked for
    its form."""

    moves: dict[str, tuple[float, float]]
    turns: dict[str, tuple[float, bool]]
    removed_nets: tuple[str, ...]
    drawn_nets: tuple[tuple[str, str], ...]
    removed_instances: tuple[str, ...]
    added_instances: tuple[AddedAsDrawn, ...]


def _changes_of(body: _Body) -> ChangesAsSent | None:
    """The changes the request `body` gives; None when a part of it is not of its form."""
    moves = _moves_of(body.get("moves", {}))
    turns = _turns_of(body.get("turns"))
    removed_nets = _names_of(body.get("removed_nets"))
    drawn_nets = _drawn_nets_of(body.get("drawn_nets"))
    removed_instances = _names_of(body.get("removed_instances"))
    added_instances = _added_instances_of(body.get("added_instances"))
    if (
        moves is None
        or turns is None
        or removed_nets is None
        or drawn_nets is None
        or removed_instances is None
        or added_instances is None
    ):
        return None
    return ChangesAsSent(moves, turns, removed_nets, drawn_nets, removed_instances, added_instances)


#: what a request says of an added instance
_OF_A_COPY = {"name", "like", "x", "y", "angle", "mirror"}
_OF_A_KIND = {"name", "kind", "x", "y", "angle", "mirror"}


class AddedAsDrawn(NamedTuple):
    """An instance the page added, as a request gives it."""

    name: str
    #: the instance of the loaded circuit it is a copy of; "" for one of a kind of the PDK
    like: str
    #: the kind of the PDK it is of; "" for a copy
    kind: str
    #: where the origin of its cell is drawn, in micrometres
    x: float
    y: float
    #: degrees, counter-clockwise
    angle: float
    mirror: bool


def _added_as_drawn(drawn: CircuitData, added: tuple[AddedAsDrawn, ...]) -> tuple[Added, ...]:
    """The instances `added` with the edge of the cell their place is counted from.

    Raises:
        CircuitError: one is a copy of an instance the circuit does not have.
    """
    instances = {instance["name"]: instance for instance in drawn["instances"]}
    as_drawn: list[Added] = []
    for one in added:
        if one.kind:
            # refused there when the PDK does not offer it
            cell_left = kind_of_the_pdk(one.kind)["box"][0]
            as_drawn.append(
                Added(one.name, "", Turn(one.x, one.y, one.angle, one.mirror, cell_left), one.kind)
            )
            continue
        if one.like not in instances:
            raise CircuitError(
                f"the circuit has no instance '{one.like}', which '{one.name}' was to be a copy of"
            )
        cell_left = drawn["kinds"][instances[one.like]["kind"]]["box"][0]
        as_drawn.append(
            Added(one.name, one.like, Turn(one.x, one.y, one.angle, one.mirror, cell_left))
        )
    return tuple(as_drawn)


def _added_instances_of(given: object) -> tuple[AddedAsDrawn, ...] | None:
    """What a request gives as the instances that were added, checked; None for anything else.

    No `added_instances` at all is none added."""
    if given is None:
        return ()
    if not isinstance(given, list):
        return None
    added: list[AddedAsDrawn] = []
    for one in given:
        # a copy says `like`, one of a kind of the PDK says `kind`: one of the two
        if not isinstance(one, dict) or set(one) not in (_OF_A_COPY, _OF_A_KIND):
            return None
        name, mirror = one["name"], one["mirror"]
        like, kind = one.get("like", ""), one.get("kind", "")
        if not (isinstance(name, str) and isinstance(mirror, bool)):
            return None
        if not (isinstance(like, str) and isinstance(kind, str) and (like or kind)):
            return None
        if not all(is_a_finite_number(one[key]) for key in ("x", "y", "angle")):
            return None
        added.append(
            AddedAsDrawn(
                name, like, kind, float(one["x"]), float(one["y"]), float(one["angle"]), mirror
            )
        )
    return tuple(added)


def _turns_of(given: object) -> dict[str, tuple[float, bool]] | None:
    """What a request gives as the turns of its instances, checked; None for anything else.

    No `turns` at all is no turn."""
    if given is None:
        return {}
    if not isinstance(given, dict):
        return None
    turns: dict[str, tuple[float, bool]] = {}
    for instance, as_drawn in given.items():
        if not (isinstance(instance, str) and isinstance(as_drawn, list) and len(as_drawn) == 2):
            return None
        angle, mirror = as_drawn
        if not is_a_finite_number(angle) or not isinstance(mirror, bool):
            return None
        turns[instance] = (float(angle), mirror)
    return turns


def _moves_of(given: object) -> dict[str, tuple[float, float]] | None:
    """What a request gives as the moves of its instances, checked; None for anything else."""
    if not isinstance(given, dict):
        return None
    moves: dict[str, tuple[float, float]] = {}
    for instance, by in given.items():
        if not (isinstance(instance, str) and isinstance(by, list) and len(by) == 2):
            return None
        if not all(is_a_finite_number(value) for value in by):
            return None
        moves[instance] = (float(by[0]), float(by[1]))
    return moves


def _names_of(given: object) -> tuple[str, ...] | None:
    """What a request gives as the nets or the instances that were removed, checked; None for
    anything else.

    No such entry at all is none removed."""
    if given is None:
        return ()
    if not isinstance(given, list) or not all(isinstance(name, str) for name in given):
        return None
    return tuple(given)


def _drawn_nets_of(given: object) -> tuple[tuple[str, str], ...] | None:
    """What a request gives as the nets that were drawn, checked; None for anything else.

    No `drawn_nets` at all is none drawn."""
    if given is None:
        return ()
    if not isinstance(given, list):
        return None
    nets: list[tuple[str, str]] = []
    for ends in given:
        if not (
            isinstance(ends, list) and len(ends) == 2 and all(isinstance(end, str) for end in ends)
        ):
            return None
        nets.append((ends[0], ends[1]))
    return tuple(nets)


class _OnlyThePage(BaseHTTPMiddleware):
    """Refuse a request from another host name, and one for data or an action without the token.

    The page itself (`GET /`) is given to any request under the right host
    name: it is a shell that holds nothing of the session, no token and no
    circuit. Its script has the token from the address it was opened
    with, and every other route asks for it in the header `X-Token`.
    A token in the query of a request is not taken: an address is kept
    in histories and logs, and a browser sends no header of its own
    accord, so only the script of the page can make such a request.
    """

    def __init__(self, app: object, token: str) -> None:
        super().__init__(app)  # type: ignore[arg-type]
        self._token = token

    async def dispatch(self, request: Request, call_next: RequestResponseEndpoint) -> Response:
        answer = await self._answer(request, call_next)
        for name, value in _HEADERS_OF_EVERY_ANSWER.items():
            answer.headers.setdefault(name, value)
        return answer

    async def _answer(self, request: Request, call_next: RequestResponseEndpoint) -> Response:
        host = request.headers.get("host", "").rsplit(":", 1)[0]
        if host not in _ALLOWED_HOSTS:
            return JSONResponse({"error": "this server answers 127.0.0.1 only"}, status_code=403)
        if request.method == "GET" and request.url.path == "/":
            return await call_next(request)
        given = request.headers.get("x-token", "")
        # as bytes: `compare_digest` takes no text beyond ASCII
        if not secrets.compare_digest(given.encode(), self._token.encode()):
            return JSONResponse(
                {
                    "error": "the token of the session is missing; open the address the server printed"
                    " in its terminal"
                },
                status_code=403,
            )
        return await call_next(request)


class _Body(TypedDict, total=False):
    """What a request of the page may carry; each value is checked where it is used."""

    path: object
    values: object
    settings: object
    name: object
    moves: object
    replace: object


async def _form_of(request: Request) -> _Body | None:
    """The body of a request as the object it has to be; None for anything else, JSON or not."""
    try:
        body = await request.json()
    except ValueError:  # not JSON, or not text
        return None
    return cast(_Body, body) if isinstance(body, dict) else None


@dataclass(frozen=True)
class _Answers:
    """What the routes of one session answer; each method is the handler of one route."""

    session: Session
    #: where circuits are offered from
    directory: Path

    def page(self, _request: Request) -> Response:
        # the same for every session: the token is not in it
        nonce = secrets.token_urlsafe(16)
        return HTMLResponse(
            _PAGE.read_text(encoding="utf-8").replace("{{nonce}}", nonce),
            headers={
                "Cache-Control": "no-store",
                "Content-Security-Policy": _POLICY_OF_THE_PAGE.format(nonce=nonce),
            },
        )

    def circuits(self, _request: Request) -> Response:
        return JSONResponse({"circuits": circuits_to_pick(self.directory)})

    def circuit(self, _request: Request) -> Response:
        return self.session.described()

    async def load(self, request: Request) -> Response:
        body = await _form_of(request)
        source = str(body.get("path", "")).strip() if body is not None else ""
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

    async def save_placement(self, request: Request) -> Response:
        body = await _form_of(request)
        name = body.get("name") if body is not None else None
        moves = _moves_of(body.get("moves")) if body is not None else None
        turns = _turns_of(body.get("turns")) if body is not None else None
        replace = body.get("replace", False) if body is not None else None
        if (
            not isinstance(name, str)
            or not name.strip()
            or moves is None
            or turns is None
            or replace not in (True, False)
        ):
            return JSONResponse(
                {
                    "error": "a placement is saved with `name` (the file) and `moves` (instance "
                    "name to [dx, dy] in micrometres), and may hold `turns` (instance name "
                    "to [angle in degrees, mirror as true or false])"
                },
                400,
            )
        try:
            # the circuit is built to be saved and read again as what was saved
            saved = await run_in_threadpool(
                self.session.save_placement,
                name.strip(),
                moves,
                self.directory,
                replace=bool(replace),
                turns=turns,
            )
        except (CircuitError, LookupError) as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 400)
        except RunGoesOnError as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 409)
        except PlacementThereError as error:
            return JSONResponse(
                {"error": str(error), "kind": type(error).__name__, "there": True}, 409
            )
        return self.session.described(saved)

    async def save_changes(self, request: Request) -> Response:
        body = await _form_of(request)
        name = body.get("name") if body is not None else None
        sent = _changes_of(body) if body is not None else None
        if not isinstance(name, str) or not name.strip() or sent is None:
            return JSONResponse(
                {
                    "error": "a circuit is saved whole with `name` (of letters, digits and "
                    "'_'), and may hold `removed_nets` (names of nets), `drawn_nets` (pairs "
                    "of ends, each '<instance>,<port>'), `removed_instances` (names of "
                    "instances), `added_instances` (each with `name`, `like` or `kind`, `x`, "
                    "`y`, `angle` and `mirror`) and `moves` and `turns` as a placement does"
                },
                400,
            )
        try:
            # the circuit is built, written, read back and read again as what was saved
            saved, not_kept = await run_in_threadpool(
                self.session.save_changes, name.strip(), self.directory, sent
            )
        except (CircuitError, LookupError) as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 400)
        except RunGoesOnError as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 409)
        return self.session.described(saved, not_kept)

    async def kinds(self, _request: Request) -> Response:
        # the first asking builds every kind of the PDK once
        offered = await run_in_threadpool(kinds_of_the_pdk)
        return JSONResponse({"kinds": list(offered.offered), "not_offered": offered.not_offered})

    async def kind(self, request: Request) -> Response:
        try:
            data = await run_in_threadpool(kind_of_the_pdk, request.query_params.get("name", ""))
        except CircuitError as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 400)
        return JSONResponse(data)

    def form(self, _request: Request) -> Response:
        # for the loaded circuit: what its run takes, its `.toml` applied
        return JSONResponse(form_for(self.session.source))

    def state_of_run(self, _request: Request) -> Response:
        run = self.session.run
        return JSONResponse({"run": None if run is None else run.state()})

    async def start_run(self, request: Request) -> Response:
        body = await _form_of(request)
        values = body.get("values", {}) if body is not None else None
        settings = body.get("settings", "") if body is not None else None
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
        try:
            written = await run_in_threadpool(self.session.written)
        except (OSError, RuntimeError) as error:
            # the file is gone or is no layout: said to the page, which goes on without routes
            return JSONResponse(
                {"routes": [], "added": [], "error": f"the written layout cannot be read: {error}"}
            )
        if written is None:
            return JSONResponse({"error": "no run of this circuit has written a layout"}, 404)
        return JSONResponse({**written, "error": ""})

    def result(self, _request: Request) -> Response:
        found = self.session.found()
        if found is None:
            return JSONResponse(
                {"error": "no run of this circuit has said what it found out about a layout"}, 404
            )
        return Response(found, media_type="application/json")

    def klayout(self, _request: Request) -> Response:
        run = self.session.run
        result = None if run is None else run.result()
        if result is None or result.gds_file is None:
            return JSONResponse({"error": "no run of this circuit has written a layout"}, 404)
        try:
            started = self.session.open_in_klayout(result.gds_file)
        except runs.NoKLayoutError as error:
            return JSONResponse({"error": str(error), "kind": type(error).__name__}, 400)
        return JSONResponse({"file": str(result.gds_file), "started": started})


def create_app(session: Session, directory: Path | None = None) -> Starlette:
    """The application of one session; `directory` is where circuits are offered from."""
    answers = _Answers(session, directory or Path.cwd())
    return Starlette(
        routes=[
            Route("/", answers.page),
            Route("/api/circuits", answers.circuits),
            Route("/api/circuit", answers.circuit, methods=["GET"]),
            Route("/api/circuit", answers.load, methods=["POST"]),
            Route("/api/placement", answers.save_placement, methods=["POST"]),
            Route("/api/changes", answers.save_changes, methods=["POST"]),
            Route("/api/kinds", answers.kinds),
            Route("/api/kind", answers.kind),
            Route("/api/form", answers.form),
            Route("/api/run", answers.state_of_run, methods=["GET"]),
            Route("/api/run", answers.start_run, methods=["POST"]),
            Route("/api/run/stop", answers.stop_run, methods=["POST"]),
            Route("/api/routes", answers.routes),
            Route("/api/result", answers.result),
            Route("/api/klayout", answers.klayout, methods=["POST"]),
        ],
        middleware=[
            Middleware(_OnlyThePage, token=session.token),
            # the routes of a large circuit are megabytes of numbers
            Middleware(GZipMiddleware, minimum_size=_COMPRESS_FROM_BYTES),
        ],
    )


def free_port() -> int:
    """A port of 127.0.0.1 that is free now."""
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return int(probe.getsockname()[1])


def address(session: Session, port: int) -> str:
    """The address of the page of `session`, with its token."""
    return f"http://127.0.0.1:{port}/?token={session.token}"


def _end(asked: int, _frame: object) -> NoReturn:
    """The handler of a signal that asks the server to end: end as a program does."""
    raise SystemExit(128 + asked)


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
    server = uvicorn.Server(
        uvicorn.Config(create_app(session), host="127.0.0.1", port=port, log_level="warning")
    )
    hung_up: list[int] = []

    def hang_up(asked: int, _frame: object) -> None:
        # ask the server to end as it does for Ctrl+C; the exit follows below, outside its loop
        hung_up.append(asked)
        server.should_exit = True

    # Ctrl+C and SIGTERM are uvicorn's: it shuts down and then raises the signal again, which
    # for Ctrl+C is a KeyboardInterrupt. SIGTERM is made an exit for that moment, so that the
    # `finally` below runs. SIGHUP (the terminal was closed) uvicorn does not know.
    signal.signal(signal.SIGTERM, _end)
    signal.signal(signal.SIGHUP, hang_up)
    try:
        server.run()
    finally:
        session.close()  # a run that goes on ends with the server, and its directory goes
    if hung_up:
        raise SystemExit(128 + hung_up[0])
