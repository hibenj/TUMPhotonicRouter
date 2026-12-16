"""A seam for looking at what a routing session's phases hand on.

`observe_stages(observer)` is a context manager; while it is open, every
session of the current context calls `observer(stage, settings, product)`
after each phase it reports (`notify`). Outside it `notify` does nothing,
so a normal run pays one lookup per phase.

The logic harness (`photonic_router.logic_checks`, `scripts/logic_check.py`)
is the reader: it checks the product of a phase and raises `StopAfterStage`
from the observer once it has seen the last phase it has checks for, which
ends the session without routing. The caller that opened `observe_stages`
catches it.

Stages reported so far, with their product:

- `"loaded"`: the `LoadedDesign` of the flow, the schematic and its placed
  layout before anything is routed; reported without session settings
- `"obstacle_map"`: phase 1's `ObstacleContext`
- `"router_setup"`: the `SessionState` after phase 2
- `"handoff"`: the `SessionState` after phase 5, before the dispatch
- `"routed"`: the `SessionState` after phase 6, the kernel batch: every net
  has its committed route, no end is corrected yet
- `"records"`: the `RoutedRecords` after phase 7 and the optional detour
  pass: the routed net records with their ends corrected to the ports
- `"verified"`: the `VerifiedRecords` after phase 8: the records after the
  repair loops and the realized crossings that are still illegal. A session
  that routes nets again after `run` (`RouteNetsRustSession.reroute`, for a
  room claim of the path-length matching) reports `"records"` and
  `"verified"` again with the new records, as replacements of its earlier
  reports (`replaces_earlier_report`); `"routed"` is the first batch only
- `"realized"`: the `RealizedNets` of `route_match_and_realize`, after the
  session, the path-length matching and the realization into polygons;
  reported without session settings (`None`)
- `"checked"`: the routed layout after the flow's final check of the
  geometry (`verify_photonic_routing` and the crossing report), before the
  electrical routing and before anything is written; reported without
  session settings. A layout that fails the check does not get here: the
  flow raises.
- `"electrical"`: the `ElectricalRoutingResult` of the flow's electrical
  step, when the run routes the heaters; reported without session settings
- `"done"`: the routed layout when every stage has run, before the debug
  pictures and before the layout is written or shown
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from contextlib import contextmanager
from contextvars import ContextVar
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from photonic_router.routing.settings import SessionSettings

StageObserver = Callable[[str, "SessionSettings | None", object], None]

_OBSERVER: ContextVar[StageObserver | None] = ContextVar("stage_observer", default=None)
_REPLACES: ContextVar[bool] = ContextVar("stage_report_replaces", default=False)


class StopAfterStage(Exception):
    """Raised by an observer to end the session after the stage it was called for."""


@contextmanager
def observe_stages(observer: StageObserver) -> Iterator[None]:
    """Call `observer` after every reported phase of the sessions run inside the block."""
    token = _OBSERVER.set(observer)
    try:
        yield
    finally:
        _OBSERVER.reset(token)


def notify(
    stage: str, settings: SessionSettings | None, product: object, *, replaces: bool = False
) -> None:
    """Hand a phase's product to the observer of the current context, if there is one.

    `replaces` says that the same session reported this stage before and
    this product takes the place of that one: the records and the
    verified records after a reroute. The observer reads it with
    `replaces_earlier_report` while it is called.
    """
    observer = _OBSERVER.get()
    if observer is None:
        return
    token = _REPLACES.set(replaces)
    try:
        observer(stage, settings, product)
    finally:
        _REPLACES.reset(token)


def replaces_earlier_report() -> bool:
    """Whether the stage an observer is being called for replaces its last report.

    True inside an observer called for a stage the same session reported
    before with a product that is now out of date
    (`RouteNetsRustSession.reroute`). What an observer kept of the earlier
    report of that stage is then to be dropped, not added to. False
    outside an observer and for a session that runs a second time (the
    tile router's probe session): that is another run of the stage.
    """
    return _REPLACES.get()
