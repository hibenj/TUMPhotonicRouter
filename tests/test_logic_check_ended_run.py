"""What `scripts/logic_check.py` reports for a run the flow ended with an exception."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType

from photonic_router.routing.no_route import NoRouteError

REPO_ROOT = Path(__file__).resolve().parents[1]


def _load_script() -> ModuleType:
    name = "logic_check"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, REPO_ROOT / "scripts" / f"{name}.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # the dataclasses of the script look their module up by name
    spec.loader.exec_module(module)
    return module


def test_a_net_that_ends_before_the_search_is_a_net_not_routed_with_its_whole_line() -> None:
    """A blocked port ends a net in the hand-off's own precompute, before the stage is seen.

    Its line names every blocked port and is longer than the 300
    characters another failure is cut to.
    """
    line = "No route for n1: port a,o1 blocked. " * 12
    finding = _load_script()._ended_run(
        "some_benchmark", ["reading"], NoRouteError(line + "\nmore")
    )
    assert finding.check == "routing.net_not_routed"
    assert finding.subject == "some_benchmark"
    assert finding.detail == line
    assert len(finding.detail) > 300


def test_a_net_without_a_route_after_the_routed_stage_is_a_failed_run() -> None:
    """Once the routed stage was seen, no net may lack a route: that is not the search giving up."""
    finding = _load_script()._ended_run("b", ["handoff", "routed"], NoRouteError("late"))
    assert finding.check == "flow.run_failed"
    assert finding.detail == "after ['routed']: late"


def test_another_failure_is_a_failed_run_with_a_line_cut_to_300_characters() -> None:
    finding = _load_script()._ended_run("b", ["handoff"], RuntimeError("x" * 500))
    assert finding.check == "flow.run_failed"
    assert finding.detail == "after ['handoff']: " + "x" * 300
