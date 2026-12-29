"""The checked-in stub of the Rust extension equals the one its generator
writes, and the classes of the extension that say what they are keep saying it."""

from __future__ import annotations

import inspect
import subprocess
import sys
from pathlib import Path

from photonic_router import _rust

ROOT = Path(__file__).resolve().parents[1]

#: the classes of the extension without a docstring, as of 2026-12-15; the
#: list may only shrink
UNDOCUMENTED = {
    "AStarConfig",
    "CrossingConfig",
    "GridSpec",
    "PrimitiveLibraryConfig",
    "PyPhotonicRouter",
    "RouteResult",
    "State",
}


# 2.6 s in a process of its own, so it runs with the end-to-end tests (the register
# `_E2E_NODE_IDS` of `tests/conftest.py`); `scripts/lint.sh` and the workflow run the
# same comparison as a step of theirs on every commit
def test_checked_in_rust_stub_equals_the_generated_one() -> None:
    result = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "generate_rust_stubs.py"), "--check"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_a_class_of_the_extension_that_had_a_docstring_keeps_it() -> None:
    # a function put between a class's doc comment and its `#[pyclass]` takes
    # the comment: the class then has an empty docstring and nothing else fails
    without = {
        name
        for name, value in vars(_rust).items()
        if inspect.isclass(value) and not (value.__doc__ or "").strip()
    }
    assert without <= UNDOCUMENTED, sorted(without - UNDOCUMENTED)
    assert (_rust.MeanderPlanner.__doc__ or "").startswith("The path-length-matching planner")
