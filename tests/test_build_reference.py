"""The reference of the package is built from its files and docstrings
(`scripts/build_reference.py`): which modules get a page, and that a module
which cannot be imported is named instead of ending the run."""

from __future__ import annotations

import importlib.util
from pathlib import Path

SCRIPT_PATH = Path(__file__).resolve().parent.parent / "scripts" / "build_reference.py"


def _script():
    spec = importlib.util.spec_from_file_location("build_reference", SCRIPT_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_every_module_but_the_command_line_gets_a_page(tmp_path: Path) -> None:
    for name in ("__init__.py", "__main__.py", "a.py", "sub/__init__.py", "sub/b.py"):
        path = tmp_path / "pkg" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("")
    assert _script().module_names(tmp_path, "pkg") == ["pkg", "pkg.a", "pkg.sub", "pkg.sub.b"]


def test_a_page_is_written_per_module_and_a_failed_import_is_named(tmp_path: Path) -> None:
    failed = _script().write_python_reference(
        tmp_path, ["photonic_router.setting_values", "photonic_router.no_such_module"]
    )
    assert [line.split(":")[0] for line in failed] == ["photonic_router.no_such_module"]
    assert "MINIMUM" in (tmp_path / "photonic_router.setting_values.html").read_text()
    index = (tmp_path / "index.html").read_text()
    assert 'href="photonic_router.setting_values.html"' in index
    assert "no_such_module" not in index
