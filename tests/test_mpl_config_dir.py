"""Where matplotlib's files go: into `build/` of a checkout, and for an
installed package not beside the installed files."""

from __future__ import annotations

import tempfile
from pathlib import Path

import photonic_router


def test_a_checkout_keeps_them_under_its_build_folder(tmp_path: Path) -> None:
    (tmp_path / "pyproject.toml").write_text("")
    package = tmp_path / "python" / "photonic_router"

    assert photonic_router._mpl_config_dir(package) == tmp_path / "build" / "mpl"


def test_an_installed_package_writes_nothing_beside_itself(tmp_path: Path) -> None:
    package = tmp_path / "lib" / "site-packages" / "photonic_router"

    assert photonic_router._mpl_config_dir(package).parent == Path(tempfile.gettempdir())
