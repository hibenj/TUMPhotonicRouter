"""The harness of an installation: `scripts/check_installation.py`, its shell caller and the
workflow that builds the wheels (issue 221).

The check itself builds a wheel and installs its dependencies from the
network; it is a stage of `scripts/check.sh --full --installation` and
not run here. Held here is what does not need either.
"""

from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SCRIPT = REPO_ROOT / "scripts" / "check_installation.py"
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "wheels.yml"


def _module():
    spec = importlib.util.spec_from_file_location("check_installation", SCRIPT)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_a_wheel_that_is_not_there_is_said_and_ends_with_1(tmp_path: Path) -> None:
    ended = subprocess.run(
        [sys.executable, str(SCRIPT), "--wheel", str(tmp_path / "none.whl")],
        capture_output=True,
        text=True,
        check=False,
    )

    assert ended.returncode == 1
    assert ended.stdout.strip() == f"installation: there is no wheel '{tmp_path / 'none.whl'}'"


def test_the_shell_script_calls_the_check_with_its_arguments(tmp_path: Path) -> None:
    """`scripts/check_installation.sh` is what the documents and `check.sh` name."""
    ended = subprocess.run(
        ["bash", str(SCRIPT.with_suffix(".sh")), "--wheel", str(tmp_path / "none.whl")],
        capture_output=True,
        text=True,
        check=False,
        env={**os.environ, "PYTHON": sys.executable},
    )

    assert ended.returncode == 1
    assert "installation: there is no wheel" in ended.stdout


def test_the_temporary_folder_is_taken_away_and_kept_when_asked(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    module = _module()
    monkeypatch.setattr(module.tempfile, "tempdir", str(tmp_path))

    assert module.main(["--wheel", str(tmp_path / "none.whl")]) == 1
    assert list(tmp_path.iterdir()) == []

    monkeypatch.setenv("KEEP", "1")
    assert module.main(["--wheel", str(tmp_path / "none.whl")]) == 1
    (kept,) = tmp_path.iterdir()
    assert f"kept: {kept}" in capsys.readouterr().out


def test_the_run_gets_nothing_of_the_environment_of_the_caller(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("PYTHONPATH", "/somewhere")
    monkeypatch.setenv("VIRTUAL_ENV", "/a/venv")

    env = _module()._empty_environment(tmp_path)

    assert "PYTHONPATH" not in env and "VIRTUAL_ENV" not in env
    assert env["HOME"] == str(tmp_path)
    if os.name != "nt":
        assert env == {"PATH": "/usr/bin:/bin", "HOME": str(tmp_path), "BROWSER": "/bin/true"}


def test_the_workflow_builds_four_wheels_checks_each_and_publishes_nothing() -> None:
    text = WORKFLOW.read_text(encoding="utf-8")
    steps = "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))

    for platform in ("Linux x86_64", "macOS arm64", "macOS x86_64", "Windows x86_64"):
        assert f'name: "{platform}"' in steps
    assert "python scripts/check_installation.py --wheel dist/*.whl" in steps
    # by hand and for a tag of a version; not for a push or a pull request
    assert "workflow_dispatch:" in steps and 'tags: ["v*"]' in steps
    assert "pull_request" not in steps and "branches" not in steps
    assert "contents: read" in steps
    for publishing in ("pypi", "twine", "maturin upload", "maturin publish", "gh release"):
        assert publishing not in steps.lower()
