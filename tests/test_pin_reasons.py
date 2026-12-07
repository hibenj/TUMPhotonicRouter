"""`scripts/pin_reasons.py`: a commit that changes a pin file says why."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))

import pin_reasons  # noqa: E402


def _git(repo: Path, *arguments: str) -> None:
    identity = ["-c", "user.name=test", "-c", "user.email=test@example.org"]
    subprocess.run(["git", *identity, *arguments], cwd=repo, check=True, capture_output=True)


def _commit(repo: Path, path: str, text: str, message: str) -> None:
    target = repo / path
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text, encoding="utf-8")
    _git(repo, "add", path)
    _git(repo, "commit", "-m", message)


@pytest.fixture
def branch(tmp_path: Path) -> Path:
    """A repository with one commit, tagged `base`."""
    _git(tmp_path, "init", "-q")
    _commit(tmp_path, "tests/baselines/test_baseline.txt", "python_passed=1\n", "start")
    _git(tmp_path, "tag", "base")
    return tmp_path


def test_a_commit_that_moves_a_pin_without_a_reason_is_named(branch: Path) -> None:
    _commit(branch, "tests/baselines/test_baseline.txt", "python_passed=2\n", "One more test")

    found = pin_reasons.commits_without_a_reason("base", branch)

    assert len(found) == 1
    assert found[0].endswith("One more test: changes tests/baselines/test_baseline.txt")


def test_a_commit_that_gives_the_reason_passes(branch: Path) -> None:
    message = "One more test\n\nPin: python_passed 1 -> 2 (the new test)."
    _commit(branch, "tests/baselines/test_baseline.txt", "python_passed=2\n", message)

    assert pin_reasons.commits_without_a_reason("base", branch) == []


def test_a_commit_that_changes_no_pin_file_needs_no_reason(branch: Path) -> None:
    _commit(branch, "docs/PURPOSE.md", "text\n", "A document")

    assert pin_reasons.commits_without_a_reason("base", branch) == []


def test_each_commit_is_read_on_its_own(branch: Path) -> None:
    """A reason in a later commit does not cover the commit that moved the number."""
    _commit(branch, "docs/routed_results.json", "{}\n", "Move a result")
    _commit(branch, "docs/PURPOSE.md", "text\n", "A document\n\nPin: said too late.")

    found = pin_reasons.commits_without_a_reason("base", branch)

    assert [line.split(" ", 1)[1] for line in found] == [
        "Move a result: changes docs/routed_results.json"
    ]


@pytest.mark.parametrize(
    ("message", "expected"),
    [
        ("Subject\n\nPin: python_passed 1 -> 2.", True),
        ("Subject\n\nPins: two counts, see below.", True),
        ("Subject\n\nPin:", False),
        ("Subject\n\nThe pin moves.", False),
        ("Subject\n\n  Pin: indented, so not a paragraph of its own.", False),
    ],
)
def test_the_reason_is_a_paragraph_that_starts_with_pin(message: str, expected: bool) -> None:
    assert pin_reasons.gives_a_reason(message) is expected


def test_every_pin_file_of_the_list_exists() -> None:
    missing = [path for path in pin_reasons.PIN_FILES if not (REPO / path).exists()]

    assert missing == []
