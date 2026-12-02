"""`scripts/changelog.py`: the entries under `changelog.d/` and their collection."""

from __future__ import annotations

import importlib.util
from pathlib import Path
from types import ModuleType

import pytest

REPO = Path(__file__).resolve().parents[1]

_CHANGELOG = (
    "# Changelog\n\n## Unreleased\n\n### Added\n\n- old added\n\n"
    "### Fixed\n\n- old fixed\n\n### Changed\n\n- old changed\n"
)


def _load() -> ModuleType:
    spec = importlib.util.spec_from_file_location("changelog", REPO / "scripts" / "changelog.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_entries_of_the_repository_are_valid() -> None:
    assert _load().problems() == []


def test_the_readme_of_the_folder_is_not_an_entry(tmp_path: Path) -> None:
    (tmp_path / "README.md").write_text("# not an entry\n", encoding="utf-8")

    assert _load().fragments(tmp_path) == []
    assert _load().problems(tmp_path) == []


@pytest.mark.parametrize(
    ("name", "text", "said"),
    [
        ("no-section.md", "- x\n", "the name is <slug>.<section>.md"),
        ("x.unknown.md", "- x\n", "the name is <slug>.<section>.md"),
        ("x.added.md", "x\n", "an entry starts with '- '"),
        ("x.added.md", "- x", "an entry ends with exactly one newline"),
        ("x.added.md", "- x\n\n", "an entry ends with exactly one newline"),
    ],
)
def test_an_entry_that_is_not_valid_is_named(
    tmp_path: Path, name: str, text: str, said: str
) -> None:
    (tmp_path / name).write_text(text, encoding="utf-8")

    [problem] = _load().problems(tmp_path)

    assert problem.startswith(f"{name}: {said}")


def test_collecting_puts_each_entry_at_the_top_of_its_section(tmp_path: Path) -> None:
    changelog = tmp_path / "CHANGELOG.md"
    changelog.write_text(_CHANGELOG, encoding="utf-8")
    entries = tmp_path / "changelog.d"
    entries.mkdir()
    (entries / "README.md").write_text("# kept\n", encoding="utf-8")
    (entries / "b-second.added.md").write_text("- new added b\n", encoding="utf-8")
    (entries / "a-first.added.md").write_text("- new added a\n  second line\n", encoding="utf-8")
    (entries / "c.changed.md").write_text("- new changed\n", encoding="utf-8")

    assert _load().collect(entries, changelog) == 3

    assert changelog.read_text(encoding="utf-8") == (
        "# Changelog\n\n## Unreleased\n\n### Added\n\n"
        "- new added a\n  second line\n- new added b\n- old added\n\n"
        "### Fixed\n\n- old fixed\n\n### Changed\n\n- new changed\n- old changed\n"
    )
    assert [path.name for path in entries.iterdir()] == ["README.md"]


def test_collecting_refuses_an_entry_that_is_not_valid_and_changes_nothing(tmp_path: Path) -> None:
    changelog = tmp_path / "CHANGELOG.md"
    changelog.write_text(_CHANGELOG, encoding="utf-8")
    entries = tmp_path / "changelog.d"
    entries.mkdir()
    (entries / "x.unknown.md").write_text("- x\n", encoding="utf-8")

    with pytest.raises(ValueError, match="the name is"):
        _load().collect(entries, changelog)

    assert changelog.read_text(encoding="utf-8") == _CHANGELOG
    assert (entries / "x.unknown.md").exists()
