"""A document cites only what exists: links, anchors, files, folders, names.

Review of 2026-12-02, `E6-01`: nothing held a document to the tree it
describes. Four tests do: every relative link of every Markdown file leads
to a file, every anchor of such a link is a heading of its target, every
file or folder that a living document names in backticks is in the
repository, and every name with an underscore that it cites (a function, a
setting, a field) is a word of the code. A record of an earlier day (history, reviews, design notes,
decision records, experiments, the changelog) may name what is gone.
"""

from __future__ import annotations

import re
import subprocess
from pathlib import Path, PurePosixPath

REPO = Path(__file__).resolve().parents[1]

RECORDS = (
    "CHANGELOG.md",
    "changelog.d/",
    "docs/adr/",
    "docs/design/",
    "docs/history/",
    "docs/reviews/",
    "experiments/",
    # written on the branch of the paper and kept as the record of its runs
    "docs/reproduction/PAPER.md",
)

#: A name a living document may cite although no tracked file has it.
NOT_IN_THE_REPOSITORY = {
    ".toml": "a file ending, not a file",
    ".cargo/config.toml": "a file of the user's toolchain (WINDOWS_RUST_TOOLCHAIN.md)",
    "benchmarks/private/": "confidential, kept out by .gitignore",
    "build/": "written by a run",
    "build/reference/python/": "written by scripts/build_reference.py",
    "build/verification/": "written by a run",
    "private/": "benchmarks/private/, confidential and kept out by .gitignore",
    "results_paper/": "written by a run",
    "results_plm/": "written by a run",
    "results_plm_yardstick/": "written by a run",
    "docs/design/NNNN-short-title.md": "the pattern of a design note's name",
    "EXPERIMENTS_TABLE_SOURCES.json": "a file next to the paper's sources",
    "reproduce.txt": "written by a run",
    "target/doc/": "written by cargo doc",
}

#: A name with an underscore a living document may cite although no code has it.
NOT_IN_THE_CODE = {
    "LLVM_ENABLE_ASSERTIONS": "a setting of LLVM, cited as an example (CODING.md)",
    "LLVM_ENABLE_EXPENSIVE_CHECKS": "a setting of LLVM, cited as an example (CODING.md)",
    "RUSTUP_TOOLCHAIN": "a variable of rustup (WINDOWS_RUST_TOOLCHAIN.md)",
}

#: Where a cited name is looked for.
CODE_ENDINGS = (".py", ".pyi", ".rs", ".sh", ".toml", ".json", ".yml", ".yaml", ".cff")
THIS_FILE = "tests/test_documents_cite_what_exists.py"

LINK = re.compile(r"\]\(([^)\s]+)\)")
CITED = re.compile(r"`([\w./\-]+)`")
FILE_ENDING = re.compile(r"\.(py|rs|md|json|toml|sh|txt|yml|cff)$")
FENCE = re.compile(r"```.*?```", re.DOTALL)
CITED_NAME = re.compile(r"`([A-Za-z_][A-Za-z0-9_]*)(?:\(\))?`")
WORD = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")


def _tracked() -> list[str]:
    return subprocess.run(
        ["git", "ls-files"], cwd=REPO, capture_output=True, text=True, check=True
    ).stdout.splitlines()


def _documents() -> list[str]:
    return [name for name in _tracked() if name.endswith(".md")]


def _living_documents() -> list[str]:
    return [name for name in _documents() if not name.startswith(RECORDS)]


def _relative_links(name: str) -> list[tuple[str, str]]:
    """The (path, anchor) of every link of the document that is not a URL."""
    text = FENCE.sub("", (REPO / name).read_text(encoding="utf-8"))
    links = []
    for target in LINK.findall(text):
        if re.match(r"[a-z]+:", target):
            continue
        path, _, anchor = target.partition("#")
        links.append((path, anchor))
    return links


def _anchor_of(heading: str) -> str:
    """The anchor GitHub gives a heading."""
    text = re.sub(r"[`*]", "", heading.lstrip("#").strip().lower())
    return re.sub(r"[^\w\- ]", "", text).replace(" ", "-")


def test_every_relative_link_leads_to_a_file() -> None:
    broken = [
        f"{name}: {path}"
        for name in _documents()
        for path, _ in _relative_links(name)
        if path and not (REPO / name).parent.joinpath(path).exists()
    ]

    assert not broken, "\n".join(broken)


def test_every_anchor_of_a_link_is_a_heading_of_its_target() -> None:
    broken = []
    for name in _documents():
        for path, anchor in _relative_links(name):
            target = (REPO / name).parent.joinpath(path) if path else REPO / name
            if not anchor or target.suffix != ".md" or not target.is_file():
                continue
            headings = {
                _anchor_of(line)
                for line in target.read_text(encoding="utf-8").splitlines()
                if line.startswith("#")
            }
            if anchor not in headings:
                broken.append(f"{name}: {path}#{anchor}")

    assert not broken, "\n".join(broken)


def test_a_living_document_names_only_files_and_folders_that_exist() -> None:
    """A name counts as present when a tracked path ends with it.

    So `routing/dispatch.py` (cited relative to the package) and
    `tests/obstacle_map_tests.rs` (relative to the crate) are found, and a
    file that was renamed or removed is not. A name that starts with `./` or `../`
    is read from the folder of the document.
    """
    tracked = _tracked()
    present = {"/" + name for name in tracked}
    present |= {
        f"/{folder}/"
        for name in tracked
        for folder in PurePosixPath(name).parents
        if str(folder) != "."
    }
    missing = []
    for name in _living_documents():
        lines = (REPO / name).read_text(encoding="utf-8").splitlines()
        for number, line in enumerate(lines, start=1):
            for cited in CITED.findall(line):
                if not (cited.endswith("/") or FILE_ENDING.search(cited)):
                    continue
                if cited in NOT_IN_THE_REPOSITORY:
                    continue
                if cited.startswith(("../", "./")):
                    found = (REPO / name).parent.joinpath(cited).exists()
                else:
                    found = any(path.endswith("/" + cited) for path in present)
                if not found:
                    missing.append(f"{name}:{number}: {cited}")

    assert not missing, "\n".join(missing)


def test_a_living_document_cites_only_names_the_code_has() -> None:
    """A cited name with an underscore is a word of a tracked file of code.

    A name of one word is not held: it is as often a word of the language
    as a name. The check finds a function, setting or field that was
    renamed or removed; it does not find one that moved to another meaning,
    and a name that only a test or a script still spells counts as present.
    """
    words: set[str] = set()
    for name in _tracked():
        if name.endswith(CODE_ENDINGS) and name != THIS_FILE:
            words.update(WORD.findall((REPO / name).read_text(encoding="utf-8", errors="replace")))
    missing = []
    for name in _living_documents():
        lines = FENCE.sub("", (REPO / name).read_text(encoding="utf-8")).splitlines()
        for line in lines:
            for cited in CITED_NAME.findall(line):
                if "_" not in cited or cited in NOT_IN_THE_CODE:
                    continue
                if cited not in words:
                    missing.append(f"{name}: {cited}")

    assert not missing, "\n".join(sorted(set(missing)))


def test_the_exceptions_are_still_needed() -> None:
    """An exception that no living document cites any more is removed."""
    text = "\n".join((REPO / name).read_text(encoding="utf-8") for name in _living_documents())
    unused = [
        cited for cited in (*NOT_IN_THE_REPOSITORY, *NOT_IN_THE_CODE) if f"`{cited}`" not in text
    ]

    assert not unused, "\n".join(unused)
