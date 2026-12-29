"""The invariants of `docs/ARCHITECTURE.md` section 10 that a search of the sources can decide.

Section 10 names twelve statements that are always true of the code and,
for each, what checks it. The ones below are checked here, by reading the
sources: 1 (no algorithm reads the environment), 3 (a search reads the
obstacle map and does not write it), 4 (one batch entry point), 8 (the
kernel does not depend on the bindings) and 9 (stages do not read the
command line; the optical stages do not import the electrical router).
The others are checked by tests of their own, which section 10 names.

A Rust file is read up to its inline test module (`#[cfg(test)]` followed
by `mod <name> {`), which is the last item of a file in this repository.
Files that are test code as a whole (`tests.rs`, `test_support.rs`) are
left out.
"""

from __future__ import annotations

import ast
import re
from pathlib import Path

from tests.fixtures.parsed_sources import tree_of

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "python" / "photonic_router"
CRATES = ROOT / "crates"
TEST_ONLY_RUST_FILES = {"tests.rs", "test_support.rs"}
INLINE_TEST_MODULE = re.compile(r"#\[cfg\(test\)\]\s*\n\s*(pub(\([a-z]+\))? )?mod \w+ \{")

#: The modules that may read `os.environ`. `__init__.py` reads two variables
#: of the platform (`MPLCONFIGDIR`, `SystemRoot`), none of the router.
ENVIRONMENT_READERS = {"__init__.py"}
#: The modules that read the command line. `ui/child.py` is the entry of the
#: process a run of the page happens in (`python -m photonic_router.ui.child`).
#: `run_arguments.py` holds the
#: parser of the flags and is handed the list; `sys.argv` it does not read
#: (`test_9_the_parser_of_the_flags_is_handed_its_arguments`).
COMMAND_LINE_READERS = {"__main__.py", "cli.py", "run_arguments.py", "ui/child.py"}
#: The packages of the optical stages.
OPTICAL_PACKAGES = ("crossings", "gds", "plm", "records", "routing", "verify")
#: The callers of the kernel's batch entry point: the first routing, and the
#: one function every pass that routes nets again calls (the detour pass,
#: the crossing repair).
BATCH_CALLERS = {"routing/dispatch.py", "routing/reroute.py"}
BATCH_METHOD = "route_many_with_negotiated_repair_and_commit"
#: The kernel's rip-up of one routed net.
RIP_UP_METHOD = "ripup_route"
#: Methods of the obstacle map that write it.
MAP_WRITE = re.compile(
    r"\.(commit_route\w*|ripup_route|clear_dynamic\w*|add_static\w*|remove_static\w*"
    r"|clear_static\w*|add_history_cost|add_congestion_cost|clear_history|clear_congestion)\("
)


def _rust_sources(root: Path) -> dict[str, str]:
    """Path (relative to the repository) to the non-test text of every Rust file under `root`."""
    sources = {}
    for path in sorted(root.rglob("*.rs")):
        if path.name in TEST_ONLY_RUST_FILES or "target" in path.parts:
            continue
        text = path.read_text(encoding="utf-8")
        sources[str(path.relative_to(ROOT))] = INLINE_TEST_MODULE.split(text, maxsplit=1)[0]
    return sources


def _lines_with(sources: dict[str, str], pattern: re.Pattern[str]) -> list[str]:
    return [
        f"{name}:{number}"
        for name, text in sources.items()
        for number, line in enumerate(text.splitlines(), start=1)
        if pattern.search(line) and not line.lstrip().startswith("//")
    ]


def _python_modules() -> dict[str, ast.Module]:
    """Every module of the package; each is parsed once for the session and only read."""
    return {str(path.relative_to(PACKAGE)): tree_of(path) for path in sorted(PACKAGE.rglob("*.py"))}


def _attribute_uses(tree: ast.Module, owner: str, names: set[str]) -> list[int]:
    """Lines where `owner.<name>` is used, e.g. `os.environ` or `sys.argv`."""
    return [
        node.lineno
        for node in ast.walk(tree)
        if isinstance(node, ast.Attribute)
        and node.attr in names
        and isinstance(node.value, ast.Name)
        and node.value.id == owner
    ]


def _imported(tree: ast.Module) -> list[str]:
    names: list[str] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.extend(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            names.append("." * node.level + (node.module or ""))
            names.extend(f"{node.module or ''}.{alias.name}" for alias in node.names)
    return names


def test_1_the_kernel_does_not_read_the_environment() -> None:
    assert _lines_with(_rust_sources(CRATES), re.compile(r"env::var|var_os")) == []


def test_1_the_environment_is_read_in_the_configuration_modules_only() -> None:
    readers = {
        name
        for name, tree in _python_modules().items()
        if _attribute_uses(tree, "os", {"environ", "getenv"})
        or {"os.environ", "os.getenv"} & set(_imported(tree))
    }

    assert readers <= ENVIRONMENT_READERS


def test_3_a_search_does_not_write_the_obstacle_map() -> None:
    search = _rust_sources(CRATES / "router-core" / "src" / "search")

    assert search, "the search modules were not found"
    assert _lines_with(search, MAP_WRITE) == []


def _modules_that_use(method: str) -> set[str]:
    """The modules of the package with an attribute access `<something>.<method>`."""
    return {
        name
        for name, tree in _python_modules().items()
        if any(isinstance(node, ast.Attribute) and node.attr == method for node in ast.walk(tree))
    }


def test_4_the_negotiated_batch_has_one_caller_in_the_kernel_and_two_modules() -> None:
    callers = _lines_with(_rust_sources(CRATES), re.compile(r"\.run_negotiated_batch\("))
    assert [line.rsplit(":", 1)[0] for line in callers] == ["crates/router-py/src/lib.rs"]

    assert _modules_that_use(BATCH_METHOD) == BATCH_CALLERS
    # A pass that routes nets again rips them up nowhere but in the one function.
    assert _modules_that_use(RIP_UP_METHOD) == {"routing/reroute.py"}


def test_4_the_jobs_of_the_kernel_are_packed_in_one_place() -> None:
    packers = {
        name
        for name, tree in _python_modules().items()
        if any(
            isinstance(node, ast.FunctionDef) and node.name == "native_route_jobs"
            for node in ast.walk(tree)
        )
    }
    assert packers == {"routing/dispatch.py"}
    # Every caller of the batch entry point packs with it.
    modules = _python_modules()
    for name in BATCH_CALLERS:
        used = {node.id for node in ast.walk(modules[name]) if isinstance(node, ast.Name)}
        assert "native_route_jobs" in used, name


def test_8_the_kernel_does_not_depend_on_the_bindings() -> None:
    manifest = (CRATES / "router-core" / "Cargo.toml").read_text(encoding="utf-8")
    assert "pyo3" not in manifest
    assert "router-py" not in manifest
    sources = _rust_sources(CRATES / "router-core" / "src")
    assert _lines_with(sources, re.compile(r"\bpyo3\b")) == []


def test_9_the_command_line_is_read_in_the_entry_modules_only() -> None:
    readers = {
        name
        for name, tree in _python_modules().items()
        if _attribute_uses(tree, "sys", {"argv"}) or {"argparse", "sys.argv"} & set(_imported(tree))
    }

    assert readers <= COMMAND_LINE_READERS


def test_9_the_parser_of_the_flags_is_handed_its_arguments() -> None:
    """The call from Python parses the flags of a `.toml` with it, in a process that is not the router's."""
    tree = _python_modules()["run_arguments.py"]

    assert not _attribute_uses(tree, "sys", {"argv", "exit", "stderr", "stdout"})
    assert "sys" not in _imported(tree)


def test_9_the_optical_stages_do_not_import_the_electrical_router() -> None:
    offenders = [
        name
        for name, tree in _python_modules().items()
        if name.split("/", 1)[0] in OPTICAL_PACKAGES
        and any("electrical" in imported.split(".") for imported in _imported(tree))
    ]

    assert offenders == []


def test_a_name_imported_from_a_module_is_seen_like_its_attribute() -> None:
    """`from os import environ` is a read of the environment like `os.environ`."""
    tree = ast.parse("from os import environ, path\nfrom sys import argv\n")

    assert {"os.environ", "sys.argv"} <= set(_imported(tree))
