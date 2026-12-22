#!/usr/bin/env python
"""Measure the code against `docs/standards/CODING.md` and hold the counts.

Every proposed Tool rule of the coding standards has a count of the places
that do not meet it yet. This script measures those counts and compares them
with the pinned ones in `tests/baselines/quality_ratchet.json`:

* a count that rose fails the check;
* a count that fell fails it too, until the pin is rewritten with
  `--update`, so that the gain cannot be spent again later;
* `--update` refuses to pin a higher count unless the measure is named with
  `--allow-rise` (a new, reasoned exception; the commit message says why).

The limits themselves are configuration, not this script: `max-args` and
`max-statements` under `[tool.ruff.lint.pylint]` and `max-complexity` under
`[tool.ruff.lint.mccabe]` in `pyproject.toml`, `too-many-lines-threshold`
in `clippy.toml`.

Usage, from the repository root:

    .venv/bin/python scripts/quality_ratchet.py                 # check
    .venv/bin/python scripts/quality_ratchet.py --update        # re-pin falls
    .venv/bin/python scripts/quality_ratchet.py --update --allow-rise python_exceptions

`scripts/lint.sh` and CI run the check.
"""

from __future__ import annotations

import argparse
import ast
import json
import os
import re
import subprocess
import sys
from collections import Counter
from collections.abc import Callable, Iterable, Sequence
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
PACKAGE = REPO_ROOT / "python" / "photonic_router"
RUST_CORE = REPO_ROOT / "crates" / "router-core"
PIN_PATH = REPO_ROOT / "tests" / "baselines" / "quality_ratchet.json"

#: Ruff rules the standards propose and the lint set does not select yet,
#: with the rule of `docs/standards/CODING.md` each one stands for.
RUFF_RULES: dict[str, str] = {
    "C901": "4.5 function over the complexity limit",
}

#: The ruff rules of the limits of section 4, in the lint set or not: an
#: exception to one of them is counted (`python_exceptions`).
LIMIT_RULES = frozenset({"PLR0913", "PLR0915", "C901"})

#: Clippy and rustc lints the standards propose for `router-core`.
RUST_LINTS: dict[str, str] = {
    "missing_docs": "5.4 public item without a doc comment",
    "clippy::too_many_lines": "5.5 function over the line limit",
}

#: Workspace allows that rule 5.2 calls debt.
RUST_DEBT_ALLOWS = ("too_many_arguments", "type_complexity")

_UNTYPED_DICT = re.compile(r"\b(?:dict|Mapping|MutableMapping)\[str, (?:object|Any)\]")
_NOQA = re.compile(r"#\s*noqa:\s*([A-Z0-9, ]+)")
_RUST_ALLOW = re.compile(r"#!?\[(?:allow|expect)\(([^)]*)\)\]")


def _python_sources(root: Path) -> list[Path]:
    """Return the Python files below `root`, sorted."""
    return sorted(path for path in root.rglob("*.py") if "__pycache__" not in path.parts)


def _run(command: Sequence[str], env: dict[str, str] | None = None) -> str:
    """Run a tool from the repository root and return what it printed.

    The tools measured here exit non-zero when they find something, so the
    exit code is not an error; a tool that cannot start raises.
    """
    completed = subprocess.run(
        command, cwd=REPO_ROOT, capture_output=True, text=True, check=False, env=env
    )
    return completed.stdout


def ruff_counts(package: Path = PACKAGE) -> dict[str, int]:
    """Count the findings of each rule of `RUFF_RULES` in the package."""
    output = _run(
        [
            sys.executable,
            "-m",
            "ruff",
            "check",
            str(package),
            "--select",
            ",".join(RUFF_RULES),
            "--output-format",
            "json",
            "--no-fix",
            "--exit-zero",
        ]
    )
    found = Counter(finding["code"] for finding in json.loads(output))
    return {f"ruff_{code}": found.get(code, 0) for code in RUFF_RULES}


def private_imports(sources: Iterable[Path]) -> int:
    """Count names with a leading underscore imported from another module (rule 3.5).

    `from x import _name` counts once per name. The compiled extension
    `_rust` is a module, not a private name of one, and does not count.
    """
    count = 0
    for path in sources:
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            if not isinstance(node, ast.ImportFrom) or node.module == "__future__":
                continue
            count += sum(
                1
                for alias in node.names
                if alias.name.startswith("_")
                and not alias.name.startswith("__")
                and alias.name != "_rust"
            )
    return count


#: Rule 3.4: the layer of each unit of the package the rule names, lowest
#: first. A unit is a sub-package or a top-level module; `flow` stands for
#: every `flow*.py`. Units the rule does not name are not judged.
LAYERS: dict[str, int] = {
    "records": 0,
    "config": 0,
    "routing": 1,
    "crossings": 1,
    "plm": 1,
    "electrical": 1,
    "verify": 1,
    "gds": 1,
    "flow": 2,
    "run_result": 2,
    "run_arguments": 2,
    "python_call": 3,
    "cli": 3,
    "ui": 3,
}


def _unit(module_parts: Sequence[str]) -> str:
    """Return the unit of rule 3.4 that a module path below the package belongs to."""
    name = module_parts[0].removesuffix(".py")
    return "flow" if name.startswith("flow") else name


def upward_imports(package: Path = PACKAGE) -> int:
    """Count import statements from a lower layer of rule 3.4 into a higher one.

    `records` importing from `routing` counts; so does a stage package
    importing from `flow`. Imports within one layer are not counted here.
    """
    count = 0
    for path in _python_sources(package):
        source_layer = LAYERS.get(_unit(path.relative_to(package).parts))
        if source_layer is None:
            continue
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            if not isinstance(node, ast.ImportFrom) or not node.module:
                continue
            parts = node.module.split(".")
            if parts[0] != package.name:
                continue
            targets = [parts[1:]] if len(parts) > 1 else [[alias.name] for alias in node.names]
            count += sum(LAYERS.get(_unit(target), -1) > source_layer for target in targets)
    return count


def untyped_dict_annotations(sources: Iterable[Path]) -> int:
    """Count the annotations of an untyped dictionary in the sources (rule 4.3).

    `dict[str, object]` and `dict[str, Any]`, and the same written as a
    `Mapping` or a `MutableMapping`: the rule asks for a record, and the
    read-only spelling of an untyped dictionary is not one.
    """
    return sum(len(_UNTYPED_DICT.findall(path.read_text(encoding="utf-8"))) for path in sources)


_NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")

#: Where a name of the package counts as used: the package itself and the
#: code that runs it. A name that only `tests/` mentions is not used.
USER_ROOTS = ("python", "scripts", "benchmarks")
_USER_SUFFIXES = {".py", ".pyi", ".sh", ".toml"}


def names_only_tests_use(package: Path = PACKAGE, roots: Iterable[Path] | None = None) -> int:
    """Count functions and classes of the package that nothing but a test names (rule 4.12).

    A name counts as used when it occurs a second time, anywhere in the
    files of `roots` (default: `USER_ROOTS` and `pyproject.toml`). The
    count is by name, so a method that shares its name with a used one is
    not found; what it finds is certain.
    """
    if roots is None:
        roots = [*(REPO_ROOT / root for root in USER_ROOTS), REPO_ROOT / "pyproject.toml"]
    occurrences: Counter[str] = Counter()
    for root in roots:
        files = [root] if root.is_file() else sorted(root.rglob("*"))
        for path in files:
            if path.is_file() and path.suffix in _USER_SUFFIXES:
                occurrences.update(_NAME.findall(path.read_text(encoding="utf-8", errors="ignore")))
    count = 0
    for source in _python_sources(package):
        for node in ast.walk(ast.parse(source.read_text(encoding="utf-8"))):
            if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                continue
            if not node.name.startswith("__") and occurrences[node.name] <= 1:
                count += 1
    return count


def fallbacks_never_taken(
    registry: Path = PACKAGE / "records" / "fallbacks.py",
    logic_pin: Path = REPO_ROOT / "tests" / "baselines" / "logic_findings.json",
    tests: Path = REPO_ROOT / "tests",
) -> int:
    """Count the named fallbacks that no pinned benchmark and no test takes (rule 3.8).

    A fallback counts as taken when the logic pin holds a note
    `fallback.<name>` for some benchmark, or when a test names it.
    """
    names: list[str] = []
    for node in ast.walk(ast.parse(registry.read_text(encoding="utf-8"))):
        if (
            isinstance(node, ast.AnnAssign)
            and isinstance(node.target, ast.Name)
            and node.target.id == "FALLBACKS"
            and isinstance(node.value, ast.Dict)
        ):
            names = [key.value for key in node.value.keys if isinstance(key, ast.Constant)]
    pinned = logic_pin.read_text(encoding="utf-8") if logic_pin.exists() else ""
    tested = "\n".join(path.read_text(encoding="utf-8") for path in sorted(tests.rglob("*.py")))
    return sum(f'"fallback.{name}"' not in pinned and f'"{name}"' not in tested for name in names)


def class_field_count(path: Path, class_name: str) -> int:
    """Count the annotated fields of one class (rule 3.2 for the session state)."""
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    for node in ast.walk(tree):
        if isinstance(node, ast.ClassDef) and node.name == class_name:
            return sum(isinstance(statement, ast.AnnAssign) for statement in node.body)
    raise RuntimeError(f"{path}: no class {class_name}")


def python_exceptions(sources: Iterable[Path]) -> int:
    """Count `# noqa` exceptions to the limits of section 4 (`LIMIT_RULES`; section 2)."""
    count = 0
    for path in sources:
        for codes in _NOQA.findall(path.read_text(encoding="utf-8")):
            count += sum(code.strip() in LIMIT_RULES for code in codes.split(","))
    return count


def rust_lint_counts(manifest: Path | None = None) -> dict[str, int]:
    """Count the findings of each lint of `RUST_LINTS` in `router-core`'s library.

    Only the library target is checked, so test code is not counted. With
    `manifest`, the library of that crate is checked in place of
    `router-core`, with the same lints and the same `clippy.toml`.
    """
    crate = ["-p", "router-core"] if manifest is None else ["--manifest-path", str(manifest)]
    command = ["cargo", "clippy", "-q", *crate, "--lib", "--message-format", "json"]
    command += ["--", "-A", "clippy::all"]
    for lint in RUST_LINTS:
        command += ["-W", lint]
    output = _run(command, env={**os.environ, "CLIPPY_CONF_DIR": str(REPO_ROOT)})
    found: Counter[str] = Counter()
    finished = False
    for line in output.splitlines():
        if not line.startswith("{"):
            continue
        message = json.loads(line)
        if message.get("reason") == "build-finished":
            finished = bool(message.get("success"))
        code = (message.get("message") or {}).get("code") or {}
        if message.get("reason") == "compiler-message" and code.get("code") in RUST_LINTS:
            found[code["code"]] += 1
    if not finished:
        raise RuntimeError("cargo clippy did not finish; run scripts/lint.sh for its output")
    return {f"rust_{lint.rsplit(':', 1)[-1]}": found.get(lint, 0) for lint in RUST_LINTS}


def rust_exceptions(source_root: Path = RUST_CORE / "src") -> int:
    """Count the exceptions in `router-core` that name a ratchet lint.

    Both spellings count: `#[expect(lint, reason = "...")]`, the one section
    2 asks for, and the older `#[allow(lint)]`.
    """
    watched = {lint.rsplit(":", 1)[-1] for lint in RUST_LINTS} | set(RUST_DEBT_ALLOWS)
    count = 0
    for path in sorted(source_root.rglob("*.rs")):
        for lints in _RUST_ALLOW.findall(path.read_text(encoding="utf-8")):
            count += sum(lint.strip().rsplit(":", 1)[-1] in watched for lint in lints.split(","))
    return count


#: methods that change the collection they are called on: `.field.push(..)` writes the field
_RUST_MUTATORS = (
    "insert|insert_rect|extend|remove|clear|push|push_str|retain|truncate|drain|append|pop"
    "|sort|sort_unstable|dedup|entry|get_mut|iter_mut|values_mut|as_mut|take|add|add_totals"
    "|reserve|resize|fill|swap_remove"
)
_RUST_STRUCT = re.compile(r"\bstruct\s+\w+[^{;]*\{(.*?)\n\}", re.DOTALL)
_RUST_PUB_FIELD = re.compile(r"^\s*pub(?:\(crate\))?\s+([a-z_][a-z0-9_]*)\s*:", re.MULTILINE)


def rust_fields_without_use(
    declared_in: Path = RUST_CORE / "src",
    used_in: Sequence[Path] = (RUST_CORE / "src", REPO_ROOT / "crates" / "router-py" / "src"),
) -> int:
    """Count the public struct fields of `router-core` no code reads or no code writes (rule 5.6).

    By field name, over the text of both crates without line comments: a
    write is a struct literal (`name: value`, or the shorthand `name,` on its
    own line), an assignment (`.name = `, `.name += `) or a mutating method
    (`.name.push(..)`); a read is every other `.name`. Fields of different
    structs that share a name are counted as one, so the count can miss a
    field; it does not report one that is used both ways.
    """
    comment = re.compile(r"//[^\n]*")
    names: set[str] = set()
    for path in sorted(declared_in.rglob("*.rs")):
        for body in _RUST_STRUCT.findall(comment.sub("", path.read_text(encoding="utf-8"))):
            names.update(_RUST_PUB_FIELD.findall(body))
    text = "\n".join(
        comment.sub("", path.read_text(encoding="utf-8"))
        for root in used_in
        for path in sorted(root.rglob("*.rs"))
    )
    count = 0
    for name in sorted(names):
        assigned = len(re.findall(rf"\.{name}\s*[-+*/|&]?=(?!=)", text))
        mutated = len(re.findall(rf"\.{name}\s*\.\s*(?:{_RUST_MUTATORS})\s*\(", text))
        declared = len(re.findall(rf"pub(?:\(crate\))?\s+{name}\s*:", text))
        in_literals = len(re.findall(rf"(?<![.\w]){name}\s*:(?!:)", text)) - declared
        shorthand = len(re.findall(rf"(?<![.\w:]){name}\s*,\s*\n", text))
        reads = len(re.findall(rf"\.{name}\b(?!\s*\()", text)) - assigned - mutated
        if reads <= 0 or assigned + mutated + in_literals + shorthand <= 0:
            count += 1
    return count


def workspace_debt_allows(cargo_toml: Path = REPO_ROOT / "Cargo.toml") -> int:
    """Count the workspace-level clippy allows that rule 5.2 calls debt."""
    text = cargo_toml.read_text(encoding="utf-8")
    return sum(
        bool(re.search(rf'^{name}\s*=\s*"allow"', text, flags=re.MULTILINE))
        for name in RUST_DEBT_ALLOWS
    )


def measure() -> dict[str, int]:
    """Measure every count of the ratchet on the working tree."""
    sources = _python_sources(PACKAGE)
    counts = ruff_counts()
    counts["private_imports"] = private_imports(sources)
    counts["upward_imports"] = upward_imports()
    counts["untyped_dict_annotations"] = untyped_dict_annotations(sources)
    counts["session_state_fields"] = class_field_count(
        PACKAGE / "routing" / "state.py", "SessionState"
    )
    counts["python_exceptions"] = python_exceptions(sources)
    counts["names_only_tests_use"] = names_only_tests_use()
    counts["fallbacks_never_taken"] = fallbacks_never_taken()
    counts.update(rust_lint_counts())
    counts["rust_exceptions"] = rust_exceptions()
    counts["rust_fields_without_use"] = rust_fields_without_use()
    counts["rust_workspace_debt_allows"] = workspace_debt_allows()
    return dict(sorted(counts.items()))


def compare(pinned: dict[str, int], measured: dict[str, int]) -> tuple[list[str], list[str]]:
    """Return the measures that rose and the measures that fell, as report lines.

    A measure that is missing on one side counts as risen: the pin and the
    script must name the same measures.
    """
    rose: list[str] = []
    fell: list[str] = []
    for name in sorted(pinned.keys() | measured.keys()):
        if name not in pinned or name not in measured:
            rose.append(f"{name}: measured and pinned measures differ; re-pin with --update")
        elif measured[name] > pinned[name]:
            rose.append(f"{name}: {pinned[name]} -> {measured[name]}")
        elif measured[name] < pinned[name]:
            fell.append(f"{name}: {pinned[name]} -> {measured[name]}")
    return rose, fell


def repin(pinned: dict[str, int], measured: dict[str, int], allow_rise: Sequence[str]) -> list[str]:
    """Return the measures that would rise without being named in `allow_rise`."""
    return [
        f"{name}: {pinned[name]} -> {count}"
        for name, count in measured.items()
        if name in pinned and count > pinned[name] and name not in allow_rise
    ]


def _report(title: str, lines: Sequence[str], out: Callable[[str], None]) -> None:
    """Print a titled block of report lines."""
    out(title)
    for line in lines:
        out(f"  {line}")


def main(argv: Sequence[str] | None = None) -> int:
    """Check the working tree against the pin, or rewrite the pin."""
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--update", action="store_true", help="rewrite the pin from this run")
    parser.add_argument(
        "--allow-rise",
        action="append",
        default=[],
        metavar="MEASURE",
        help="with --update: accept a higher count for this measure",
    )
    arguments = parser.parse_args(argv)
    measured = measure()
    pinned: dict[str, int] = (
        json.loads(PIN_PATH.read_text(encoding="utf-8")) if PIN_PATH.exists() else {}
    )
    if arguments.update:
        refused = repin(pinned, measured, arguments.allow_rise)
        if refused:
            _report("quality ratchet: not pinned, these counts would rise:", refused, print)
            return 1
        PIN_PATH.write_text(json.dumps(measured, indent=2) + "\n", encoding="utf-8")
        print(f"quality ratchet: pinned {len(measured)} measures in {PIN_PATH.name}")
        return 0
    rose, fell = compare(pinned, measured)
    if rose:
        _report("quality ratchet: these counts rose (docs/standards/CODING.md):", rose, print)
    if fell:
        _report("quality ratchet: these counts fell; re-pin with --update:", fell, print)
    if rose or fell:
        return 1
    print(f"quality ratchet: {len(measured)} measures match the pin")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
