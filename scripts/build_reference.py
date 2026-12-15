#!/usr/bin/env python3
"""Build the reference of the code from its docstrings and doc comments.

    .venv/bin/python scripts/build_reference.py [--out build/reference] [--python-only]

The package: one page per module under `<out>/python/`, with an
`index.html`, written by `pydoc` of the standard library, so nothing is
installed for it. The kernel: `cargo doc --no-deps --workspace`, whose pages
are under `target/doc/` (`router_core/index.html`, `router_py/index.html`).

Nothing of it is in the repository: the pages follow the code they are
built from. A module that cannot be imported is named and the script ends
with 1.
"""

from __future__ import annotations

import argparse
import html
import importlib
import os
import pydoc
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
PACKAGE_ROOT = REPO_ROOT / "python"
PACKAGE = "photonic_router"


def module_names(package_root: Path = PACKAGE_ROOT, package: str = PACKAGE) -> list[str]:
    """The dotted name of every module of the package, read from its files.

    `__main__` is left out: importing it would start the command line.
    """
    names = []
    for path in sorted((package_root / package).rglob("*.py")):
        parts = list(path.relative_to(package_root).with_suffix("").parts)
        if parts[-1] == "__main__":
            continue
        if parts[-1] == "__init__":
            parts.pop()
        names.append(".".join(parts))
    return names


def write_python_reference(out: Path, names: list[str]) -> list[str]:
    """Write one page per module and the index; return the modules that failed."""
    out.mkdir(parents=True, exist_ok=True)
    written, failed = [], []
    for name in names:
        try:
            module = importlib.import_module(name)
            page = pydoc.html.page(pydoc.describe(module), pydoc.html.document(module, name))
        except Exception as error:  # the page of every other module is still written
            failed.append(f"{name}: {type(error).__name__}: {error}")
            continue
        (out / f"{name}.html").write_text(page, encoding="utf-8")
        written.append((name, pydoc.splitdoc(pydoc.getdoc(module))[0]))
    rows = "\n".join(
        f'<tr><td><a href="{name}.html">{name}</a></td><td>{html.escape(first)}</td></tr>'
        for name, first in written
    )
    (out / "index.html").write_text(
        "<!DOCTYPE html>\n<html><head><meta charset='utf-8'>"
        f"<title>{PACKAGE}: reference</title></head><body>\n"
        f"<h1>{PACKAGE}: reference of the modules</h1>\n<table>\n{rows}\n</table>\n"
        "</body></html>\n",
        encoding="utf-8",
    )
    return failed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=REPO_ROOT / "build" / "reference")
    parser.add_argument("--python-only", action="store_true", help="do not run cargo doc")
    args = parser.parse_args()

    sys.path.insert(0, str(PACKAGE_ROOT))
    names = module_names()
    failed = write_python_reference(args.out / "python", names)
    index = args.out / "python" / "index.html"
    print(f"python: {len(names) - len(failed)} of {len(names)} modules, {index}")
    for line in failed:
        print(f"  not imported: {line}", file=sys.stderr)

    rc = 0
    if not args.python_only:
        # the binding is built against the interpreter that runs this script
        env = {"PYO3_PYTHON": sys.executable} | os.environ
        rc = subprocess.run(
            ["cargo", "doc", "--no-deps", "--workspace", "--quiet"],
            cwd=REPO_ROOT,
            env=env,
            check=False,
        ).returncode
        target = Path(os.environ.get("CARGO_TARGET_DIR", REPO_ROOT / "target"))
        print(f"kernel: cargo doc rc={rc}, {target / 'doc' / 'router_core' / 'index.html'}")
    return 1 if failed or rc else 0


if __name__ == "__main__":
    sys.exit(main())
