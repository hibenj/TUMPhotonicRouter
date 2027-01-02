#!/usr/bin/env python3
"""Build the documents as a site, with the reference of the code beside them.

    python scripts/build_site.py [--out build/site] [--no-reference] [--python-only]

The site is built by MkDocs with the Material theme (the extra `site` of
`pyproject.toml`; nothing else of the repository needs it). The
documents stay where they are. They are copied into a folder that keeps
their places (`README.md` at the top, which is the first page,
`CONTRIBUTING.md`, `CHANGELOG.md`, and of `docs/` the guides, the
decision records, the design notes, the standards and the reproduction
guides), so that a link from one to another holds as it is written. A
link to a file that is not on the site (the code, a pinned JSON, the
history, the reviews) is pointed to the file on GitHub.

The reference (`scripts/build_reference.py`) is put under `reference/`
of the site: `reference/python/` and `reference/kernel/`.

After the build every link of the documents that stays on the site is
followed: the page it names is there, and the place on the page it
names is there. A link that leads nowhere is printed and the script ends
with 1; so does a warning of MkDocs (`--strict`). The pages of the
reference are not read for their links: `pydoc` links every module a
module imports, also those it writes no page for (`builtins.html`,
`numpy.html`; 3,884 such links in the first build), and `cargo doc`
checks its own. That the two first pages of the reference are there
is held by the links of the navigation to them.
"""

from __future__ import annotations

import argparse
import html.parser
import os
import posixpath
import re
import shutil
import subprocess
import sys
import urllib.parse
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
#: where a file that is not on the site is read
ON_GITHUB = "https://github.com/hibenj/TUMPhotonicRouter"
#: what the site holds: files at the top, and folders of `docs/` with every `.md` in them
TOP = ("README.md", "CONTRIBUTING.md", "CHANGELOG.md")
OF_DOCS = ("adr", "design", "standards", "reproduction")
#: the target of a link or an image of Markdown: `](target)`, also of a link around an image
_LINK = re.compile(r"(\]\()([^)\s]+)(\))")
#: the first pages of the reference on the site, as the navigation names them
REFERENCE_PAGES = ("reference/python/index.html", "reference/kernel/router_core/index.html")
#: what stands at such a page until the reference is put there
_NOT_BUILT = "<!doctype html><title>Not built</title><p>The reference was not built.</p>\n"
#: a fenced block, whose text is no Markdown
_FENCE = re.compile(r"^(```|~~~)")


def pages() -> list[Path]:
    """The Markdown files of the site, as paths from the root of the repository."""
    found = [Path(name) for name in TOP]
    found += sorted(path.relative_to(REPO_ROOT) for path in (REPO_ROOT / "docs").glob("*.md"))
    for folder in OF_DOCS:
        found += sorted(
            path.relative_to(REPO_ROOT) for path in (REPO_ROOT / "docs" / folder).rglob("*.md")
        )
    return found


def pointed(text: str, page: Path, on_site: set[str]) -> str:
    """The Markdown `text` of `page` with every link to a file of the repository that is not
    on the site pointed to GitHub. A link to a page of the site, to a place on the page
    itself and to another address stays as it is; so does what a fenced block holds."""

    def target_of(match: re.Match[str]) -> str:
        target = match.group(2)
        path, _, anchor = target.partition("#")
        if not path or urllib.parse.urlsplit(target).scheme or target.startswith("/"):
            return match.group(0)
        resolved = posixpath.normpath(posixpath.join(page.parent.as_posix(), path))
        if resolved in on_site or resolved.startswith(".."):
            return match.group(0)
        there = REPO_ROOT / resolved
        kind = "tree" if there.is_dir() else "blob"
        address = f"{ON_GITHUB}/{kind}/main/{resolved}" + (f"#{anchor}" if anchor else "")
        return f"{match.group(1)}{address}{match.group(3)}"

    lines, fenced = [], False
    for line in text.split("\n"):
        if _FENCE.match(line.lstrip()):
            fenced = not fenced
        lines.append(line if fenced else _LINK.sub(target_of, line))
    return "\n".join(lines)


def staged(folder: Path) -> None:
    """The pages of the site in `folder`, at their places, with their links pointed."""
    if folder.exists():
        shutil.rmtree(folder)
    on_site = {page.as_posix() for page in pages()}
    for page in pages():
        target = folder / page
        target.parent.mkdir(parents=True, exist_ok=True)
        text = (REPO_ROOT / page).read_text(encoding="utf-8")
        target.write_text(pointed(text, page, on_site), encoding="utf-8")
    for name in REFERENCE_PAGES:
        (folder / name).parent.mkdir(parents=True, exist_ok=True)
        (folder / name).write_text(_NOT_BUILT, encoding="utf-8")


class _Links(html.parser.HTMLParser):
    """The links of a page and the places it has."""

    def __init__(self) -> None:
        super().__init__()
        self.links: list[str] = []
        self.places: set[str] = set()

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        for name, value in attrs:
            if value is None:
                continue
            if name in ("id", "name"):
                self.places.add(value)
            elif (tag, name) in (("a", "href"), ("img", "src")):
                self.links.append(value)


def links_that_lead_nowhere(site: Path, but_of: str = "reference/") -> list[str]:
    """Every link of a page of `site` that stays on the site and names a page, or a place on
    a page, that is not there; one line each. The pages under `but_of` are not read for
    their links (the reference, see the module); a link to one of them is followed."""
    read: dict[Path, _Links] = {}

    def of(page: Path) -> _Links:
        if page not in read:
            parser = _Links()
            parser.feed(page.read_text(encoding="utf-8", errors="replace"))
            read[page] = parser
        return read[page]

    nowhere: list[str] = []
    for page in sorted(site.rglob("*.html")):
        name = page.relative_to(site).as_posix()
        if name.startswith(but_of):
            continue
        for link in of(page).links:
            parts = urllib.parse.urlsplit(link)
            if parts.scheme or parts.netloc or link.startswith(("mailto:", "javascript:")):
                continue
            path = urllib.parse.unquote(parts.path)
            if not path:
                target = page
            elif path.startswith("/"):  # from the top of the site, as the page of a missing page
                target = site / path.lstrip("/")
            else:
                target = page.parent / path
            if target.is_dir():
                target = target / "index.html"
            if not target.is_file():
                nowhere.append(f"{name}: '{link}' names no file of the site")
            elif (
                parts.fragment
                and target.suffix == ".html"
                and urllib.parse.unquote(parts.fragment) not in of(target).places
            ):
                nowhere.append(f"{name}: '{link}' names no place on the page")
    return nowhere


def kernel_reference() -> Path:
    """Where `cargo doc` wrote the reference of the kernel: under `CARGO_TARGET_DIR` when
    that is set, as `scripts/build_reference.py` says it, and under `target/` otherwise."""
    return Path(os.environ.get("CARGO_TARGET_DIR", REPO_ROOT / "target")) / "doc"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=REPO_ROOT / "build" / "site")
    parser.add_argument("--no-reference", action="store_true", help="the documents alone")
    parser.add_argument("--python-only", action="store_true", help="no reference of the kernel")
    args = parser.parse_args(argv)
    out = args.out.resolve()
    source = out.with_name(out.name + "-source")
    staged(source)
    built = subprocess.run(
        [
            sys.executable, "-m", "mkdocs", "build", "--strict", "--quiet",
            "--config-file", str(REPO_ROOT / "mkdocs.yml"),
            "--site-dir", str(out),
        ],
        cwd=REPO_ROOT,
        env={**os.environ, "SITE_SOURCE": str(source)},
        check=False,
    )  # fmt: skip
    if built.returncode != 0:
        print("site: MkDocs did not build it (a warning is an error here)")
        return 1
    if not args.no_reference:
        reference = out.with_name(out.name + "-reference")
        made = subprocess.run(
            [
                sys.executable, str(REPO_ROOT / "scripts" / "build_reference.py"),
                "--out", str(reference), *(["--python-only"] if args.python_only else []),
            ],
            cwd=REPO_ROOT,
            check=False,
        )  # fmt: skip
        if made.returncode != 0:
            print("site: the reference was not built")
            return 1
        shutil.copytree(reference / "python", out / "reference" / "python", dirs_exist_ok=True)
        if not args.python_only:
            shutil.copytree(kernel_reference(), out / "reference" / "kernel", dirs_exist_ok=True)
        for name in REFERENCE_PAGES:
            if (out / name).read_text(encoding="utf-8", errors="replace") == _NOT_BUILT and not (
                args.python_only and "kernel" in name
            ):
                print(f"site: the reference has no page '{name}'")
                return 1
    nowhere = links_that_lead_nowhere(out)
    for line in nowhere:
        print(line)
    if nowhere:
        print(f"site: {len(nowhere)} link(s) lead nowhere")
        return 1
    print(f"site: built, every link of it leads somewhere ({out / 'index.html'})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
