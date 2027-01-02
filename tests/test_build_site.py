"""The builder of the site of the documents (`scripts/build_site.py`, issue 216).

The build itself needs MkDocs, which the checks of the repository do not
install; the workflow `site.yml` runs it. Held here is what the script
does by itself: which documents go on the site, where a link is pointed,
and that a link that leads nowhere is found.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent


def _module():
    spec = importlib.util.spec_from_file_location(
        "build_site", REPO_ROOT / "scripts" / "build_site.py"
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


site = _module()


def test_the_site_holds_the_living_documents_and_not_the_history() -> None:
    names = {page.as_posix() for page in site.pages()}

    assert {"README.md", "CONTRIBUTING.md", "CHANGELOG.md"} <= names
    assert {"docs/USER_GUIDE.md", "docs/ARCHITECTURE.md", "docs/adr/README.md"} <= names
    assert "docs/design/0014-a-circuit-with-instances-and-nets-added-by-hand.md" in names
    assert not any(name.startswith(("docs/history/", "docs/reviews/")) for name in names)
    assert all((REPO_ROOT / name).is_file() for name in names)


def test_every_page_of_the_navigation_is_a_page_of_the_site() -> None:
    names = {page.as_posix() for page in site.pages()}
    settings = (REPO_ROOT / "mkdocs.yml").read_text(encoding="utf-8")
    named = [
        line.rsplit(": ", 1)[1].strip()
        for line in settings.split("nav:", 1)[1].splitlines()
        if line.strip().endswith(".md")
    ]

    assert len(named) >= 15
    assert [name for name in named if name not in names] == []


def test_a_link_to_what_is_not_on_the_site_is_pointed_to_github() -> None:
    on_site = {"docs/USER_GUIDE.md", "docs/GLOSSARY.md", "README.md"}
    text = (
        "See [the glossary](GLOSSARY.md#band), [the code](../python/photonic_router/flow.py), "
        "[a review](reviews/2026-12-02.md#open), [the folder](../benchmarks/), "
        "[here](#install), [elsewhere](https://example.org/x.md) and "
        "[![badge](https://example.org/b.svg)](../LICENSE).\n"
        "```\n[not a link](../python/x.py)\n```\n"
    )

    pointed = site.pointed(text, Path("docs/USER_GUIDE.md"), on_site)

    main = "https://github.com/hibenj/TUMPhotonicRouter/blob/main"
    assert "[the glossary](GLOSSARY.md#band)" in pointed
    assert f"[the code]({main}/python/photonic_router/flow.py)" in pointed
    assert f"[a review]({main}/docs/reviews/2026-12-02.md#open)" in pointed
    assert "[the folder](https://github.com/hibenj/TUMPhotonicRouter/tree/main/benchmarks)" in (
        pointed
    )
    assert "[here](#install)" in pointed and "[elsewhere](https://example.org/x.md)" in pointed
    assert f"[![badge](https://example.org/b.svg)]({main}/LICENSE)" in pointed
    assert "[not a link](../python/x.py)" in pointed


def test_the_pages_are_staged_at_their_places(tmp_path: Path) -> None:
    site.staged(tmp_path / "source")

    staged = {
        path.relative_to(tmp_path / "source").as_posix()
        for path in (tmp_path / "source").rglob("*.md")
    }
    assert staged == {page.as_posix() for page in site.pages()}
    # the navigation names the first pages of the reference, which are put there later
    for name in site.REFERENCE_PAGES:
        assert "not built" in (tmp_path / "source" / name).read_text(encoding="utf-8")
        assert name in (REPO_ROOT / "mkdocs.yml").read_text(encoding="utf-8")
    readme = (tmp_path / "source" / "README.md").read_text(encoding="utf-8")
    assert "](https://github.com/hibenj/TUMPhotonicRouter/blob/main/LICENSE)" in readme
    assert "](docs/ARCHITECTURE.md)" in readme


def test_a_link_that_leads_nowhere_is_found(tmp_path: Path) -> None:
    (tmp_path / "guide").mkdir()
    (tmp_path / "index.html").write_text(
        '<a href="guide/">in order</a> <a href="guide/#install">in order</a> '
        '<a href="guide/#nowhere">no place</a> <a href="missing/">no page</a> '
        '<a href="/guide/index.html#install">from the top</a> <a href="/gone/">from the top</a> '
        '<a href="https://example.org/">elsewhere</a> <a href="#top">here</a><h1 id="top">x</h1>',
        encoding="utf-8",
    )
    (tmp_path / "guide" / "index.html").write_text(
        '<h2 id="install">Install</h2><a href="../index.html#top">back</a> '
        '<a href="../reference/python/index.html">the reference</a>',
        encoding="utf-8",
    )
    # a page of the reference is a target, and is not read for its own links
    (tmp_path / "reference" / "python").mkdir(parents=True)
    (tmp_path / "reference" / "python" / "index.html").write_text(
        '<a href="builtins.html#object">a module pydoc writes no page for</a>', encoding="utf-8"
    )

    assert site.links_that_lead_nowhere(tmp_path) == [
        "index.html: 'guide/#nowhere' names no place on the page",
        "index.html: 'missing/' names no file of the site",
        "index.html: '/gone/' names no file of the site",
    ]


def test_the_reference_of_the_kernel_is_read_where_cargo_wrote_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv("CARGO_TARGET_DIR", raising=False)
    assert site.kernel_reference() == REPO_ROOT / "target" / "doc"

    monkeypatch.setenv("CARGO_TARGET_DIR", str(tmp_path / "elsewhere"))
    assert site.kernel_reference() == tmp_path / "elsewhere" / "doc"


def test_the_workflow_builds_for_a_pull_request_and_publishes_nothing() -> None:
    text = (REPO_ROOT / ".github" / "workflows" / "site.yml").read_text(encoding="utf-8")
    steps = "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))

    assert "scripts/build_site.py" in steps and "pull_request:" in steps
    assert "contents: read" in steps
    for publishing in ("pages: write", "deploy-pages", "gh-pages", "upload-pages-artifact"):
        assert publishing not in steps
