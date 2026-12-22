"""The debug SVGs are opened in the browser on request only (`--open-debug-svgs`).

`tests/e2e/test_route_overview_svg_flow.py` holds the other half: a run
with `--debug-svgs` and without the flag opens nothing.
"""

from __future__ import annotations

import contextlib
import io
import webbrowser
from pathlib import Path
from types import SimpleNamespace

import pytest
from photonic_router import flow_optical
from photonic_router.benchmark_metadata import DeclaredTables
from photonic_router.cli import main
from photonic_router.flow_reporting import report_partial_debug_artifacts

from tests.fixtures.path_length import schematic_from_links


@pytest.fixture
def opened(monkeypatch: pytest.MonkeyPatch) -> list[str]:
    """The addresses the browser was asked for, in order."""
    urls: list[str] = []
    monkeypatch.setattr(webbrowser, "open_new_tab", lambda url: urls.append(url) or True)
    return urls


@pytest.mark.integration
@pytest.mark.e2e
def test_the_flag_of_the_command_line_opens_what_the_run_wrote(opened: list[str]) -> None:
    with contextlib.redirect_stdout(io.StringIO()):
        main(["benes_4x4_flat", "--debug-svgs", "1", "--open-debug-svgs"])
    obstacles = Path("build/static_obstacles/benes_4x4_flat_obstacles.svg")
    assert obstacles.resolve().as_uri() in opened
    route_urls = [url for url in opened if "/build/routes/" in url]
    assert len(route_urls) == 1  # the one selected route
    # the overview is written and not opened
    assert Path("build/routes/benes_4x4_flat_overview.svg").is_file()
    assert not any(url.endswith("_overview.svg") for url in opened)


def test_the_report_of_a_failed_run_opens_on_request_only(
    opened: list[str], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    written = [
        Path("build/static_obstacles/x_obstacles.svg"),
        Path("build/routes/x_n0.svg"),
        Path("build/electrical/x_wires.svg"),
    ]
    for path in written:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("<svg/>", encoding="utf-8")
    Path("build/routes/other_n0.svg").write_text("<svg/>", encoding="utf-8")

    report_partial_debug_artifacts("X", debug_svgs_enabled=True)
    assert opened == []
    report_partial_debug_artifacts("X", debug_svgs_enabled=False, open_in_browser=True)
    assert opened == []  # without debug SVGs there is nothing to report
    report_partial_debug_artifacts("X", debug_svgs_enabled=True, open_in_browser=True)
    assert opened == [path.resolve().as_uri() for path in written]


@pytest.mark.parametrize("open_debug_svgs", [False, True])
def test_a_failed_routing_stage_hands_the_switch_to_its_report(
    open_debug_svgs: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    class _Failed(Exception):
        pass

    def fail(*_args: object, **_kwargs: object) -> None:
        raise _Failed

    reported: list[dict[str, object]] = []
    monkeypatch.setattr(flow_optical, "route_match_and_realize", fail)
    monkeypatch.setattr(
        flow_optical,
        "report_partial_debug_artifacts",
        lambda _name, **kwargs: reported.append(kwargs),
    )
    with pytest.raises(_Failed):
        flow_optical.run_photonic_routing_stage(
            benchmark_name="x",
            schematic=schematic_from_links(["a", "b"], {"n0": {"a,o1": "b,i0"}}),
            tables=DeclaredTables(node_types={}, internal_delays_um={"a": 0, "b": 0}),
            unrouted_layout=object(),  # type: ignore[arg-type]
            total_steps=3,
            config=SimpleNamespace(  # type: ignore[arg-type]
                session=None,
                matching=None,
                debug_svgs_enabled=True,
                open_debug_svgs=open_debug_svgs,
                output_directory=Path("there"),
            ),
        )
    assert reported == [
        {
            "debug_svgs_enabled": True,
            "open_in_browser": open_debug_svgs,
            "directory": Path("there"),
        }
    ]
