"""The directory a run writes into is an option (`OutputOptions.directory`, `--output-dir`).

Its default is `build` under the directory the run is started in, as
before; two runs in one process can be given two directories.
"""

from __future__ import annotations

from pathlib import Path

import photonic_router
import pytest
from photonic_router import cli
from photonic_router.flow_config import debug_artifact_routing_options
from photonic_router.flow_options import FlowOptions, OutputOptions
from photonic_router.flow_plm import failed_matching_report_file, forget_failed_matching_report
from photonic_router.flow_reporting import cleanup_debug_artifacts, routed_gds_file
from photonic_router.flow_stats import FlowRun
from photonic_router.routing.options import DEFAULT_OUTPUT_DIR, DebugOptions

from tests.fixtures.sessions import settings_for_test
from tests.test_route_file import _CIRCUIT


def _files(directory: Path) -> list[str]:
    return sorted(
        str(file.relative_to(directory)) for file in directory.rglob("*") if file.is_file()
    )


def test_the_default_is_build_everywhere_it_is_named():
    assert Path("build") == DEFAULT_OUTPUT_DIR
    assert OutputOptions().directory == DEFAULT_OUTPUT_DIR
    assert DebugOptions().output_dir is None  # resolved by the session settings
    assert FlowRun("x", 3, None).output_directory == DEFAULT_OUTPUT_DIR
    assert routed_gds_file("x") == Path("build/routed_x.gds")
    assert failed_matching_report_file("X") == Path("build/verification/x_failed_matching.json")


def test_the_files_of_a_run_are_named_under_its_directory(tmp_path):
    assert routed_gds_file("x", tmp_path) == tmp_path / "routed_x.gds"
    assert failed_matching_report_file("X", tmp_path) == (
        tmp_path / "verification" / "x_failed_matching.json"
    )
    assert debug_artifact_routing_options(
        debug_svgs_enabled=True,
        debug_route_indices=None,
        collect_attempt_diagnostics=False,
        directory=tmp_path,
    ) == (tmp_path, None)
    assert debug_artifact_routing_options(
        debug_svgs_enabled=False,
        debug_route_indices=None,
        collect_attempt_diagnostics=False,
        directory=tmp_path,
    ) == (None, None)


def test_what_a_run_removes_first_is_removed_in_its_directory_only(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    stale = [
        Path(root) / part
        for root in ("build", "other")
        for part in ("routes/x_1.svg", "verification/x_failed_matching.json", "crossings/x_c.txt")
    ]
    for file in stale:
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text("old")

    cleanup_debug_artifacts("X", Path("other"))
    forget_failed_matching_report("X", Path("other"))

    assert _files(Path("other")) == []
    assert len(_files(Path("build"))) == 3


@pytest.mark.e2e
def test_a_run_writes_into_the_directory_it_is_given_and_nowhere_else(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    out = tmp_path / "runs" / "first"

    result = photonic_router.run_file("mine.py", options=FlowOptions.from_names(directory=out))

    assert result.ok
    assert result.gds_file == out / "routed_mine.gds"
    assert _files(out) == [
        "crossings/mine_crossings.json",
        "crossings/mine_crossings.txt",
        "routed_mine.gds",
        "verification/mine_crossing_verification.json",
        "verification/mine_gds_verification.json",
        "verification/mine_photonic_verification.json",
    ]
    assert not Path("build").exists()


@pytest.mark.e2e
def test_two_runs_in_one_process_keep_their_files_apart(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    first = photonic_router.run_file("mine.py", options=FlowOptions.from_names(directory=Path("a")))
    second = photonic_router.run_file("mine.py")

    # absolute: the caller may stand somewhere else when it reads the file
    assert first.gds_file == tmp_path / "a" / "routed_mine.gds"
    assert second.gds_file == tmp_path / "build" / "routed_mine.gds"
    assert _files(Path("a")) == _files(Path("build"))


@pytest.mark.e2e
def test_the_command_line_takes_the_directory(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    cli.main(["mine.py", "--output-dir", "elsewhere"])

    assert Path("elsewhere/routed_mine.gds").stat().st_size > 0
    assert Path("elsewhere/verification/mine_gds_verification.json").exists()
    assert not Path("build").exists()


@pytest.mark.parametrize(
    ("output_dir", "debug_dir", "resolved"),
    [
        (Path("out"), Path("debug"), Path("out")),
        (None, Path("debug"), Path("debug")),
        (None, None, DEFAULT_OUTPUT_DIR),
    ],
)
def test_the_session_resolves_its_directory_once(output_dir, debug_dir, resolved):
    settings = settings_for_test(output_dir=output_dir, debug_dir=debug_dir)

    assert Path(settings.output_dir) == resolved


def test_a_directory_given_as_a_string_is_held_as_a_path():
    """A caller from Python writes `directory="out"`; the run joins paths onto it."""
    assert OutputOptions(directory="out").directory == Path("out")  # type: ignore[arg-type]
    assert FlowOptions.from_names(benchmark_name="x", directory="out").output.directory == Path(
        "out"
    )
