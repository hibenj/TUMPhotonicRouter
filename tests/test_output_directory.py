"""The directory a run writes into is an option (`OutputOptions.directory`, `--output-dir`).

Its default is `build` under the directory the run is started in, as
before; two runs in one process can be given two directories.
"""

from __future__ import annotations

import os
import re
import threading
from pathlib import Path

import gdsfactory as gf
import photonic_router
import pytest
from gdsfactory.gpdk import get_generic_pdk
from photonic_router import cli
from photonic_router.flow_config import debug_artifact_routing_options
from photonic_router.flow_options import FlowOptions, OutputOptions
from photonic_router.flow_plm import failed_matching_report_file, forget_failed_matching_report
from photonic_router.flow_reporting import (
    cleanup_debug_artifacts,
    routed_gds_file,
    unfinished_file_of,
    write_or_show_routed_layout,
)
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


def _layout(name: str = "whole"):
    get_generic_pdk().activate()
    return gf.components.straight(length=10).dup(name)


def test_the_layout_is_written_whole_under_its_name_and_nothing_stays_beside_it(tmp_path):
    written = write_or_show_routed_layout(
        benchmark_name="x", routed_layout=_layout(), show_klayout=False, directory=tmp_path
    )

    assert written == tmp_path / "routed_x.gds"
    assert _files(tmp_path) == ["routed_x.gds"]
    assert gf.import_gds(written).area(layer=(1, 0)) == pytest.approx(5.0)


def test_a_write_that_ends_half_way_leaves_the_file_of_the_run_before(tmp_path, monkeypatch):
    """Review of pull request 256, point 2: a stopped run left half a file over the good one."""
    before = write_or_show_routed_layout(
        benchmark_name="x", routed_layout=_layout(), show_klayout=False, directory=tmp_path
    )
    assert before is not None
    good = before.read_bytes()
    into: list[Path] = []

    def half_a_file(_layout, file, **_options):
        into.append(Path(file))
        Path(file).write_bytes(good[: len(good) // 2])
        raise KeyboardInterrupt

    monkeypatch.setattr(type(_layout()), "write_gds", half_a_file)

    with pytest.raises(KeyboardInterrupt):
        write_or_show_routed_layout(
            benchmark_name="x",
            routed_layout=_layout("other"),
            show_klayout=False,
            directory=tmp_path,
        )

    (written_into,) = into
    assert written_into.parent == tmp_path and written_into != before
    assert re.fullmatch(rf"unfinished_routed_x_{os.getpid()}_[0-9a-f]{{8}}\.gds", written_into.name)
    assert before.read_bytes() == good
    assert _files(tmp_path) == ["routed_x.gds"]


def test_the_file_written_beside_keeps_the_ending_and_is_no_routed_layout_to_a_search(tmp_path):
    """The scripts of the results take the first `routed_*.gds` of a directory."""
    beside = unfinished_file_of(Path("build/routed_a.b.gds"))
    assert beside.parent == Path("build") and beside.name.startswith("unfinished_routed_a.b_")
    assert beside.suffix == ".gds" and unfinished_file_of(Path("out/routed_x.oas")).suffix == ".oas"
    assert unfinished_file_of(Path("build/routed_x.gds")) != unfinished_file_of(
        Path("build/routed_x.gds")
    )
    left_behind = unfinished_file_of(routed_gds_file("x", tmp_path))
    left_behind.write_bytes(b"half")

    assert list(tmp_path.glob("routed_*.gds")) == []


def test_two_runs_that_write_the_same_name_at_once_both_end_and_leave_one_whole_layout(
    tmp_path, monkeypatch
):
    """Second review of pull request 257, point 3: with one name beside, each broke the other.

    Both writes are inside the write at the same moment (a barrier), so
    with a shared neighbouring file the second move finds no file.
    """
    layouts = [_layout("one"), _layout("two")]
    real = type(layouts[0]).write_gds
    both_write = threading.Barrier(2, timeout=30)

    def write_while_the_other_writes(layout, file, **options):
        real(layout, file, **options)
        both_write.wait()

    monkeypatch.setattr(type(layouts[0]), "write_gds", write_while_the_other_writes)
    ended: list[Path | BaseException | None] = []

    def run(layout) -> None:
        try:
            ended.append(
                write_or_show_routed_layout(
                    benchmark_name="x", routed_layout=layout, show_klayout=False, directory=tmp_path
                )
            )
        except BaseException as error:
            ended.append(error)

    threads = [threading.Thread(target=run, args=(layout,)) for layout in layouts]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(60)

    assert ended == [tmp_path / "routed_x.gds"] * 2
    assert _files(tmp_path) == ["routed_x.gds"]
    assert gf.import_gds(tmp_path / "routed_x.gds").area(layer=(1, 0)) == pytest.approx(5.0)
