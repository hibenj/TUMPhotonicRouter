"""The worked example of the user guide, section 7.1: its commands are run as written,
and what the guide quotes of their output is what they print."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import IO

REPO_ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = REPO_ROOT / "docs" / "examples" / "own_gds"
GUIDE = (REPO_ROOT / "docs" / "USER_GUIDE.md").read_text(encoding="utf-8")


def _run(
    folder: Path, *arguments: str, stdout: IO[str] | int = subprocess.PIPE
) -> subprocess.CompletedProcess[str]:
    environment = dict(
        os.environ,
        BROWSER="/bin/true",
        PYTHONPATH=os.pathsep.join([str(REPO_ROOT / "python"), str(REPO_ROOT)]),
    )
    return subprocess.run(
        [sys.executable, *arguments],
        cwd=folder,
        env=environment,
        stdout=stdout,
        stderr=subprocess.PIPE,
        text=True,
        check=False,
    )


def _summary(run: subprocess.CompletedProcess[str]) -> str:
    (line,) = (line for line in run.stdout.splitlines() if line.startswith("SUMMARY "))
    return line


def _route(folder: Path, *flags: str) -> subprocess.CompletedProcess[str]:
    return _run(folder, "-m", "photonic_router", "route", "chip.gds", *flags)


def _instance_lines(netlist: str) -> list[str]:
    return [line for line in netlist.splitlines() if line.startswith("X")]


def _quoted(first_line: str, last_line: str) -> list[str]:
    """The lines the guide quotes from `first_line` to `last_line`, both included."""
    start = GUIDE.index(first_line)
    return GUIDE[start : GUIDE.index(last_line, start) + len(last_line)].splitlines()


def test_the_steps_of_the_guide_route_and_match_the_example(tmp_path: Path) -> None:
    # 1. the GDS
    written = _run(tmp_path, str(EXAMPLE / "make_chip.py"))
    assert written.returncode == 0, written.stderr
    assert (tmp_path / "chip.gds").is_file()

    # without a netlist a run says so and names the switch
    refused = _route(tmp_path)
    assert refused.returncode == 2
    assert "--describe-circuit true prints one to fill in" in refused.stderr

    # 2. the netlist to fill in, sent to its own path
    netlist = tmp_path / "chip.cir"
    with netlist.open("w", encoding="utf-8") as to_the_file:
        to_fill_in = _run(
            tmp_path,
            *("-m", "photonic_router", "route", "chip.gds", "--describe-circuit", "true"),
            stdout=to_the_file,
        )
    assert to_fill_in.returncode == 0, to_fill_in.stderr
    printed = _instance_lines(netlist.read_text(encoding="utf-8"))
    assert len(printed) == 7
    assert "\n".join(printed) in GUIDE

    # 3. the ports joined: the guide's lines are the example's file
    joined = (EXAMPLE / "chip.cir").read_text(encoding="utf-8")
    assert "\n".join(_instance_lines(joined)) in GUIDE
    assert [line.split()[0] for line in _instance_lines(joined)] == [
        line.split()[0] for line in printed
    ]
    netlist.write_text(joined, encoding="utf-8")

    # 4. the report
    described = _route(tmp_path, "--describe-circuit", "true")
    assert described.returncode == 0, described.stderr
    report = described.stdout.splitlines()
    for line in _quoted("  instances: 7 of 3 kinds", "  outputs (2): out_1, out_2 [the component"):
        assert not line or any(printed_line.startswith(line) for printed_line in report), line
    for line in _quoted("Missing for path-length matching: 1 entry.", "inside one, in um"):
        assert line in report, line

    # 5. routed
    routed = _route(tmp_path)
    assert routed.returncode == 0, routed.stderr[-2000:]
    assert _summary(routed).startswith("SUMMARY benchmark=chip ok=yes nets=7 ")
    assert (tmp_path / "build" / "routed_chip.gds").is_file()

    # 6. matched, with the entry of the example's `.toml`, which the guide shows
    entry = (EXAMPLE / "chip.toml").read_text(encoding="utf-8")
    assert entry.strip() in GUIDE
    without_the_entry = _route(tmp_path, "--path-length-matching", "true")
    assert without_the_entry.returncode == 2
    assert "[kinds.phase_section]" in without_the_entry.stderr
    shutil.copy(EXAMPLE / "chip.toml", tmp_path / "chip.toml")
    matched = _route(tmp_path, "--path-length-matching", "true")
    assert matched.returncode == 0, matched.stderr[-2000:]
    assert " ok=yes " in _summary(matched)
    quoted = "plm_groups=2 plm_over_tolerance=0 meander_inserted_um=64.7"
    assert " ".join(GUIDE.split()).count(quoted) == 1
    assert quoted in _summary(matched)
