"""The worked example of the user guide, section 7.1: its commands are run as written,
and what the guide quotes of their output is what they print."""

from __future__ import annotations

import contextlib
import os
import shutil
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = REPO_ROOT / "docs" / "examples" / "own_gds"
GUIDE = (REPO_ROOT / "docs" / "USER_GUIDE.md").read_text(encoding="utf-8")


def _commands() -> list[list[str]]:
    """The command lines of section 7.1 of the guide, in its order, as words."""
    section = GUIDE[GUIDE.index("### 7.1 From a GDS") : GUIDE.index("### 7.2 From a Python module")]
    blocks = section.split("```bash\n")[1:]
    return [block.split("\n```")[0].split() for block in blocks]


def _run(folder: Path, command: list[str]) -> subprocess.CompletedProcess[str]:
    """Run a command of the guide in `folder`, which stands for `build/own_gds`.

    The words are the guide's. `../../` is the root of the repository,
    and its `.venv/bin/python` is the interpreter of this test run. A
    command that ends in `> <file>` writes its output there, as the shell
    does: the file is made empty before the program starts.
    """
    words = [
        sys.executable
        if word == "../../.venv/bin/python"
        else word.replace("../../", f"{REPO_ROOT}/", 1)
        if word.startswith("../../")
        else word
        for word in command
    ]
    assert words[0] == sys.executable, command
    to_file = words[-2] == ">"
    if to_file:
        target, words = folder / words[-1], words[:-2]
    environment = dict(
        os.environ,
        BROWSER="/bin/true",
        PYTHONPATH=os.pathsep.join([str(REPO_ROOT / "python"), str(REPO_ROOT)]),
    )
    with target.open("w", encoding="utf-8") if to_file else contextlib.nullcontext() as out:
        return subprocess.run(
            words,
            cwd=folder,
            env=environment,
            stdout=out if to_file else subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            check=False,
        )


def _summary(run: subprocess.CompletedProcess[str]) -> str:
    (line,) = (line for line in run.stdout.splitlines() if line.startswith("SUMMARY "))
    return line


def _instance_lines(netlist: str) -> list[str]:
    return [line for line in netlist.splitlines() if line.startswith("X")]


def _quoted(first_line: str, last_line: str) -> list[str]:
    """The lines the guide quotes from `first_line` to `last_line`, both included."""
    start = GUIDE.index(first_line)
    return GUIDE[start : GUIDE.index(last_line, start) + len(last_line)].splitlines()


def test_the_steps_of_the_guide_route_and_match_the_example(tmp_path: Path) -> None:
    folder, write, to_fill_in, describe, route, match = _commands()
    assert folder == ["mkdir", "-p", "build/own_gds", "&&", "cd", "build/own_gds"]

    # 1. the GDS
    written = _run(tmp_path, write)
    assert written.returncode == 0, written.stderr
    assert (tmp_path / "chip.gds").is_file()

    # without a netlist a run says so and names the switch
    refused = _run(tmp_path, route)
    assert refused.returncode == 2
    assert "--describe-circuit true prints one to fill in" in refused.stderr

    # 2. the netlist to fill in, sent to its own path
    netlist = tmp_path / "chip.cir"
    assert to_fill_in[-2:] == [">", "chip.cir"]
    printed_netlist = _run(tmp_path, to_fill_in)
    assert printed_netlist.returncode == 0, printed_netlist.stderr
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
    described = _run(tmp_path, describe)
    assert described.returncode == 0, described.stderr
    report = described.stdout.splitlines()
    for line in _quoted("  instances: 7 of 3 kinds", "  outputs (2): out_1, out_2 [the component"):
        assert not line or any(printed_line.startswith(line) for printed_line in report), line
    for line in _quoted("Missing for path-length matching: 1 entry.", "inside one, in um"):
        assert line in report, line

    # 5. routed
    routed = _run(tmp_path, route)
    assert routed.returncode == 0, routed.stderr[-2000:]
    assert _summary(routed).startswith("SUMMARY benchmark=chip ok=yes nets=7 ")
    assert (tmp_path / "build" / "routed_chip.gds").is_file()

    # 6. matched, with the entry of the example's `.toml`, which the guide shows
    entry = (EXAMPLE / "chip.toml").read_text(encoding="utf-8")
    assert entry.strip() in GUIDE
    without_the_entry = _run(tmp_path, match)
    assert without_the_entry.returncode == 2
    assert "[kinds.phase_section]" in without_the_entry.stderr
    shutil.copy(EXAMPLE / "chip.toml", tmp_path / "chip.toml")
    matched = _run(tmp_path, match)
    assert matched.returncode == 0, matched.stderr[-2000:]
    assert " ok=yes " in _summary(matched)
    quoted = "plm_groups=2 plm_over_tolerance=0 meander_inserted_um=64.7"
    assert " ".join(GUIDE.split()).count(quoted) == 1
    assert quoted in _summary(matched)
