#!/usr/bin/env python3
"""An installation without the checkout: the wheel, in a fresh environment, routes a circuit.

    python scripts/check_installation.py [--wheel FILE]

Builds the wheel (`maturin build --release`), or takes the one `--wheel`
names, installs it into a fresh virtual environment in a temporary
folder, and routes a small circuit of one's own from an empty directory,
with an empty environment, from the command line and from Python; then
asks the installed package for the local page. Ends with 0 only when the
run says `ok=yes`, the routed GDS is written and nothing was written
beside the installed files. Needs the network (the dependencies come
from PyPI) and, without `--wheel`, the Rust toolchain; about two
minutes.

Written in Python and with nothing but the standard library, so that it
runs where a wheel is built: Linux, macOS and Windows
(`.github/workflows/wheels.yml`). `scripts/check_installation.sh` calls
it with the interpreter of the checkout.

The last line but one says what the routed layout draws, per layer in
square database units: the same circuit on another platform is held to it by
reading the two lines.

    KEEP=1  keeps the temporary folder and prints its path.
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

CIRCUIT = """from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 20})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x=120, y=60))
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="n0"))
    return schematic
"""

# The same circuit from Python: the call of the user guide, section 7.3.
FROM_PYTHON = """
import photonic_router
layout = photonic_router.route_file("../mine.py")
assert layout.name == "routed_mine", layout.name
"""

# The local page: its file is in the wheel, and the circuit as the page
# draws it needs nothing beyond the wheel's own dependencies.
THE_PAGE = """
from importlib.resources import files
import photonic_router
from photonic_router.ui.circuit_data import circuit_data
page = files("photonic_router.ui").joinpath("page.html").read_text(encoding="utf-8")
# the page is served as a shell: a place for the nonce of its policy, none for a token,
# which its script takes from the address and keeps for its tab
assert "{{nonce}}" in page, "the page has no place for the nonce of its policy"
assert "{{token}}" not in page, "the page has a place for the token, which it is served without"
assert "sessionStorage" in page, "the script of the page does not keep the token for its tab"
data = circuit_data(photonic_router.read_circuit("../mine.py"))
assert len(data["instances"]) == 2 and len(data["nets"]) == 1, data
"""

# What the routed layout draws, per layer, merged: one line to hold two platforms to.
THE_LAYOUT = """
import sys
import klayout.db as kdb
layout = kdb.Layout()
layout.read(sys.argv[1])
top = layout.top_cell()
drawn = []
for index in layout.layer_indexes():
    area = kdb.Region(layout.begin_shapes(top.cell_index(), index)).merged().area()
    if area:
        info = layout.get_info(index)
        drawn.append((info.layer, info.datatype, area))
print(" ".join(f"{layer}/{datatype}={area}" for layer, datatype, area in sorted(drawn)))
"""


class Failed(Exception):
    """The installation is not in order; the text says what."""


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--wheel", type=Path, help="a built wheel; without it one is built")
    args = parser.parse_args(argv)
    work = Path(tempfile.mkdtemp(prefix="check_installation_"))
    try:
        wheel = args.wheel.resolve() if args.wheel else built_wheel(work)
        print(f"installation: passed ({check(wheel, work)})")
    except Failed as failed:
        print(f"installation: {failed}")
        return 1
    finally:
        if os.environ.get("KEEP", "0") == "1":
            print(f"kept: {work}")
        else:
            shutil.rmtree(work, ignore_errors=True)
    return 0


def built_wheel(work: Path) -> Path:
    """The wheel of the checkout, built into `work`."""
    built = subprocess.run(
        [sys.executable, "-m", "maturin", "build", "--release", "--out", str(work / "wheels")],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    if built.returncode != 0:
        print(_tail(built.stdout + built.stderr))
        raise Failed("the wheel was not built")
    (wheel,) = (work / "wheels").glob("*.whl")
    return wheel


def check(wheel: Path, work: Path) -> str:
    """Install `wheel` into a fresh environment under `work` and route with it; the name of
    the wheel and what the routed layout draws.

    Raises:
        Failed: a step did not end as it has to.
    """
    if not wheel.is_file():
        raise Failed(f"there is no wheel '{wheel}'")
    venv = work / "venv"
    subprocess.run([sys.executable, "-m", "venv", str(venv)], check=True)
    python = venv / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    installed = subprocess.run(
        [str(python), "-m", "pip", "install", "--quiet", str(wheel)],
        capture_output=True,
        text=True,
        check=False,
    )
    if installed.returncode != 0:
        print(_tail(installed.stdout + installed.stderr))
        raise Failed("the wheel was not installed")
    before = _files_in(venv)

    run = work / "run"
    run.mkdir()
    (run / "mine.py").write_text(CIRCUIT, encoding="utf-8")
    env = _empty_environment(work / "home")
    # -B: the interpreter writes no bytecode into the environment, so that a
    # file beside the installed ones is one the package wrote.
    routed = _run([str(python), "-B", "-m", "photonic_router", "route", "mine.py"], run, env)
    if routed.returncode != 0:
        print(_tail(routed.stdout))
        raise Failed("the run failed")
    if not any(
        line.startswith("SUMMARY benchmark=mine ok=yes nets=1 ")
        for line in routed.stdout.splitlines()
    ):
        print(_tail(routed.stdout, 5))
        raise Failed("the run did not say ok=yes")
    gds_file = run / "build" / "routed_mine.gds"
    if not (gds_file.is_file() and gds_file.stat().st_size):
        raise Failed("no routed GDS")

    from_python = run / "python"
    from_python.mkdir()
    called = _run([str(python), "-B", "-c", FROM_PYTHON], from_python, env)
    if called.returncode != 0:
        print(_tail(called.stdout))
        raise Failed("the call from Python failed")
    of_the_call = from_python / "build" / "routed_mine.gds"
    if not (of_the_call.is_file() and of_the_call.stat().st_size):
        raise Failed("no routed GDS from Python")

    page = _run([str(python), "-B", "-c", THE_PAGE], from_python, env)
    if page.returncode != 0:
        print(_tail(page.stdout))
        raise Failed("the local page is not in the wheel or a circuit cannot be made its data")
    drawn = _run([str(python), "-B", "-c", THE_LAYOUT, str(gds_file)], run, env)
    if drawn.returncode != 0 or not drawn.stdout.strip():
        print(_tail(drawn.stdout))
        raise Failed("the routed GDS cannot be read")
    after = _files_in(venv)
    if before != after:
        raise Failed(f"the run wrote {after - before} file(s) beside the installed ones")
    print(f"installation: the routed layout draws {drawn.stdout.strip().splitlines()[-1]}")
    return wheel.name


def _run(command: list[str], cwd: Path, env: dict[str, str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        command,
        cwd=cwd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )


def _empty_environment(home: Path) -> dict[str, str]:
    """An environment with nothing of the caller's: a path to the system's programs, a home
    of its own and no browser. Windows does not start Python without a few of its own
    variables, which are taken over; and gdsfactory asks for the name of the user when it
    is imported, which Python reads there from `USERNAME` alone (without it the import
    ends with `No module named 'pwd'`; seen in the first run of the workflow)."""
    if os.name != "nt":
        return {"PATH": "/usr/bin:/bin", "HOME": str(home), "BROWSER": "/bin/true"}
    kept = ("SYSTEMROOT", "SYSTEMDRIVE", "WINDIR", "COMSPEC", "PATHEXT", "TEMP", "TMP", "USERNAME")
    env = {name: os.environ[name] for name in kept if name in os.environ}
    system = Path(os.environ.get("SYSTEMROOT", r"C:\Windows"))
    env["PATH"] = os.pathsep.join([str(system / "System32"), str(system)])
    env["USERPROFILE"] = env["HOME"] = str(home)
    env["BROWSER"] = "true"
    env["PYTHONUTF8"] = "1"
    return env


def _files_in(folder: Path) -> int:
    return sum(1 for path in folder.rglob("*") if path.is_file())


def _tail(text: str, lines: int = 20) -> str:
    return "\n".join(text.splitlines()[-lines:])


if __name__ == "__main__":
    sys.exit(main())
