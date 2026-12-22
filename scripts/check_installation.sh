#!/bin/bash
# An installation without the checkout: build the wheel, install it into a
# fresh virtual environment in a temporary folder, and route a small circuit
# of one's own from an empty directory, with an empty environment, from the
# command line and from Python. Exit 0
# only when the run says `ok=yes`, the routed GDS is written and nothing was
# written beside the installed files. Needs the network (the dependencies
# come from PyPI) and the Rust toolchain; about two minutes.
#   KEEP=1  keeps the temporary folder and prints its path.
set -eu
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PYTHON="${PYTHON:-$R/.venv/bin/python}"
work="$(mktemp -d "${TMPDIR:-/tmp}/check_installation_XXXX")"
trap '[ "${KEEP:-0}" = 1 ] && echo "kept: $work" || rm -rf "$work"' EXIT

(cd "$R" && "$PYTHON" -m maturin build --release --out "$work/wheels" >"$work/build.log" 2>&1) \
  || { tail -20 "$work/build.log"; echo "installation: the wheel was not built"; exit 1; }
"$PYTHON" -m venv "$work/venv"
"$work/venv/bin/pip" install --quiet "$work"/wheels/*.whl
before="$(find "$work/venv" -type f | wc -l)"

mkdir "$work/run"
cat > "$work/run/mine.py" <<'CIRCUIT'
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 20})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x=120, y=60))
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="n0"))
    return schematic
CIRCUIT

# -B: the interpreter writes no bytecode into the environment, so that a
# file beside the installed ones is one the package wrote.
cd "$work/run"
env -i PATH=/usr/bin:/bin HOME="$work/home" BROWSER=/bin/true \
  "$work/venv/bin/python" -B -m photonic_router route mine.py >"$work/run.log" 2>&1 \
  || { tail -20 "$work/run.log"; echo "installation: the run failed"; exit 1; }
grep -q "^SUMMARY benchmark=mine ok=yes nets=1 " "$work/run.log" \
  || { tail -5 "$work/run.log"; echo "installation: the run did not say ok=yes"; exit 1; }
[ -s build/routed_mine.gds ] || { echo "installation: no routed GDS"; exit 1; }

# The same circuit from Python: the call of the user guide, section 7.3.
mkdir "$work/run/python" && cd "$work/run/python"
env -i PATH=/usr/bin:/bin HOME="$work/home" BROWSER=/bin/true \
  "$work/venv/bin/python" -B -c '
import photonic_router
layout = photonic_router.route_file("../mine.py")
assert layout.name == "routed_mine", layout.name
' >"$work/python.log" 2>&1 \
  || { tail -20 "$work/python.log"; echo "installation: the call from Python failed"; exit 1; }
[ -s build/routed_mine.gds ] || { echo "installation: no routed GDS from Python"; exit 1; }
# The local page: its file is in the wheel, and the circuit as the page
# draws it needs nothing beyond the wheel's own dependencies.
env -i PATH=/usr/bin:/bin HOME="$work/home" BROWSER=/bin/true \
  "$work/venv/bin/python" -B -c '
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
' >"$work/page.log" 2>&1 \
  || { tail -20 "$work/page.log"; echo "installation: the local page is not in the wheel or a circuit cannot be made its data"; exit 1; }
after="$(find "$work/venv" -type f | wc -l)"
[ "$before" = "$after" ] \
  || { echo "installation: the run wrote $((after - before)) file(s) beside the installed ones"; exit 1; }
echo "installation: passed ($(basename "$work"/wheels/*.whl))"
