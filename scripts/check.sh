#!/usr/bin/env bash
# The one entry to every check of this repository
# (docs/standards/CODING.md section 2). This header is the one description
# of what the two stages run; the documents point here.
#
# Usage: scripts/check.sh [--full [--installation]]
#
# Before anything else the script refuses to run when the photonic_router
# that .venv/bin/python imports is not the package of this checkout
# (python/photonic_router): the checks would measure another tree. That is
# the case in a second worktree that shares the .venv of the first
# (CONTRIBUTING.md, "Working in a second worktree").
#
#   (no flag)  The fast stage. It checks the form and runs no test of the
#              router:
#                1. scripts/lint.sh: ruff format, ruff check, the generated
#                   files (docs/CONFIGURATION.md, the stubs of the kernel,
#                   the entries under changelog.d/), mypy, the quality
#                   ratchet, cargo fmt, cargo clippy, cargo doc;
#                2. the tests of the harness itself
#                   (tests/test_coding_standards.py,
#                   tests/test_quality_ratchet.py).
#              The commit hook (scripts/hooks/pre-commit) runs this stage.
#              About a minute with a built target directory (70 s on
#              2026-12-22).
#   --full     Run once per pull request, on its last state
#              (docs/standards/CHANGES.md, "Ready"). In this order:
#                1. the kernel is built (maturin develop --release);
#                2. the fast stage;
#                3. scripts/test_baseline.sh: the Rust tests and the whole
#                   Python suite, tests/e2e included, against the pin;
#                4. scripts/results/gate_short.sh: nine paper cells;
#                5. scripts/results/plm_gate.sh: two path-length cells;
#                6. the electrical suite
#                   (scripts/benchmark_electrical.py --suite);
#                7. scripts/generated_circuits_check.py;
#                8. scripts/private_circuits_check.py, which routes the
#                   circuits of benchmarks/private/ and passes with a line
#                   that says so where the directory is missing.
#              The build comes first because the fast stage compares
#              python/photonic_router/_rust.pyi with the built kernel: on
#              a commit that changes the kernel's interface it would
#              compare with the kernel of the commit checked before.
#              About three quarters of an hour (2026-12-22: 45 minutes on
#              a workstation, 33 to 39 of them the Python suite; 32 to 43
#              minutes on a runner of GitHub, which has no private
#              circuits, and 34 to 45 for its whole job with the build).
#              This is the one place that states the durations.
#   --installation
#              With --full, as a last stage: scripts/check_installation.sh
#              builds the wheel, installs it into a fresh environment and
#              routes a circuit. Off by default because it needs the
#              network. The job of the full check on GitHub
#              (.github/workflows/ci.yml) runs it as a step of its own.
#
# One check stands beside the two stages: scripts/check_page.sh, the browser
# tests of the local page. The commit hook runs it after the fast stage for
# a commit that stages a file under python/photonic_router/ui/ or one of
# those tests; --full runs
# the same tests as part of the Python suite. Its header says what it does.
#
# The script stops at the first stage that fails and exits with its code.

set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

USAGE="usage: scripts/check.sh [--full [--installation]]"
FULL=0
INSTALLATION=0
for argument in "$@"; do
    case "$argument" in
        --full) FULL=1 ;;
        --installation) INSTALLATION=1 ;;
        *) echo "$USAGE" >&2; exit 2 ;;
    esac
done
if [[ "$INSTALLATION" == 1 && "$FULL" == 0 ]]; then
    echo "$USAGE" >&2
    echo "--installation is a stage after the full stages; give --full with it." >&2
    exit 2
fi

# find_spec looks the package up without importing it.
own="$PWD/python/photonic_router"
imported="$(.venv/bin/python -c 'import importlib.util as u; s = u.find_spec("photonic_router"); print(s.submodule_search_locations[0] if s and s.submodule_search_locations else "nothing")')"
if [[ "$(realpath -m "$imported")" != "$(realpath -m "$own")" ]]; then
    echo "check: .venv/bin/python imports photonic_router from" >&2
    echo "         $imported" >&2
    echo "       and not from this checkout:" >&2
    echo "         $own" >&2
    echo "       The checks would measure that tree. Set" >&2
    echo "         export PYTHONPATH=\"$PWD/python:$PWD\"" >&2
    echo "       and run again (CONTRIBUTING.md, \"Working in a second worktree\")." >&2
    exit 2
fi

if [[ "$FULL" == 1 ]]; then
    echo "== build the kernel =="
    .venv/bin/maturin develop --release
fi

scripts/lint.sh

echo "== harness tests =="
.venv/bin/python -m pytest -q tests/test_coding_standards.py tests/test_quality_ratchet.py

if [[ "$FULL" == 1 ]]; then
    echo "== test baseline =="
    scripts/test_baseline.sh
    echo "== gate: paper cells =="
    scripts/results/gate_short.sh
    echo "== gate: PLM cells =="
    scripts/results/plm_gate.sh
    echo "== electrical suite =="
    electrical_out="$(mktemp)"
    if ! .venv/bin/python scripts/benchmark_electrical.py --suite --check --compare-baseline > "$electrical_out"; then
        # The violations are in the JSON the script prints; show them.
        grep -B6 -A1 '"tolerance"\|"operator"' "$electrical_out" | head -60
        echo "electrical suite: a guardrail or a pinned metric is violated (full output: $electrical_out)"
        exit 1
    fi
    rm -f "$electrical_out"
    echo "electrical suite: guardrails hold, metrics match the pin"
    echo "== generated circuits =="
    .venv/bin/python scripts/generated_circuits_check.py
    echo "== private circuits =="
    .venv/bin/python scripts/private_circuits_check.py
fi

if [[ "$INSTALLATION" == 1 ]]; then
    echo "== installation =="
    scripts/check_installation.sh
fi

STAGES=fast
if [[ "$FULL" == 1 ]]; then STAGES=full; fi
if [[ "$INSTALLATION" == 1 ]]; then STAGES="full, with the installation"; fi
echo "check: all stages passed ($STAGES)."
