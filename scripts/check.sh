#!/usr/bin/env bash
# The one entry to every check of this repository
# (docs/standards/CODING.md section 2).
#
# Usage: scripts/check.sh [--full]
#   (no flag)  The fast stage, about ten seconds: scripts/lint.sh (format,
#              lint sets, generated files, quality ratchet, clippy, the build
#              of the kernel's documentation) and the
#              tests of the harness itself. The commit hook
#              (scripts/hooks/pre-commit) runs this stage.
#   --full     The kernel is rebuilt, then the fast stage runs and the
#              behaviour is checked: scripts/test_baseline.sh, the two
#              gates, the electrical suite, the generated circuits and,
#              where benchmarks/private/ exists, the private circuits. The
#              build comes first because
#              the fast stage compares python/photonic_router/_rust.pyi
#              with the built kernel: on a commit that changes the kernel's
#              interface it would compare with the kernel of the commit
#              checked before.
#              About fifteen minutes; run it before a slice is committed.
#
# The script stops at the first stage that fails and exits with its code.

set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

FULL=0
case "${1:-}" in
    "") ;;
    --full) FULL=1 ;;
    *) echo "usage: scripts/check.sh [--full]" >&2; exit 2 ;;
esac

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

echo "check: all stages passed ($([[ "$FULL" == 1 ]] && echo full || echo fast))."
