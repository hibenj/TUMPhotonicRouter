#!/bin/bash
# The reproduction gate (ExecPlan 2026-09-22 Milestone 0): route the nine
# smallest paper cells (Benes 4x4 / 8x8, ADEPT 8x8; baseline, the guided router,
# the tile router) into a fresh temporary root and compare the verdict of each
# run (ok=yes), crossings, GDS length and verifier errors against the numbers
# main is held to (docs/routed_results.json). The three benchmarks are named to the comparison, so a cell
# without a run is a mismatch, and the gate stops when the runner fails. Exit
# 0 only when all nine cells match. About two minutes. Run from anywhere; needs the built kernel.
#   GATE_KEEP=1  keeps the temporary root and prints its path.
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
root="$(mktemp -d "${TMPDIR:-/tmp}/gate_short_XXXX")"
if RESULTS_ROOT="$root" "$R/scripts/results/reproduce_paper.sh" short; then
  # The benchmarks of `reproduce_paper.sh short`.
  "$R/.venv/bin/python" "$R/scripts/results/compare_results.py" "$root" "$R/docs/routed_results.json" \
    --benchmarks benes_4x4_flat,benes_8x8_flat,multiportmmi_8x8
  rc=$?
else
  echo "gate: the runner reproduce_paper.sh failed; nothing is compared"; rc=1
fi
if [ "${GATE_KEEP:-0}" = 1 ]; then echo "kept: $root"; else rm -rf "$root"; fi
exit $rc
