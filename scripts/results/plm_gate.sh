#!/bin/bash
# The PLM gate: route heater_s_mod and cascade_8_compact
# into a fresh temporary root (both at once, they are independent runs) and
# compare GDS length, meander length, group count, groups over tolerance,
# realized spreads, nets, rc and verifier errors, and of the check of the
# written file the number of failures, the measure and the two measured
# spreads (to 1e-6 um), against the stored baseline
# docs/plm_baseline.json (scripts/results/plm_table.py --compare). Exit 0
# only when both cells match: the two benchmarks are named to the comparison,
# so a cell without a run is a mismatch, and a runner that fails fails the
# gate. Like gate_short.sh for the crossing engine:
# the check for every change to the path-length matching. Run from anywhere; needs the
# built kernel. About two to three minutes on the workstation.
#   GATE_KEEP=1  keeps the temporary root and prints its path.
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
root="$(mktemp -d "${TMPDIR:-/tmp}/gate_plm_XXXX")"
start=$(date +%s)
cells="heater_s_mod cascade_8_compact"
pids=""
for b in $cells; do
  RESULTS_ROOT="$root" "$R/scripts/results/plm_baseline.sh" "$b" &
  pids="$pids $!"
done
runner_rc=0
for pid in $pids; do wait "$pid" || runner_rc=1; done
"$R/.venv/bin/python" "$R/scripts/results/plm_table.py" "$root" --compare "$R/docs/plm_baseline.json" \
  --benchmarks "${cells// /,}"
rc=$?
[ $runner_rc = 0 ] || { echo "gate: a runner plm_baseline.sh failed"; rc=1; }
echo "gate wall: $(( $(date +%s) - start )) s"
if [ "${GATE_KEEP:-0}" = 1 ]; then echo "kept: $root"; else rm -rf "$root"; fi
exit $rc
