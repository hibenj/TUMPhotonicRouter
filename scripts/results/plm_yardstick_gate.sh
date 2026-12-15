#!/bin/bash
# The comparison of the yardstick with its pin: route the nine cases of
# scripts/results/plm_yardstick.sh into a fresh temporary root (all at
# once, they are independent runs) and compare each with
# docs/plm_yardstick.json (scripts/results/plm_yardstick_table.py
# --compare): its state, what the state is read from (exit code, verdict,
# `plm_groups` and `plm_over_tolerance` of the SUMMARY line), its net
# count, and for a matched case every quantity scripts/results/plm_table.py
# compares. One run per case.
# Exit 0 when every case is as pinned. That a case does not route or does
# not match is its pinned state and no failure (decision 0017); a state
# that differs from the pin, in either direction, is one, and is answered
# by a re-pin with its reason. Run from anywhere; needs the built kernel.
# About a quarter of a minute on the workstation.
#   GATE_KEEP=1  keeps the temporary root and prints its path.
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
root="$(mktemp -d "${TMPDIR:-/tmp}/gate_plm_yardstick_XXXX")"
start=$(date +%s)
cases="$("$R/scripts/results/plm_yardstick.sh" --list | tr '\n' ' ')"
pids=""
for b in $cases; do
  RESULTS_ROOT="$root" "$R/scripts/results/plm_yardstick.sh" "$b" &
  pids="$pids $!"
done
runner_rc=0
for pid in $pids; do wait "$pid" || runner_rc=1; done
"$R/.venv/bin/python" "$R/scripts/results/plm_yardstick_table.py" "$root" --compare "$R/docs/plm_yardstick.json"
rc=$?
[ $runner_rc = 0 ] || { echo "gate: a runner plm_yardstick.sh failed"; rc=1; }
echo "gate wall: $(( $(date +%s) - start )) s"
if [ "${GATE_KEEP:-0}" = 1 ]; then echo "kept: $root"; else rm -rf "$root"; fi
exit $rc
