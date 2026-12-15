#!/bin/bash
# The reproduction gate: route the nine
# smallest paper cells (Benes 4x4 / 8x8, ADEPT 8x8; discover, the guided router,
# the tile router) into a fresh temporary root and compare the verdict of each
# run (ok=yes), crossings, GDS length and verifier errors against the numbers
# main is held to (docs/routed_results.json). The three benchmarks are named to the comparison, so a cell
# without a run is a mismatch, and the gate stops when the runner fails. Exit
# 0 only when all nine cells match, their count of search attempts is the
# pinned one and, on the machine of the pin, their routing time together is
# at most 15 % above its pinned value. About two minutes; up to six when the
# time is above the limit. Run from anywhere; needs the built kernel.
#   GATE_KEEP=1  keeps the temporary root and prints its path.
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
pins="$R/docs/routed_results.json"
sums=""; rc=1
# The run time: a sum above the limit is run again, up to three runs, and
# the smallest sum counts (scripts/results/run_time.py says why).
for attempt in 1 2 3; do
  root="$(mktemp -d "${TMPDIR:-/tmp}/gate_short_XXXX")"
  if RESULTS_ROOT="$root" "$R/scripts/results/reproduce_paper.sh" short; then
    # The benchmarks of `reproduce_paper.sh short`.
    "$R/.venv/bin/python" "$R/scripts/results/compare_results.py" "$root" "$pins" \
      --benchmarks benes_4x4_flat,benes_8x8_flat,multiportmmi_8x8
    rc=$?
    if [ $rc = 0 ]; then
      last=(); [ $attempt = 3 ] && last=(--last)
      said="$("$R/.venv/bin/python" "$R/scripts/results/run_time.py" "$root" "$pins" \
        ${sums:+--earlier "$sums"} ${last[@]+"${last[@]}"})"
      rc=$?
      echo "$said" | grep -v '^sum_s='
      sums="${sums:+$sums,}$(echo "$said" | sed -n 's/^sum_s=//p')"
    fi
  else
    echo "gate: the runner reproduce_paper.sh failed; nothing is compared"; rc=1
  fi
  if [ "${GATE_KEEP:-0}" = 1 ]; then echo "kept: $root"; else rm -rf "$root"; fi
  [ $rc = 3 ] || break
done
exit $rc
