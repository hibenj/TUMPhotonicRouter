#!/bin/bash
# The yardstick for path-length matching (design note 0010, section 4;
# decision 0017): nine cases that do not have to route. Seven circuits
# after ELITE's cases (benchmarks/elite.py), cascade_16_folded_compact at
# a column pitch of 700 um, and heater_s_mod with its nets in the order of
# its netlist. Each is routed once under its own `[flags]`
# (benchmarks/<case>.toml; `routing_flow.py <case>` applies them) and
# archived under RESULTS_ROOT (default results_plm_yardstick/) with the
# config label `plm`. The state of a case is read from that one run, its
# exit code and its SUMMARY line (scripts/results/plm_yardstick_table.py):
# a run whose matching fails fills `plm_groups` and `plm_over_tolerance`
# there and a run whose routing fails leaves them `-`. The runs are made
# through scripts/results/run_counting_combs.py, which is routing_flow.py
# with one more line in the log: the combs the run drew, for the U-turns
# and the box area of scripts/results/plm_yardstick_report.py. A run whose
# matching fails archives the report of its matching
# (<case>_failed_matching.json), which that script reads.
#
# This script reads no run. It holds one thing about the archive: a run
# that leaves no log of its own under RESULTS_ROOT is said in the log and
# makes the exit code 1, because in a root that is used again the table
# would otherwise show the older run of the case as this one.
#
# Usage: plm_yardstick.sh [all|<case>...]      (default all, sequential)
#        plm_yardstick.sh --list                prints the case names
# One case per call is the unit, so a machine with cores to spare runs
#   parallel -j 9 scripts/results/plm_yardstick.sh ::: $(scripts/results/plm_yardstick.sh --list)
# Environment: RESULTS_ROOT (archive root), PLM_TIMEOUT_S (per run, default
# 3600), and `touch $RESULTS_ROOT/STOP` skips every run not yet started.
# The log is $RESULTS_ROOT/reproduce.txt, one line per run. The cases are
# in neither plm_baseline.sh nor REQUIRED_CELLS of scripts/logic_check.py.
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$R" || exit 1
YARDSTICK_CASES="elite_opa4 elite_opa9 elite_opa16 elite_odl6 elite_bba8a elite_bba8b elite_bba14"
YARDSTICK_CASES="$YARDSTICK_CASES cascade_16_folded_compact_700 heater_s_mod_netlist_order"
if [ "${1:-}" = "--list" ]; then echo "$YARDSTICK_CASES" | tr ' ' '\n'; exit 0; fi
export RESULTS_ROOT="${RESULTS_ROOT:-$R/results_plm_yardstick}"; mkdir -p "$RESULTS_ROOT"
export ROUTING_ENTRY=scripts/results/run_counting_combs.py
timeout_s="${PLM_TIMEOUT_S:-3600}"
log="$RESULTS_ROOT/reproduce.txt"; say() { echo "$(date -Is) $*" >> "$log"; }
not_archived=0
one() { # <case>
  [ -f "$RESULTS_ROOT/STOP" ] && { say "STOP: skipped $1"; return; }
  local out before latest
  before=$(mktemp "$RESULTS_ROOT/.before_$1_XXXX")
  out=$(timeout -s TERM -k 30 "$timeout_s" scripts/results/run_and_archive.sh plm "$1" 2>&1 | tail -2 | tr '\n' ' ')
  say "plm $1 | $out"
  # the newest archive of the case must hold a log written after `before`
  latest=$(ls -d "$RESULTS_ROOT/$1/plm"/*/ 2>/dev/null | tail -1)
  if [ -z "$latest" ] || [ ! "${latest}run.log" -nt "$before" ]; then
    say "plm $1 | NO LOG OF THIS RUN in the archive; a table of this root would show an older run of the case or none"
    not_archived=1
  fi
  rm -f "$before"
}
if [ $# -eq 0 ] || [ "$1" = all ]; then set -- $YARDSTICK_CASES; fi
say "PLM yardstick ($*) start commit=$(git rev-parse --short HEAD) host=$(hostname) kernel=$(stat -c %y python/photonic_router/_rust.abi3.so | cut -c1-19)"
for b in "$@"; do
  case " $YARDSTICK_CASES " in
    *" $b "*) one "$b" ;;
    *) say "unknown case $b (not in the yardstick); skipped" ;;
  esac
done
say "PLM yardstick ($*) done"
exit $not_archived
