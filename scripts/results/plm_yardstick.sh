#!/bin/bash
# The yardstick for path-length matching (design note 0010, section 4;
# decision 0017): nine cases that do not have to route. Seven circuits
# after ELITE's cases (benchmarks/elite.py), cascade_16_folded_compact at
# a column pitch of 700 um, and heater_s_mod with its nets in the order of
# its netlist. Each is routed once under its own `[flags]`
# (benchmarks/<case>.toml; `routing_flow.py <case>` applies them) and
# archived under RESULTS_ROOT (default results_plm_yardstick/) with the
# config label `plm`. A case whose run does not end `ok=yes` is routed a
# second time with `--path-length-matching false`, config label `routed`:
# the state of a case is read from the verdicts of the two runs and from
# nothing else (scripts/results/plm_yardstick_table.py), so it does not
# depend on how a failed matching ends. The runs are made through
# scripts/results/run_counting_combs.py, which is routing_flow.py with one
# more line in the log: the combs the run drew, for the U-turns and the
# box area of scripts/results/plm_yardstick_report.py.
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
archive() { # <config> <case> [routing_flow args...]
  local out
  out=$(timeout -s TERM -k 30 "$timeout_s" scripts/results/run_and_archive.sh "$@" 2>&1 | tail -2 | tr '\n' ' ')
  say "$1 $2 | $out"
}
one() { # <case>
  [ -f "$RESULTS_ROOT/STOP" ] && { say "STOP: skipped $1"; return; }
  archive plm "$1"
  local latest
  latest=$(ls -d "$RESULTS_ROOT/$1/plm"/*/ 2>/dev/null | tail -1)
  if ! grep -q '^SUMMARY .* ok=yes ' "${latest}run.log" 2>/dev/null; then
    archive routed "$1" --path-length-matching false
  fi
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
