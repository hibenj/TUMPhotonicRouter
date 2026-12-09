#!/bin/bash
# Reproduce every row of ours in the paper results table, sequentially,
# on this branch's engine (frozen kernel 8ddde83 + the tile router
# long-straight exemption, which routing_flow.py enables whenever pre-placed
# crossing grids are on). Same benchmarks, arguments and caps as the archived
# runs (see the provenance table in docs/reproduction/PAPER.md).
#
# Archives land in RESULTS_ROOT (default results_paper/), never in results/,
# so the paper's archives stay untouched. Afterwards:
#   .venv/bin/python scripts/results/compare_results.py results_paper docs/routed_results.json
# compares crossings, GDS lengths and verifier errors cell by cell (times are
# reported, not compared). Stop between rows with: touch results_paper/STOP
# Usage: reproduce_paper.sh [all|benes|mesh|ladder|benes-large|mesh-base|c2-mesh|short]   (default all)
#   short = Benes 4x4 / 8x8 and ADEPT 8x8 in all three configurations (nine cells, about two minutes): the gate
#   ladder = Benes 4x4..32x32 x 3 configurations; benes-large = Benes 64/128 the tile router;
#   mesh-base = ADEPT 8x8..64x64 discover + the guided router; c2-mesh = ADEPT 8x8..128x128 the tile router
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$R" || exit 1
export RESULTS_ROOT="${RESULTS_ROOT:-$R/results_paper}"; mkdir -p "$RESULTS_ROOT"
# Every run: the diagnostics of the repair, which the summary reads.
# EXTRA_ROUTING_FLAGS: more flags for every run, e.g. the `--set` of an
# ablation variant (scripts/results/ablation.sh).
read -r -a EXTRA <<< "--set router.diagnostics.native_repair_diag=true ${EXTRA_ROUTING_FLAGS:-}"
what="${1:-all}"
log="$RESULTS_ROOT/reproduce.txt"; say() { echo "$(date -Is) $*" >> "$log"; }
ours() { # <config> <benchmark> <cap_s> <args...>
  [ -f "$RESULTS_ROOT/STOP" ] && { say "STOP: skipped $1 $2"; return; }
  local out; out=$(timeout -s TERM -k 30 "$3" scripts/results/run_and_archive.sh "$1" "$2" "${@:4}" "${EXTRA[@]}" 2>&1 | tail -2 | tr '\n' ' ')
  say "$1 $2 | $out"
}
say "paper reproduction ($what) start commit=$(git rev-parse --short HEAD) kernel=$(stat -c %y python/photonic_router/_rust.abi3.so | cut -c1-19)"
BENES_LADDER="benes_4x4_flat benes_8x8_flat benes_16x16_flat benes_32x32_flat"
MESH_LADDER="multiportmmi_8x8 multiportmmi_16x16 multiportmmi_32x32 multiportmmi_64x64"
case "$what" in
  short)
    for b in benes_4x4_flat benes_8x8_flat multiportmmi_8x8; do
      ours discover $b 900 --crossing-mode discover
      ours guided $b 900 --crossing-mode guided
      ours tiles $b 900 --preplaced-crossing-grids true --verbose-routes
    done
    ;;
  all|benes|ladder)
    for b in $BENES_LADDER; do ours discover $b 3600 --crossing-mode discover; done
    for b in $BENES_LADDER; do ours guided $b 3600 --crossing-mode guided; done
    for b in $BENES_LADDER; do ours tiles $b 3600 --preplaced-crossing-grids true --verbose-routes; done
    ;;&
  all|benes|benes-large)
    ours tiles benes_64x64_flat 3600 --preplaced-crossing-grids true --verbose-routes
    # benes_128x128_flat: routing loop 925 s, but the verifier alone took 4449 s (20480 routes)
    ours tiles benes_128x128_flat 10800 --preplaced-crossing-grids true --verbose-routes
    ;;&
  all|mesh|mesh-base)
    for b in $MESH_LADDER; do ours discover $b 3600 --crossing-mode discover; done
    for b in $MESH_LADDER; do ours guided $b 3600 --crossing-mode guided; done
    ;;&
  all|mesh|c2-mesh)
    for b in $MESH_LADDER multiportmmi_128x128; do ours tiles $b 3600 --preplaced-crossing-grids true --verbose-routes; done
    ;;
esac
say "paper reproduction ($what) done"
