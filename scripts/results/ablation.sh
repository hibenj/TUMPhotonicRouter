#!/bin/bash
# Ablation of the negotiation tactics: route the paper's cells with one tactic switched off per
# variant, each into its own root, so that ablation_table.py can show what
# every tactic contributes. The reference variant is the engine as shipped;
# `paper_ladder` is the paper's window ladder (experiments/window-ladder/).
# Every variant runs the same reproduce_paper.sh selection.
#
# Usage: scripts/results/ablation.sh <variant>|all [what]
#   variant  one of the names below, or `all` (sequential)
#   what     a reproduce_paper.sh selection (default `short`, the nine
#            smallest cells; `ladder` is the four Benes sizes in all three
#            configurations, `all` every row of ours, about 2.5 h per variant)
# Roots: results_ablation/<variant>/   Table: ablation_table.py results_ablation
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$R" || exit 1
what="${2:-short}"
declare -A SWITCH
SWITCH[reference]=""
SWITCH[no_braid]="--set router.negotiation.disable_braid_repair=true"
SWITCH[no_widening]="--set router.negotiation.disable_source_column_widening=true"
SWITCH[no_post_ripup_guidance]="--set router.negotiation.disable_post_ripup_guidance=true"
SWITCH[no_simple_probe]="--set router.negotiation.disable_simple_route_probe=true"
SWITCH[history_first]="--set router.negotiation.history_on_first_attempt=true"
SWITCH[no_long_straight]="--set router.search.long_straight_congestion_weight=0"
# guided only: a net without a planned crossing may cross like any other
SWITCH[no_crossing_free]="--set router.negotiation.crossing_free_unplanned=false"
SWITCH[paper_ladder]="--set search.routing_window_max_expansions=3 --set search.routing_window_fallback_full_grid=true"
ORDER="reference no_braid no_widening no_post_ripup_guidance no_simple_probe history_first no_long_straight no_crossing_free"
run_variant() {
  local v="$1"; [ -v 'SWITCH[$v]' ] || { echo "unknown variant: $v (one of: $ORDER)" >&2; return 2; }
  local root="$R/results_ablation/$v"; mkdir -p "$root"
  echo "$(date -Is) ablation $v ($what) flags='${SWITCH[$v]}'" | tee -a "$root/ablation.txt"
  EXTRA_ROUTING_FLAGS="${SWITCH[$v]}" RESULTS_ROOT="$root" scripts/results/reproduce_paper.sh "$what"
}
case "${1:-}" in
  all) for v in $ORDER; do run_variant "$v" || exit $?; done ;;
  "") echo "usage: ablation.sh <variant>|all [what]; variants: $ORDER" >&2; exit 2 ;;
  *) run_variant "$1" ;;
esac
