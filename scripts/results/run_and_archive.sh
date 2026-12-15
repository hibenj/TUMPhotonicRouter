#!/bin/bash
# run_and_archive.sh <config> <benchmark> [routing_flow args...]
#
# Owner rule 2026-09-16: every benchmark run that may feed the paper is stored
# separately per configuration, so waveguide lengths, crossing counts and every
# other metric can be re-read later without rerunning. <config> is a short
# label chosen by the caller (e.g. discover, guided, tiles,
# discover_span). The run gets a private working directory (symlinks to the
# repository, own build/), so parallel runs never share outputs; afterwards the
# archive directory results/<benchmark>/<config>/<timestamp>/ receives the
# routed GDS, both verification JSONs, the run log, a status line and the
# metrics summary from scripts/results/summarize_run.py. A run whose
# path-length matching fails writes no GDS; its report of the matching
# (<benchmark>_failed_matching.json, the file its message names) is archived
# in its place, beside the run log that holds the message.
# ROUTING_ENTRY (default routing_flow.py): the file that is run, as a path
# from the repository root; scripts/results/run_counting_combs.py is the
# same run with one more line in its log.
set -u
config="$1"; bench="$2"; shift 2
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# RESULTS_ROOT (default results/): archive root, so a reproduction run
# (scripts/results/reproduce_paper.sh) never shadows the paper's archives.
root="${RESULTS_ROOT:-$R/results}"
stamp="$(date +%Y%m%d-%H%M%S)"
out="$root/$bench/$config/$stamp"; mkdir -p "$out"
wd="$(mktemp -d "${TMPDIR:-/tmp}/run_${bench}_${config}_XXXX")"
mkdir -p "$wd/build"
for e in "$R"/* "$R"/.venv; do b="$(basename "$e")"; [ "$b" = build ] && continue; [ "$b" = results ] && continue; ln -s "$e" "$wd/$b"; done
echo "config=$config benchmark=$bench args=$* start=$(date -Is) commit=$(git -C "$R" rev-parse --short HEAD)" > "$out/run.txt"
start=$(date +%s)
# the peak memory of the run, where /usr/bin/time is there to measure it
measure=(); [ -x /usr/bin/time ] && measure=(/usr/bin/time -f "%M" -o "$out/peak_rss_kb")
(cd "$wd" && PYTHONUNBUFFERED=1 ${measure[@]+"${measure[@]}"} "$R/.venv/bin/python" "${ROUTING_ENTRY:-routing_flow.py}" "$bench" "$@" > "$out/run.log" 2>&1 < /dev/null)
rc=$?; wall=$(( $(date +%s) - start ))
peak="$(tail -1 "$out/peak_rss_kb" 2>/dev/null)"; rm -f "$out/peak_rss_kb"
echo "rc=$rc wall=${wall}s${peak:+ peak_rss_kb=$peak} end=$(date -Is)" >> "$out/run.txt"
cp "$wd"/build/verification/"$bench"_*_verification.json "$out/" 2>/dev/null
cp "$wd"/build/verification/"${bench,,}"_failed_matching.json "$out/" 2>/dev/null
cp "$wd"/build/routed_"$bench"*.gds "$out/" 2>/dev/null
"$R/.venv/bin/python" "$R/scripts/results/summarize_run.py" "$out" >> "$out/run.txt" 2>/dev/null
rm -rf "$wd"
cat "$out/run.txt"
