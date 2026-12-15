#!/bin/bash
# LiDAR on ADEPT 128x128 (multiportmmi_128x128), 12 h cap per run, alone on
# the machine, one run after the other (run 2026-12-15):
#   1. the matched crossing price (comp_LiDAR_x200, label lidar_p300_12h),
#   2. LiDAR's default price 0 (comp_LiDAR, label lidar_p0_12h).
# The command and the threshold of the memory rule are those of
# lidar_12h_adept64.sh: below 2 GB MemAvailable the run is stopped and marked
# OOM. Three things differ from that script: the memory is read every 10 s
# (there every 60 s), the stop goes to the process group of this run (there
# to the largest picroute process), and each archive keeps its own trace
# (watchdog.trace, with the resident size of the LiDAR process) and its PID.
# LIDAR_ROOT is LiDAR's src/picroute, LIDAR_PYTHON the interpreter of its
# environment. `touch results/lidar_12h_adept128.STOP` skips the second run.
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$R" || exit 1
L="${LIDAR_ROOT:?set LIDAR_ROOT to the src/picroute folder of LiDAR}"
LP="${LIDAR_PYTHON:?set LIDAR_PYTHON to the python of the LiDAR environment}"
b=multiportmmi_128x128
log="$R/results/rerun_all.txt"; say() { echo "$(date -Is) $*" >> "$log"; }
one() { # <price_cfg: comp_LiDAR|comp_LiDAR_x200> <config label>
  local cfg="$1" label="$2"
  local out; out="$R/results/$b/$label/$(date +%Y%m%d-%H%M%S)"; mkdir -p "$out" "$L/result/LiDAR/$label"
  say "lidar 12 h run start: ADEPT 128 $label alone"
  local start; start=$(date +%s)
  cd "$L" || return 1
  setsid timeout -s TERM -k 30 43200 "$LP" main/picroute.py --benchmark=benchmarks/$b/$b.yml --config=config/$cfg.yml --run.output_layout_gds_path=result/LiDAR/$label/${b}_${cfg}.gds > "$out/run.log" 2>&1 < /dev/null &
  local tp=$!; echo $tp > "$out/PID"
  local peak=0 avail rss
  while kill -0 $tp 2>/dev/null; do
    avail=$(awk '/MemAvailable/ {printf "%d", $2/1024}' /proc/meminfo)
    rss=$(ps -o rss= --ppid $tp 2>/dev/null | sort -rn | head -1); rss=${rss:-0}
    [ "$rss" -gt "$peak" ] && peak=$rss
    echo "$(date -Is) avail_mb=$avail rss_kb=$rss" >> "$out/watchdog.trace"
    if [ "$avail" -lt 2048 ]; then
      echo "killed $(date -Is) avail_mb=$avail rss_kb=$rss" > "$out/OOM"
      say "OOM watchdog: stopping $b $label (pid $tp, avail ${avail} MB)"
      kill -TERM -- -$tp 2>/dev/null; sleep 5; kill -KILL -- -$tp 2>/dev/null
      break
    fi
    sleep 10
  done
  wait $tp; local rc=$?; local wall=$(( $(date +%s) - start ))
  local it; it=$(grep -o "DrGridRoute: Iteration: *[0-9]*" "$out/run.log" | tail -1 | grep -o "[0-9]*$")
  local agg; agg=$(grep -o -E "Net: n_[0-9]+, WL: [0-9.]+ um, Accumulated bend: [0-9.]+,Crossing: [0-9]+, insertion loss: [0-9.]+, DRV: [0-9]+" "$out/run.log" | awk -F'[:,]' '{n++; wl+=$4; x+=$8; if($12+0>0) drv++} END{printf "nets=%d WL_um=%.1f physical_crossings=%d DRV_nets=%d", n, wl, x/2, drv}')
  local oom=""; [ -f "$out/OOM" ] && oom=" oom=$(cat "$out/OOM")"
  echo "config=$label benchmark=$b rc=$rc wall=${wall}s cap=43200s iterations=$it $agg peak_rss_kb=$peak$oom" > "$out/run.txt"
  cp "$L/result/LiDAR/$label/${b}_${cfg}.gds" "$out/" 2>/dev/null
  say "$label $b | $(cat "$out/run.txt")"
  cd "$R" || return 1
}
one comp_LiDAR_x200 lidar_p300_12h
[ -f "$R/results/lidar_12h_adept128.STOP" ] || one comp_LiDAR lidar_p0_12h
say "lidar 12 h runs on ADEPT 128 done"
