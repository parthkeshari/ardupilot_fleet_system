#!/usr/bin/env bash
# Measure Gazebo's real-time factor for a 20-drone headless run.
# usage: bench_gazebo.sh <label> [ablations] [count]
# Writes one line:  label  rtf_ground  rtf_hover
set -u
label=$1; ablate=${2:-}; count=${3:-20}
here=$(cd "$(dirname "$0")/.." && pwd)
tmp=${CLAUDE_JOB_DIR:-/tmp}/tmp; mkdir -p "$tmp"
log=$tmp/bench_$label.log
export GZ_VERSION=harmonic
rtf() {  # sim/real delta over $1 seconds
  local a b
  a=$(timeout 8 gz topic -e -t /world/iris_runway/stats -n 1 2>/dev/null)
  sleep "$1"
  b=$(timeout 8 gz topic -e -t /world/iris_runway/stats -n 1 2>/dev/null)
  python3 - "$a" "$b" <<'PY'
import re,sys
def t(s,k):
    m=re.search(k+r' \{\s*sec: (\d+)\s*(?:nsec: (\d+))?',s)
    return int(m.group(1))+int(m.group(2) or 0)*1e-9 if m else None
a,b=sys.argv[1],sys.argv[2]
try:
    ds=t(b,'sim_time')-t(a,'sim_time'); dr=t(b,'real_time')-t(a,'real_time')
    print('%.2f'%(ds/dr) if dr>0 else 'n/a')
except Exception: print('n/a')
PY
}
pkill -9 -x arducopter 2>/dev/null
printf '%s\nauto\nwaypoint\ntype\n1\nforward\n5\n' "$count" | FLEET_ABLATE=$ablate PYTHONUNBUFFERED=1 timeout 330 \
  ~/ardupilot_sitl/venv/bin/python "$here/scripts/run_fleet_mission.py" \
  --gazebo --headless --step-size 0.004 --skip-ins-check --wipe > "$log" 2>&1 &
runpid=$!
SECONDS=0; until grep -a -q "Drone $count GPS home" "$log" || ! kill -0 $runpid 2>/dev/null || [ $SECONDS -gt 300 ]; do sleep 2; done
g=$(rtf 15)
sleep 25
h=$(rtf 15)
echo "$label ablate=[$ablate] ground=$g hover=$h" | tee -a "${CLAUDE_JOB_DIR:-/tmp}/tmp/bench_results.txt"
kill -INT $runpid 2>/dev/null; sleep 6
kill $(pgrep -f "gz sim -v4") 2>/dev/null; sleep 1; pkill -9 -x arducopter 2>/dev/null
grep -a -c "Crash\|thrust" "$log" | sed 's/^/  crash+thrust log lines: /'
