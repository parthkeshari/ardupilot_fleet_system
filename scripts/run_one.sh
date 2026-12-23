#!/usr/bin/env bash
# usage: run_one.sh <label> <count> [extra cli flags...]   -> prints a result summary
label=$1; count=$2; shift 2
tmp=${CLAUDE_JOB_DIR:-/tmp}/tmp; mkdir -p "$tmp"; log=$tmp/run_$label.log
here=$(cd "$(dirname "$0")/.." && pwd)
pkill -9 -x arducopter 2>/dev/null
printf '%s\nauto\nwaypoint\ntype\n1\nforward\n5\n' "$count" | PYTHONUNBUFFERED=1 timeout 600 ~/ardupilot_sitl/venv/bin/python \
  "$here/scripts/run_fleet_mission.py" --headless --step-size 0.004 \
  --skip-ins-check --wipe "$@" > "$log" 2>&1
kill $(pgrep -f "gz sim -v4") 2>/dev/null; sleep 1; pkill -9 -x arducopter 2>/dev/null
# Cooldown: wait until nothing of ours is left, then let the machine settle.
for _ in $(seq 1 20); do pgrep -f "gz sim|arducopter" >/dev/null || break; sleep 1; done
sleep 20
t=$(tr -d '\033' < "$log")
if grep -a -q "Mission complete" <<<"$t"; then r=COMPLETE; else r=FAILED; fi
crash=$(grep -a -c "Crash: Disarming" <<<"$t")
echo "$label count=$count $r crashes=$crash $(grep -a -o 'Not there: .*' <<<"$t" | cut -c1-150)" | tee -a "$tmp/run_results.txt"
