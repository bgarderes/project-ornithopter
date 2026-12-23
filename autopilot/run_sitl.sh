#!/bin/sh
# Run every ArduPilot scenario, three at a time. Usage: sh autopilot/run_sitl.sh [names]
PY="$HOME/.venvs/ornithopter/Scripts/python"; mkdir -p results/sitl
printf '%s\n' ${@:-mission mission_w2 mission_w3 mission_w4 rc_fbwa rc_auto battery fence_radius fence_height override gps_loss release_lock mission_noas mission_noas_w4} | xargs -P 3 -I{} sh -c '"$0" autopilot/sitl.py {} > results/sitl/{}.log 2>&1' "$PY"
