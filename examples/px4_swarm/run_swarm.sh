#!/bin/bash
# Fly N PX4 SIH SITL vehicles at once over a scenario made by make_swarm.py.
#
# Usage: run_swarm.sh SCENARIO_DIR N [lean RATE_BYTES_PER_S]
#   lean: switch every PX4 instance's GCS MAVLink link to mode low_bandwidth at RATE bytes/s.
# Environment:
#   PX4_DIR    PX4-Autopilot checkout (required)
#   PX4_BUILD  build directory name under build/ (default px4_sitl_sih)
#   WFBSIM     wfbsim command (default ~/wfbsim-venv/bin/wfbsim)
#   GCS_PY     Python with pymavlink for gcs_test.py (default python3)
# Output: SCENARIO_DIR/run/ (wfbsim), SCENARIO_DIR/gcs_<i>.log, a summary on stdout.
set -u

SC=$(cd "$1" && pwd); N=$2; MODE=${3:-default}; RATE=${4:-0}
PX4_BUILD=${PX4_BUILD:-px4_sitl_sih}
WFBSIM=${WFBSIM:-$HOME/wfbsim-venv/bin/wfbsim}
GCS_PY=${GCS_PY:-python3}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
GCS_TEST=$HERE/../px4_sih/gcs_test.py
B=$PX4_DIR/build/$PX4_BUILD
PX4_GCS_PORT_BASE=18570
GCS_PORT_BASE=15000
SIM_SECONDS=$((150 + 2 * N))

export PX4_HOME_LAT=36.530440 PX4_HOME_LON=-83.216383 PX4_HOME_ALT=400

rm -rf "$SC/run" "$SC"/gcs_*.log
"$WFBSIM" run "$SC/scenario.yaml" --run-dir "$SC/run" --duration $SIM_SECONDS > "$SC/wfbsim.log" 2>&1 &
SIM=$!
sleep 10

"$PX4_DIR/Tools/simulation/sitl_multiple_run.sh" "$N" sihsim_quadx "$PX4_BUILD" > "$SC/px4_launch.log" 2>&1
sleep $((20 + N))

if [ "$MODE" = lean ]; then
    for ((i = 0; i < N; i++)); do
        "$B/bin/px4-mavlink" --instance $i stop -u $((PX4_GCS_PORT_BASE + i)) > /dev/null 2>&1
        "$B/bin/px4-mavlink" --instance $i start -u $((PX4_GCS_PORT_BASE + i)) -r "$RATE" -m low_bandwidth > /dev/null 2>&1
    done
    echo "GCS links switched to low_bandwidth at $RATE B/s"
fi

for ((i = 1; i <= N; i++)); do
    "$GCS_PY" "$GCS_TEST" --port $((GCS_PORT_BASE + i)) --sysid $i --seconds 15 --fly > "$SC/gcs_$i.log" 2>&1 &
done
sleep 45
top -bn1 | sed -n 3p > "$SC/cpu.txt"
wait $(jobs -p | grep -v "^$SIM$") 2>/dev/null

for ((i = 1; i <= N; i++)); do
    echo "uav$i: $(grep -E '^===|no heartbeat' "$SC/gcs_$i.log" | tail -1)"
done
echo "host: $(cat "$SC/cpu.txt")"

for ((i = 0; i < N; i++)); do "$B/bin/px4-shutdown" --instance $i > /dev/null 2>&1; done
kill -INT $SIM 2>/dev/null; wait $SIM
grep -E "wfbsim.stats: total" "$SC/wfbsim.log" | tail -$((N + 3)) | cut -c42-
