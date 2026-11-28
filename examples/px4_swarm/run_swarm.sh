#!/bin/bash
# Fly N PX4 SIH SITL vehicles at once over a scenario made by make_swarm.py.
#
# Usage: run_swarm.sh SCENARIO_DIR N [--px4 K] [--lean RATE] [--snapshot S | --alt M [--wander RADIUS_M SECONDS]]
#   --px4 K       the first K vehicles are PX4 SIH instances (default: all N), the rest kinematic
#                 MAVLink vehicles from kinematic_vehicles.py in one process (lean telemetry)
#   --lean RATE   restart every PX4 GCS MAVLink link in mode low_bandwidth at RATE bytes/s
#   Every PX4 instance is trimmed after boot: no logger, no offboard/payload/gimbal links, no
#   actuator stream to the SIH display; only its position (10 Hz) for wfbsim stays local. DDS stays:
#   in PX4 1.18, stopping uxrce_dds_client and then restarting a MAVLink link crashes PX4 (reproducible).
#   --snapshot S  no flight: each GCS measures the link for S seconds and probes arm/disarm round trips
#                 (for scenarios made with make_swarm.py --snapshot-alt-m)
#   --alt M       flight altitude above launch (default 50)
#   --wander R S  each vehicle flies to random points within R m of the centre for S seconds;
#                 default: each flies to its station point, holds 30 s (deterministic)
#   Every vehicle launches from its launch point, flies its plan, returns to launch and lands.
# Environment:
#   PX4_DIR    PX4-Autopilot checkout (required)
#   PX4_BUILD  build directory name under build/ (default px4_sitl_sih)
#   WFBSIM     wfbsim command (default ~/wfbsim-venv/bin/wfbsim)
#   GCS_PY     Python with pymavlink for gcs_test.py (default python3)
# Output: SCENARIO_DIR/run/ (wfbsim), SCENARIO_DIR/gcs_<i>.log, a summary on stdout.
set -u

SC=$(cd "$1" && pwd); N=$2; shift 2
LEAN_RATE=""; ALT=50; WANDER_R=""; WANDER_S=""; N_PX4=""; SNAPSHOT_S=""
while [ $# -gt 0 ]; do
    case "$1" in
        --px4) N_PX4=$2; shift 2 ;;
        --lean) LEAN_RATE=$2; shift 2 ;;
        --snapshot) SNAPSHOT_S=$2; shift 2 ;;
        --alt) ALT=$2; shift 2 ;;
        --wander) WANDER_R=$2; WANDER_S=$3; shift 3 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done
PX4_BUILD=${PX4_BUILD:-px4_sitl_sih}
WFBSIM=${WFBSIM:-$HOME/wfbsim-venv/bin/wfbsim}
GCS_PY=${GCS_PY:-python3}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
GCS_TEST=$HERE/../px4_sih/gcs_test.py
B=$PX4_DIR/build/$PX4_BUILD
N_PX4=${N_PX4:-$N}
KINEMATIC=$HERE/kinematic_vehicles.py
PX4_GCS_PORT_BASE=18570
GROUND_ALT_M=400
HOLD_S=30
SIM_MAX_S=3600            # wfbsim is stopped as soon as every GCS has finished

read -r _ CENTRE_LAT CENTRE_LON < <(grep '^# centre' "$SC/vehicles.tsv")
mapfile -t VEHICLES < <(grep -v '^#' "$SC/vehicles.tsv")

stop_link()      # instance port: stop one MAVLink link, wait (max 5 s) for PX4's "exiting channel" log line
{
    local log="$B/instance_$1/out.log" before
    before=$(grep -c "exiting channel" "$log")
    "$B/bin/px4-mavlink" --instance "$1" stop -u "$2" > /dev/null 2>&1
    for _ in $(seq 50); do [ "$(grep -c "exiting channel" "$log")" -gt "$before" ] && return 0; sleep 0.1; done
    echo "MAVLink link $2 of PX4 instance $1 did not stop" >&2
}

SIM=""; KIN=""
cleanup()       # also runs when the script is stopped: nothing may outlive it
{
    for ((i = 0; i < N_PX4; i++)); do timeout 5 "$B/bin/px4-shutdown" --instance $i > /dev/null 2>&1; done
    [ -z "$KIN" ] || kill $KIN 2>/dev/null      # SIGTERM: background jobs here ignore SIGINT
    if [ -n "$SIM" ]; then kill -INT $SIM 2>/dev/null; wait $SIM; fi
}
trap cleanup EXIT
trap 'exit 1' INT TERM HUP

rm -rf "$SC/run" "$SC"/gcs_*.log
"$WFBSIM" run "$SC/scenario.yaml" --run-dir "$SC/run" --duration $SIM_MAX_S > "$SC/wfbsim.log" 2>&1 &
SIM=$!
sleep 10

# One PX4 SIH instance per vehicle, each with its own home (launch point); same steps as
# PX4's Tools/simulation/sitl_multiple_run.sh, which cannot give instances different homes.
for ((i = 0; i < N_PX4; i++)); do
    IFS=$'\t' read -r sysid port lat lon slat slon <<< "${VEHICLES[$i]}"
    mkdir -p "$B/instance_$i"
    (cd "$B/instance_$i" && PX4_SIM_MODEL=sihsim_quadx PX4_HOME_LAT=$lat PX4_HOME_LON=$lon PX4_HOME_ALT=$GROUND_ALT_M \
        "$B/bin/px4" -i $i -d "$B/etc" > out.log 2> err.log &)
done
if [ "$N_PX4" -lt "$N" ]; then
    "$GCS_PY" "$KINEMATIC" "$SC/vehicles.tsv" --first-instance "$N_PX4" --count $((N - N_PX4)) > "$SC/kinematic.log" 2>&1 &
    KIN=$!
fi
sleep $((20 + N_PX4))

for ((i = 0; i < N_PX4; i++)); do
    "$B/bin/px4-logger" --instance $i stop > /dev/null 2>&1
    for port in $((14580 + i)) $((14280 + i)) $((13030 + i)); do      # offboard, payload, gimbal links
        stop_link $i $port
    done
    "$B/bin/px4-mavlink" --instance $i stream -u $((19450 + i)) -s HIL_ACTUATOR_CONTROLS -r 0 > /dev/null 2>&1
    "$B/bin/px4-mavlink" --instance $i stream -u $((19450 + i)) -s HIL_STATE_QUATERNION -r 10 > /dev/null 2>&1
done

if [ -n "$LEAN_RATE" ]; then
    for ((i = 0; i < N_PX4; i++)); do
        stop_link $i $((PX4_GCS_PORT_BASE + i))
        "$B/bin/px4-mavlink" --instance $i start -u $((PX4_GCS_PORT_BASE + i)) -r "$LEAN_RATE" -m low_bandwidth > /dev/null 2>&1
    done
    echo "GCS links switched to low_bandwidth at $LEAN_RATE B/s"
fi

GCS_PIDS=()
for ((i = 0; i < N; i++)); do
    IFS=$'\t' read -r sysid port lat lon slat slon <<< "${VEHICLES[$i]}"
    if [ -n "$SNAPSHOT_S" ]; then
        PLAN=(--seconds "$SNAPSHOT_S" --probe)
    elif [ -n "$WANDER_R" ]; then
        PLAN=(--seconds 10 --fly --alt-m "$ALT" --wander-radius-m "$WANDER_R" --wander-centre "$CENTRE_LAT,$CENTRE_LON" --wander-seconds "$WANDER_S")
    else
        PLAN=(--seconds 10 --fly --alt-m "$ALT" --goto "$slat,$slon" --hold-s $HOLD_S)
    fi
    "$GCS_PY" "$GCS_TEST" --port "$port" --sysid "$sysid" "${PLAN[@]}" > "$SC/gcs_$sysid.log" 2>&1 &
    GCS_PIDS+=($!)
done
sleep $(( ${SNAPSHOT_S:-90} < 90 ? ${SNAPSHOT_S:-90} / 2 + 5 : 90 ))
top -bn1 | sed -n 3p > "$SC/cpu.txt"
wait "${GCS_PIDS[@]}"

for ((i = 1; i <= N; i++)); do
    echo "uav$i: $(grep -E '^===|no heartbeat|no position' "$SC/gcs_$i.log" | tail -1)"
done
echo "host: $(cat "$SC/cpu.txt")"

cleanup
trap - EXIT
grep -E "wfbsim.stats: total" "$SC/wfbsim.log" | tail -$((N + 8)) | cut -c42-
