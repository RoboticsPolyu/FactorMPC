#!/bin/bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
source "$HOME/factormpc_cpp_ws/install/setup.bash"
cd "$HOME/ipn_offboard"
source env.sh
export ROS_DOMAIN_ID=181 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONPATH="$PWD:$PYTHONPATH"
if pgrep -x px4 || ss -uln | grep -E ':(14540|14580|18570) '; then exit 1; fi
export IPN_OUTPUT=$(mktemp -d "$HOME/factormpc_cpp_ws/log/sitl-XXXXXXXX")
echo "$IPN_OUTPUT"
cleanup() {
    if [ -n "${pred:-}" ]; then kill -TERM "$pred" 2>/dev/null || true; fi
    if [ -n "${sim:-}" ]; then
        kill -INT -- "-$sim" 2>/dev/null || true
        sleep 3
        kill -TERM -- "-$sim" 2>/dev/null || true
    fi
    if [ -n "${viewer:-}" ]; then
        kill -TERM "$viewer" 2>/dev/null || true
        wait "$viewer" 2>/dev/null || true
    fi
    if [ -s "$IPN_OUTPUT/csv_track.csv" ]; then
        python3 "$here/reference_error.py" "$IPN_OUTPUT" > "$IPN_OUTPUT/reference_error.csv" &&
          cat "$IPN_OUTPUT/reference_error.csv" || echo 'Reference interval unavailable'
        if [ -s "$IPN_OUTPUT/mpc.csv" ] && grep -q ',complete,' "$IPN_OUTPUT/reference_error.csv" && grep -q '"preview_s": 0.0$' "$IPN_OUTPUT/profile.json"; then
            python3 "$here/window_error.py" "$IPN_OUTPUT" || echo 'Window alignment unavailable'
        fi
    fi
}
trap cleanup EXIT
if [ "${SITL_GAZEBO:-0}" = 1 ]; then
    name=$(basename "$SITL_CSV" .csv)
    echo "Starting Gazebo: $name"
    FACTOR_GZ_RUN="$IPN_OUTPUT" FACTOR_GZ_READY="$IPN_OUTPUT/gazebo.ready" LP_NUM_THREADS=2 \
        nice -n 10 bash "$here/gazebo.sh" live "$name" >"$IPN_OUTPUT/gazebo.log" 2>&1 &
    viewer=$!
    for i in {1..350}; do
        if [ -f "$IPN_OUTPUT/gazebo.ready" ]; then break; fi
        kill -0 "$viewer" 2>/dev/null || break
        sleep .1
    done
    if ! test -f "$IPN_OUTPUT/gazebo.ready" || ! kill -0 "$viewer" 2>/dev/null; then
        tail -20 "$IPN_OUTPUT/gazebo.log"
        echo "Gazebo unavailable, simulation not started" >&2
        exit 1
    fi
    echo "Gazebo ready. Starting PX4 SIH."
fi
setsid bash sitl/start.sh &
sim=$!
export IPN_SIM_PID=$sim
sleep 8
fifo="$HOME/ipn_sitl/run/console-$IPN_SIM_PID"
test -p "$fifo"
kill -0 "$IPN_SIM_PID"
for msg in LOCAL_POSITION_NED ATTITUDE_QUATERNION HIGHRES_IMU; do
    echo "mavlink stream -u 14580 -s $msg -r 100" >"$fifo"
done
echo "mavlink stream -u 14580 -s HEARTBEAT -r 10" >"$fifo"
echo "mavlink stream -u 14580 -s EXTENDED_SYS_STATE -r 5" >"$fifo"
python3 -u state_predictor.py >"$IPN_OUTPUT/predict.log" 2>&1 &
pred=$!
python3 -u "$here/sitl_flight.py" 2>&1 | tee "$IPN_OUTPUT/flight.log"
