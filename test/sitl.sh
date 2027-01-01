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
cp "$here/../config/factor_mpc.yaml" "$IPN_OUTPUT/factor_mpc.yaml"
# Build the approach once so Gazebo, the flight runner and reports share it.
case "${SITL_CSV:-}" in
    */with_history/Tracking_circle.csv) ;;
    */with_history/Tracking_*.csv|*/with_history/Avoidance_*.csv)
        python3 "$here/generate_transition.py" --source "$SITL_CSV" \
            --config "$IPN_OUTPUT/factor_mpc.yaml" \
            --output-dir "$IPN_OUTPUT/reference"
        export SITL_CSV="$IPN_OUTPUT/reference/$(basename "$SITL_CSV")"
        ;;
esac
cleanup() {
    if [ -n "${sim:-}" ]; then
        kill -INT -- "-$sim" 2>/dev/null || true
        sleep 3
        kill -TERM -- "-$sim" 2>/dev/null || true
    fi
    if [[ -n "$fifo" && -p "$fifo" ]]; then
        rm -f "$fifo"
        if grep -qx "console-$sim" "$HOME/ipn_sitl/run/active_console"; then
            rm -f "$HOME/ipn_sitl/run/active_console"
        fi
    fi
    if [ -s "$IPN_OUTPUT/csv_track.csv" ]; then
        python3 "$here/reference_error.py" "$IPN_OUTPUT" > "$IPN_OUTPUT/reference_error.csv" &&
          cat "$IPN_OUTPUT/reference_error.csv" || echo 'Reference interval unavailable'
        python3 "$here/plot_flight.py" "$IPN_OUTPUT" || echo "Flight plots unavailable"
        if [ -s "$IPN_OUTPUT/mpc.csv" ] && grep -q ',complete,' "$IPN_OUTPUT/reference_error.csv"; then
            python3 "$here/window_error.py" "$IPN_OUTPUT" || echo 'Window alignment unavailable'
        fi
    fi
}
trap cleanup EXIT
setsid bash "$here/gazebo.sh" &
sim=$!
export IPN_SIM_PID=$sim
fifo="$HOME/ipn_sitl/run/console-$sim"
for i in {1..300}; do
    if grep -q 'Startup script returned successfully' "$IPN_OUTPUT/px4.log" 2>/dev/null; then break; fi
    kill -0 "$sim" 2>/dev/null || break
    sleep .2
done
if ! kill -0 "$sim" 2>/dev/null || ! grep -q 'Startup script returned successfully' "$IPN_OUTPUT/px4.log"; then
    tail -30 "$IPN_OUTPUT/px4.log" >&2
    exit 1
fi
for msg in LOCAL_POSITION_NED ATTITUDE_QUATERNION HIGHRES_IMU; do
    echo "mavlink stream -u 14580 -s $msg -r 100" >"$fifo"
done
echo "mavlink stream -u 14580 -s HEARTBEAT -r 10" >"$fifo"
echo "mavlink stream -u 14580 -s EXTENDED_SYS_STATE -r 5" >"$fifo"
python3 -u "$here/sitl_flight.py" 2>&1 | tee "$IPN_OUTPUT/flight.log"
