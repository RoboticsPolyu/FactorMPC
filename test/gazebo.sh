#!/bin/bash
# Private process group started by sitl.sh.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$PWD
build=${PX4_BUILD:-$HOME/ipn_sitl/px4/build/factor_gz}
if [[ ! -x "$build/bin/px4-gz_bridge" ]]; then
    echo "Build PX4 with Gazebo support first (see README.md)" >&2
    exit 1
fi
cd "${IPN_OUTPUT:?Run through sitl.sh}"
source "$build/rootfs/gz_env.sh"
# The S500 has no optical flow or streaming camera plugins.
sed -E '/lib(OpticalFlowSystem|GstCameraSystem)\.so/d' "$PX4_GZ_SERVER_CONFIG" > server.config
export GZ_SIM_SERVER_CONFIG_PATH=$PWD/server.config
mkdir s500
python3 "$here/s500.py" "$PX4_GZ_MODELS" s500/model.sdf
export PX4_GZ_MODELS=$PWD PX4_SIM_MODEL=gz_s500 PX4_SIMULATOR=gz
export GZ_IP=127.0.0.1 GZ_PARTITION=factor_s500_$$
unset PX4_GZ_STANDALONE PX4_GZ_MODEL_NAME PX4_SYS_AUTOSTART
if [[ -z "$DISPLAY" && -z "$WAYLAND_DISPLAY" ]]; then export HEADLESS=1; fi
# OGRE 2 stalls during EGL device initialization on Parallels.
if [[ -z "$HEADLESS" ]]; then
    export PX4_GZ_SIM_RENDER_ENGINE=${PX4_GZ_SIM_RENDER_ENGINE:-ogre}
    export LP_NUM_THREADS=${LP_NUM_THREADS:-2}
    if [[ -n "$DISPLAY" ]]; then export QT_QPA_PLATFORM=xcb; fi
    export PX4_GZ_FOLLOW=1
    python3 "$here/gazebo_world.py" "$PX4_GZ_WORLDS/default.sdf" default.sdf
    export PX4_GZ_WORLDS=$PWD
fi
cp -r "$build/etc" .
cp "$here/4900_gz_s500" etc/init.d-posix/airframes/
# The external sitl.guard checks this FIFO and the launcher's PID.
run=$HOME/ipn_sitl/run
mkdir -p "$run"
mkfifo -m 600 "$run/console-$$"
echo console-$$ > "$run/active_console"
exec 3<>"$run/console-$$"
"$build/bin/px4" -w "$PWD" <&3 >px4.log 2>&1 &
fc=$!
launch=/opt/ros/jazzy/share/mavros/launch
"$HOME/ipn_sitl/env/bin/python" "$root/sitl/sticks.py" >sticks.log 2>&1 &
ros2 run mavros mavros_node --ros-args --params-file "$launch/px4_pluginlists.yaml" \
    --params-file "$launch/px4_config.yaml" -p fcu_url:=udp://127.0.0.1:14540@127.0.0.1:14580 \
    -p gcs_url:="''" >mavros.log 2>&1 &
wait -n "$fc" "$!"
