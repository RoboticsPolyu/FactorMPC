#!/bin/bash
# Display only. No PX4, MAVROS or flight runner is launched.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
here=$(cd "$(dirname "$0")" && pwd)
if [ -z "$DISPLAY" ] && [ "$FACTOR_GZ_SERVER" != 1 ]; then
    export DISPLAY="$(systemctl --user show-environment | sed -n 's/^DISPLAY=//p')"
    export XAUTHORITY="$(systemctl --user show-environment | sed -n 's/^XAUTHORITY=//p')"
    if [ -z "$DISPLAY" ]; then echo 'Run from the VM desktop.' >&2; exit 1; fi
fi
export GZ_PARTITION="factor_view_$$" GZ_IP=127.0.0.1 QT_QPA_PLATFORM=xcb
exec python3 -u "$here/gazebo_view.py" "$@"
