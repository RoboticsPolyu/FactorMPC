#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
MAKEFLAGS="-j${JOBS:-2}" colcon build --packages-select factor_mpc_ctrl --cmake-args -DCMAKE_BUILD_TYPE=Release
