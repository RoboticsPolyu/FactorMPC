#!/bin/bash
set -eo pipefail
# Values must come from the airframe configuration, not simulation settings.
: "${HOVER_FRACTION:?Set calibrated HOVER_FRACTION}"
: "${MAX_FRACTION:?Set calibrated MAX_FRACTION}"
case "${1:-raw}" in
    raw) tau=0.0 ;;
    filtered) tau=0.25 ;;
    *) echo 'Usage: bash outdoor/controller.sh raw|filtered'; exit 2 ;;
esac
cfg="$(ros2 pkg prefix --share factor_mpc_ctrl)/config/factor_mpc.yaml"
exec ros2 run factor_mpc_ctrl controller --ros-args --params-file "$cfg" \
    -r /vicon/odom:=/mavros/local_position/odom \
    -r /takeoff_land:=/field_unused/takeoff_land -r /mavros/cmd/arming:=/field_unused/arming \
    -r /mavros/cmd/command:=/field_unused/command \
    -p control.body_frame_velocity:=true -p control.velocity_correction_tau_s:="$tau" \
    -p takeoff_land.enabled:=false -p takeoff_land.auto_arm:=false -p rc.required:=true \
    -p thrust.hover_fraction:="$HOVER_FRACTION" -p thrust.max_fraction:="$MAX_FRACTION"
