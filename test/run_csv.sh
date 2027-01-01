#!/bin/bash
# For the existing Jazzy Gazebo installation on the test VM only.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
case "${1:-}" in
    Tracking_circle|Tracking_eight_figure|Tracking_half_moon|Tracking_spiral_outward|Avoidance_eight_figure|Avoidance_half_moon|Avoidance_spiral_outward)
        csv="$here/../outdoor/with_history/$1.csv" ;;
    *.csv) csv=$1 ;;
    *) echo 'Choose a trajectory name or a .csv file path' >&2; exit 2 ;;
esac
SITL_CSV=$(realpath -e -- "$csv")
export SITL_CSV
export SITL_SCALE=${2:-1.0}
test -f "$SITL_CSV"
case "$SITL_SCALE" in 1|1.0) ;; *) echo "Use original 1.0 speed" >&2; exit 2 ;; esac
exec bash "$here/sitl.sh"
