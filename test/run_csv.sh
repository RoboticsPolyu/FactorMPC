#!/bin/bash
# For the existing Jazzy SIH installation on the test VM only.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
case "${1:-}" in
    Tracking_eight_figure|Tracking_half_moon|Tracking_spiral_outward|Avoidance_eight_figure|Avoidance_half_moon|Avoidance_spiral_outward) ;;
    *) echo 'Choose one of the six names in outdoor/with_history (no .csv)'; exit 2 ;;
esac
case "${2:-1.0}" in
    1|1.0) ;;
    *) echo 'Only 1.0 (original timestamps) is supported'; exit 2 ;;
esac
exec bash "$here/csv_sitl.sh" "$here/../outdoor/with_history/$1.csv" "${2:-1.0}"
