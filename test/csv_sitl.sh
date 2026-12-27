#!/bin/bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export SITL_CSV=$(realpath "$1")
export SITL_SCALE=${2:-1}
test -f "$SITL_CSV"
case "$SITL_SCALE" in 1|1.0) ;; *) echo "Use original 1.0 speed"; exit 2 ;; esac
export PREVIOUS_TAKEOFF_ALT=$(python3 - <<'PY'
from pathlib import Path
import struct
s=(Path.home()/'ipn_sitl/run/parameters.bson').read_bytes()
i=s.index(b'MIS_TAKEOFF_ALT\0')
assert s[i-1]==1
print(struct.unpack_from('<d',s,i+16)[0])
PY
)
test -n "$PREVIOUS_TAKEOFF_ALT"
bash "$here/sitl.sh"
