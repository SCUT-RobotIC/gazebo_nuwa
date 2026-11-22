#!/usr/bin/env bash
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HERE/env.sh"
/usr/bin/python3 "$HERE/check_control_idle.py"
exec ros2 launch "$NUWA_ROOT/robots/src/mini_car/launch/pure_pursuit.launch.py" "$@"
