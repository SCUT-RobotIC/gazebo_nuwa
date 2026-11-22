#!/usr/bin/env bash
# 启动本机已有 GLIM；不会启动真机 Livox 驱动。
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HERE/env.sh"
exec 7>"$NUWA_ROOT/.glim.${ROS_DOMAIN_ID:-default}.lock"
if ! flock -n 7; then
  echo '当前 ROS 域已有本项目 GLIM 启动进程。' >&2
  exit 1
fi
/usr/bin/python3 "$HERE/check_node_idle.py" glim_rosnode
glim_setup="${GLIM_WS:-$HOME/glim_ws/install/setup.bash}"
if [ -f "$glim_setup" ]; then source "$glim_setup"; fi
if [ -z "${GLIM_DEPS_LIB:-}" ]; then
  for candidate in "$HOME/rc_deps/install/lib" "$HOME/.local/lib"; do
    if [ -f "$candidate/libgtsam_points.so.1" ]; then
      export GLIM_DEPS_LIB="$candidate"
      break
    fi
  done
fi
ros2 pkg prefix glim_ros >/dev/null
exec ros2 launch "$NUWA_ROOT/glim/glim_sim.launch.py" "$@"
