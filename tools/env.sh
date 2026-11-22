#!/bin/bash
# 每个终端按仓库实际位置 source tools/env.sh
# 作用：在 .bashrc 的旧 gazebo_nuwa 之后，把环境覆盖成新工作空间。
# 直接 bash env.sh 只会影响子进程；要影响当前终端必须 source。

NUWA_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export NUWA_PROJECT_ROOT="$NUWA_ROOT"
source /opt/ros/humble/setup.bash
unset QT_XCB_GL_INTEGRATION

NUWA_GZ_SETUP="${GZ_WS:-$HOME/gazebo/ros_gz_ws/install/setup.bash}"
if [ -f "$NUWA_GZ_SETUP" ]; then
  source "$NUWA_GZ_SETUP"
fi

NEW="$NUWA_ROOT/robots/install/setup.bash"
if [ ! -f "$NEW" ]; then
  echo "✗ 找不到 $NEW"
  echo "  先在 $NUWA_ROOT/robots 下 colcon build --packages-select mini_car_control --symlink-install"
  return 1 2>/dev/null || exit 1
fi
source "$NEW"

PREFIX=$(ros2 pkg prefix mini_car_control 2>/dev/null)
echo "mini_car_control -> ${PREFIX:-（解析失败）}"
case "$PREFIX" in
  "$NUWA_ROOT"/*|*work/nuwa_sim*) ;;
  *) echo "⚠ 仍是旧工作空间：确认 source 顺序（新 install 必须在 gazebo_nuwa 之后）" ;;
esac
