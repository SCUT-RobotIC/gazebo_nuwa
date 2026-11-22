#!/usr/bin/env bash
# 默认 Gazebo 真值坐标；使用 GLIM 时传 map。
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HERE/env.sh"
frame="${1:-nuwa_field}"
if [ "$frame" != nuwa_field ] && [ "$frame" != map ]; then
  echo '用法：run_tracking_rviz.sh [nuwa_field|map] [场地SDF路径]' >&2
  exit 2
fi
world="${2:-$NUWA_ROOT/field/worlds/nuwa_field.sdf}"
field_pid=""
rviz_pid=""
cleanup() {
  if [ -n "$rviz_pid" ]; then kill -INT "$rviz_pid" 2>/dev/null || true; fi
  if [ -n "$field_pid" ]; then kill -INT "$field_pid" 2>/dev/null || true; fi
  if [ -n "$field_pid" ]; then wait "$field_pid" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
/usr/bin/python3 -m mini_car_control.field_view --ros-args \
  -p use_sim_time:=true -p "frame:=$frame" -p "world_file:=$world" \
  -p "pose_topic:=${NUWA_POSE_TOPIC:-/pure_pursuit/pose}" &
field_pid=$!
rviz2 -d "${NUWA_RVIZ_CONFIG:-$NUWA_ROOT/robots/src/mini_car/rviz/pure_pursuit.rviz}" -f "$frame" \
  --ros-args -p use_sim_time:=true &
rviz_pid=$!
wait "$rviz_pid"
