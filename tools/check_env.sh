#!/usr/bin/env bash
# 只读检查当前仓库的包解析位置和运行节点。
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HERE/env.sh"
PREFIX=$(ros2 pkg prefix mini_car_control 2>/dev/null)
case "$PREFIX" in
  "$NUWA_ROOT"/*) echo "✓ 使用当前仓库的 mini_car_control" ;;
  *) echo "✗ 包路径不是当前仓库：$PREFIX"; exit 1 ;;
esac

echo "--- 可执行 ---"
ros2 pkg executables mini_car_control 2>/dev/null | sort

echo "--- 节点 ---"
ros2 node list 2>/dev/null | grep -E "tower_check|odom_to_tf|robot_state_publisher" \
  || echo "（没有 tower_check / odom_to_tf）"

echo "--- 话题 ---"
ros2 topic list 2>/dev/null \
  | grep -E "scan_low|scan_high|tower_check|mini_car/odom" \
  || echo "（没有扫描/状态话题；仿真还没起？）"

echo "--- 启动后自查 ---"
echo "tower_check 第一行应包含：tower_check v3（双雷达）"
echo "还应打印：低雷达 ← /scan_low   高雷达 ← /scan_high"
echo "如果是旧包：没有这一行，且订阅 /scan（新 launch 不发布 /scan）"
