#!/usr/bin/env bash
# 默认只看场馆，不依赖 ROS；--robot 才启动现有小车系统。
set -e
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
roof=""
props=""
robot=false
server=false
extra=()
while [ "$#" -gt 0 ]; do
  case "$1" in
    --roof) roof="_roof" ;;
    --props) props="_props" ;;
    --robot) robot=true ;;
    --server) server=true ;;
    --help|-h)
      echo '用法：bash tools/launch_stadium.sh [--roof] [--props] [--server | --robot] [ROS launch 参数...]'
      echo '默认：开顶体育馆；--roof 封顶；--props 比赛用品；--server 无界面；--robot 加小车'
      exit 0 ;;
    *) extra+=("$1") ;;
  esac
  shift
done
if $robot && $server; then
  echo '--robot 与 --server 不能同时使用' >&2
  exit 2
fi
export NUWA_PROJECT_ROOT="$ROOT"
source "$ROOT/tools/sim_guard.sh"
/usr/bin/python3 "$ROOT/field/build_stadium.py"
WORLD="$ROOT/field/worlds/nuwa_stadium${props}${roof}.sdf"
unset QT_XCB_GL_INTEGRATION
if $robot; then
  source /opt/ros/humble/setup.bash
  # 支持本机源码版 Harmonic 桥；其他安装方式可通过 GZ_WS 指定。
  bridge_setup="${GZ_WS:-$HOME/gazebo/ros_gz_ws/install/setup.bash}"
  if [ -f "$bridge_setup" ]; then source "$bridge_setup"; fi
  if [ ! -f "$ROOT/robots/install/setup.bash" ]; then
    echo "尚未构建小车工作空间：$ROOT/robots/install/setup.bash" >&2
    echo '先用不带 --robot 的命令学习场馆；构建方法见 docs/体育馆入门.md。' >&2
    exit 1
  fi
  source "$ROOT/robots/install/setup.bash"
  exec ros2 launch "$ROOT/robots/src/mini_car/launch/mini_car.launch.py" "world:=$WORLD" "${extra[@]}"
else
  if [ "${#extra[@]}" -ne 0 ]; then
    echo '额外的 ROS launch 参数仅能与 --robot 一起使用' >&2
    exit 2
  fi
  if $server; then
    exec gz sim -s -r "$WORLD"
  else
    exec gz sim -r "$WORLD"
  fi
fi
