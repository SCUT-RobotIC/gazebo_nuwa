#!/usr/bin/env bash
# 停止本项目的仿真、定位、跟踪器和 RViz。
# --dry-run 只列出目标，不停止进程。不需要 ROS 环境，不删除文件。
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
exec /usr/bin/python3 "$HERE/stop_project.py" "$@"
