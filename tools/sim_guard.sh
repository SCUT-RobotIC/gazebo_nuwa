# 由启动脚本 source：锁保持到主仿真启动进程退出。
NUWA_GUARD_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
exec 9>"$NUWA_GUARD_ROOT/.simulation.lock"
if ! flock -n 9; then
  echo '本项目已有仿真正在启动或运行，请先关闭旧仿真。' >&2
  return 1
fi
/usr/bin/python3 "$NUWA_GUARD_ROOT/tools/check_sim_idle.py"
