#!/usr/bin/env python3
"""Stop project processes and children without matching unrelated ROS nodes."""
import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import signal
import time

ROOT = str(Path(__file__).resolve().parents[1])
SHELLS = {"bash", "sh", "zsh", "dash", "fish", "timeout"}
ROS_EXECUTABLES = {
    "python",
    "python3",
    "ros2",
    "ruby",
    "rviz2",
    "glim_rosnode",
    "parameter_bridge",
    "robot_state_publisher",
    "static_transform_publisher",
    "component_container",
    "component_container_isolated",
}


@dataclass
class Process:
    pid: int
    parent: int
    started: str
    args: list
    comm: str
    tagged: bool = False
    params: str = ""


def inspect_process(pid):
    path = Path("/proc") / str(pid)
    try:
        if path.stat().st_uid != os.getuid():
            return None
        stat = (path / "stat").read_text().rsplit(") ", 1)[1].split()
        if stat[0] == "Z":
            return None
        args = (path / "cmdline").read_bytes().decode(errors="replace").strip("\0").split("\0")
        if not args[0]:
            return None
        env = (path / "environ").read_bytes().split(b"\0")
        tagged = ("NUWA_PROJECT_ROOT=" + ROOT).encode() in env
        params = []
        for i, arg in enumerate(args[:-1]):
            if arg == "--params-file":
                candidate = Path(args[i + 1])
                if candidate.is_file() and candidate.stat().st_size < 2_000_000:
                    params.append(candidate.read_text(errors="replace"))
        return Process(
            int(pid),
            int(stat[1]),
            stat[19],
            args,
            (path / "comm").read_text().strip(),
            tagged,
            "\n".join(params),
        )
    except (OSError, ValueError, IndexError):
        return None


def snapshot():
    found = {}
    for path in Path("/proc").iterdir():
        if path.name.isdigit():
            process = inspect_process(path.name)
            if process is not None:
                found[process.pid] = process
    return found


def select_processes(processes, protected):
    selected = set()
    for pid, process in processes.items():
        if pid in protected or process.comm in SHELLS:
            continue
        command = " ".join(process.args)
        executable = Path(process.args[0]).name
        if executable not in ROS_EXECUTABLES and not process.args[0].startswith("gz sim"):
            continue
        if "_ros2_daemon" in command or "ros2cli.daemon" in command:
            continue
        own_path = ROOT + "/" in command
        own_params = ROOT + "/" in process.params or (
            "robot_description" in process.params and 'name="mini_car"' in process.params
        )
        if own_path or own_params or process.tagged:
            selected.add(pid)
    # 沿父子关系覆盖 Gazebo server/gui 和 定位、跟踪等节点。
    # 中间 shell 只用于追踪后代，不向任何 shell 发信号。
    descendants = set(selected)
    while True:
        expanded = descendants | {
            pid for pid, p in processes.items() if p.parent in descendants and pid not in protected
        }
        if expanded == descendants:
            break
        descendants = expanded
    return {
        pid: processes[pid]
        for pid in descendants
        if processes[pid].comm not in SHELLS and pid not in protected
    }


def alive(process):
    current = inspect_process(process.pid)
    return current is not None and current.started == process.started


def main():
    parser = argparse.ArgumentParser(
        description="停止本项目仿真/ROS 进程；保留其他项目与 ROS daemon"
    )
    parser.add_argument("--dry-run", action="store_true", help="仅列出，不发送信号")
    args = parser.parse_args()
    processes = snapshot()
    protected = set()
    parent = os.getpid()
    while parent in processes and parent not in protected:
        protected.add(parent)
        parent = processes[parent].parent
    selected = select_processes(processes, protected)
    if not selected:
        print("本项目没有需要停止的进程。")
        return 0
    print(
        ("将停止" if args.dry_run else "正在停止") + f"本项目 {len(selected)} 个进程：", flush=True
    )
    for pid, process in sorted(selected.items()):
        print(f"  {pid}: {' '.join(process.args)[:170]}", flush=True)
    if args.dry_run:
        return 0
    remaining = selected
    for sig, grace in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
        for process in remaining.values():
            if alive(process):
                try:
                    os.kill(process.pid, sig)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline:
            remaining = {pid: p for pid, p in remaining.items() if alive(p)}
            if not remaining:
                break
            time.sleep(0.2)
        if not remaining:
            break
    if remaining:
        print("仍有进程未退出：" + ", ".join(map(str, remaining)))
        return 1
    print("已停止本项目进程。场地、代码、日志和安装文件均保留；可以重新启动。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
