#!/usr/bin/env python3
"""拒绝在相同 Gazebo 通信分区内重复启动本机仿真，避免多个时钟混流。"""
import os
from pathlib import Path
import sys


def main():
    partition = os.environ.get('GZ_PARTITION')
    active = []
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        try:
            if path.stat().st_uid != os.getuid():
                continue
            command = (path/'cmdline').read_bytes().split(b'\0')[0]
            if command != b'gz sim server':
                continue
            env = dict(item.split(b'=', 1) for item in (path/'environ').read_bytes().split(b'\0') if b'=' in item)
            other = env.get(b'GZ_PARTITION')
            if other == (partition.encode() if partition is not None else None):
                active.append(path.name)
        except (OSError, ValueError):
            continue
    if active:
        print('已有 Gazebo 后台仿真，PID：'+', '.join(active), file=sys.stderr)
        print('请关闭旧仿真后再启动。场馆与小车只需启动一次，其他终端启动 GLIM、跟踪器和 RViz。', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
