#!/usr/bin/python3
"""把定位 CSV 转成轨迹、误差曲线和统计 JSON；默认读取最近一次记录。"""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--csv', type=Path)
    parser.add_argument('--out', type=Path, default=ROOT/'outputs/plots')
    parser.add_argument('--max-samples', type=int)
    args = parser.parse_args()
    candidates = sorted((ROOT/'outputs/localization').glob('*.csv'))
    source = args.csv or (candidates[-1] if candidates else None)
    if source is None:
        parser.error('没有记录，请先启动 GLIM 并等待定位评估开始')
    rows = []
    keys = ('sim_time', 'truth_x_map', 'truth_y_map', 'glim_x', 'glim_y', 'position_error_m', 'heading_error_deg')
    with source.open() as stream:
        for row in csv.DictReader(stream):
            if row.get('sim_time') == 'CLOCK_RESET':
                rows = []
                continue
            try:
                values = [float(row[key]) for key in keys]
            except (TypeError, ValueError):
                continue
            if np.isfinite(values).all():
                rows.append(values)
    if args.max_samples is not None:
        rows = rows[:args.max_samples]
    if len(rows) < 2:
        parser.error('有效记录少于两条，请保持仿真运行并确认 GLIM 和真值话题均有数据')
    data = np.array(rows)
    delta = np.diff(data[:, 0])
    speed = np.hypot(np.diff(data[:, 1]), np.diff(data[:, 2]))/np.maximum(delta, 1e-9)
    moving = np.r_[False, (delta > 0) & (speed > 0.02)]
    summary = {'csv': str(source), 'samples': len(data), 'includes_stationary_samples': True,
               'position_rmse_m': float(np.sqrt(np.mean(data[:, 5]**2))),
               'position_max_m': float(data[:, 5].max()),
               'heading_rmse_deg': float(np.sqrt(np.mean(data[:, 6]**2))),
               'translation_moving_samples': int(moving.sum()),
               'translation_moving_rmse_m': float(np.sqrt(np.mean(data[moving, 5]**2))) if moving.any() else None}
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out/'summary.json').write_text(json.dumps(summary, indent=2))
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    ax = axes[0]
    ax.plot(data[:, 1], data[:, 2], color='green', lw=2, label='Gazebo truth (fixed initial alignment)')
    ax.plot(data[:, 3], data[:, 4], color='magenta', lw=1, label='GLIM estimate')
    ax.set(xlabel='Map X (m)', ylabel='Map Y (m)', title='Measured trajectories', aspect='equal')
    ax.legend(fontsize=8)
    ax.grid(alpha=0.25)
    ax = axes[1]
    ax.plot(data[:, 0]-data[0, 0], data[:, 5]*100, color='tab:blue')
    ax.set(xlabel='Simulation time (s)', ylabel='Planar error (cm)', title='Matched-timestamp localization error')
    ax.grid(alpha=0.25)
    fig.suptitle('Simulation evaluation: fixed alignment, including stationary samples')
    fig.tight_layout()
    fig.savefig(args.out/'glim_comparison.png', dpi=160)
    plt.close(fig)
    print(json.dumps(summary, indent=2))
    print(args.out/'glim_comparison.png')


if __name__ == '__main__':
    main()
