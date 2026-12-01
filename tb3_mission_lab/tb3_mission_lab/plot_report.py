"""delivery_node 가 남긴 결과 CSV 분석/시각화.

  # 한 번의 실행 분석 (지도 위 궤적 + 구간별 계획/실제 거리·시간)
  ros2 run tb3_mission_lab plot_report ~/mission_reports/office_delivery_nearest_..._legs.csv \
      --map maps/office_gt.yaml --stations config/office_stations.yaml

  # 여러 실행(전략) 비교
  ros2 run tb3_mission_lab plot_report ~/mission_reports/*_legs.csv --compare
"""
import argparse
import csv
import os

import numpy as np

from .map_io import load_map
from .mission_core import load_stations


def read_csv(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def strategy_of(path):
    base = os.path.basename(path)
    for s in ('fixed', 'nearest', 'priority', 'best'):
        if f'_{s}_' in base:
            return s
    return base


def summarize(rows):
    deliver = [r for r in rows if r['kind'] == 'deliver']
    return dict(
        n=len(deliver),
        ok=sum(r['result'] == 'SUCCEEDED' for r in deliver),
        planned=sum(float(r['planned_m']) for r in rows),
        driven=sum(float(r['driven_m']) for r in rows),
        time=sum(float(r['sim_time_s']) for r in rows),
        charges=sum(r['kind'] == 'charge' for r in rows),
        retries=sum(int(r['retries'] or 0) for r in rows),
    )


def plot_single(legs_csv, map_yaml, stations_yaml, out_png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from .plot_utils import setup_korean_font
    setup_korean_font()

    rows = read_csv(legs_csv)
    trace_csv = legs_csv.replace('_legs.csv', '_trace.csv')
    trace = np.zeros((0, 3))
    if os.path.exists(trace_csv):
        trace = np.array([[float(r['t']), float(r['x']), float(r['y'])]
                          for r in read_csv(trace_csv)]).reshape(-1, 3)
    s = summarize(rows)

    fig = plt.figure(figsize=(13, 6))
    ax = fig.add_subplot(1, 2, 1)
    if map_yaml:
        g = load_map(map_yaml)
        img = np.where(g.state == 1, 0.15, np.where(g.state == 0, 1.0, 0.8))
        ax.imshow(img, cmap='gray', vmin=0, vmax=1, extent=g.extent(), origin='upper')
    if len(trace):
        sc = ax.scatter(trace[:, 1], trace[:, 2], c=trace[:, 0] - trace[0, 0], s=4, cmap='plasma')
        fig.colorbar(sc, ax=ax, fraction=0.04, label='시뮬레이션 시간 [s]')
    if stations_yaml:
        for k, (x, y, _) in load_stations(stations_yaml).items():
            ax.plot(x, y, 'o', ms=13, color='#1f6fe0')
            ax.text(x, y, k, color='white', ha='center', va='center', fontsize=8,
                    fontweight='bold')
    for r in rows:
        if r['result'] != 'SUCCEEDED':
            ax.plot(float(r['x']), float(r['y']), 'x', ms=16, mew=3, color='red')
    ax.set_title(f"{strategy_of(legs_csv)} — 배달 {s['ok']}/{s['n']} 성공, 충전 {s['charges']}회")
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')

    ax2 = fig.add_subplot(2, 2, 2)
    labels = [f"{r['seq']}." + ('충전' if r['kind'] == 'charge' else r['to_st']) for r in rows]
    idx = np.arange(len(rows))
    ax2.bar(idx - 0.2, [float(r['planned_m']) for r in rows], 0.4,
            label='계획(플래너)', color='#9bb7e8')
    ax2.bar(idx + 0.2, [float(r['driven_m']) for r in rows], 0.4,
            label='실제(odom)', color='#1f6fe0')
    ax2.set_xticks(idx, labels, fontsize=8)
    ax2.set_ylabel('거리 [m]')
    ax2.legend(fontsize=8, frameon=False)
    ax2.set_title(f"계획 {s['planned']:.1f} m vs 실제 {s['driven']:.1f} m "
                  f"(+{100 * (s['driven'] / max(s['planned'], 1e-9) - 1):.1f} %)")

    ax3 = fig.add_subplot(2, 2, 4)
    cols = ['#2a9d4b' if r['result'] == 'SUCCEEDED' else '#d63b2f' for r in rows]
    ax3.bar(idx, [float(r['sim_time_s']) for r in rows], color=cols)
    ax3.set_xticks(idx, labels, fontsize=8)
    ax3.set_ylabel('소요 시간 [sim s]')
    ax3.set_title(f"총 {s['time']:.0f} s, 평균 속도 {s['driven'] / max(s['time'], 1e-9):.2f} m/s, "
                  f"재시도 {s['retries']}회")
    fig.tight_layout()
    fig.savefig(out_png, dpi=120)
    plt.close(fig)
    return s


def plot_compare(csv_files, out_png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from .plot_utils import setup_korean_font
    setup_korean_font()
    names, sums = [], []
    for p in csv_files:
        names.append(strategy_of(p))
        sums.append(summarize(read_csv(p)))
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.8))
    for ax, key, title, unit in zip(axes, ('driven', 'time', 'charges'),
                                    ('총 주행거리', '총 소요시간', '충전 횟수'), ('m', 's', '회')):
        vals = [s[key] for s in sums]
        bars = ax.bar(names, vals, color='#1f6fe0')
        ax.bar_label(bars, fmt='%.1f' if key != 'charges' else '%d', fontsize=9)
        ax.set_title(f'{title} [{unit}]')
        ax.spines[['top', 'right']].set_visible(False)
    fig.tight_layout()
    fig.savefig(out_png, dpi=120)
    plt.close(fig)
    print(f"{'실행':<12}{'성공':>6}{'계획[m]':>10}{'실제[m]':>10}{'시간[s]':>10}{'충전':>6}")
    for n, s in zip(names, sums):
        print(f"{n:<12}{s['ok']:>3}/{s['n']:<2}{s['planned']:>10.1f}{s['driven']:>10.1f}"
              f"{s['time']:>10.1f}{s['charges']:>6}")


def main(argv=None):
    ap = argparse.ArgumentParser(description='배달 미션 결과 분석')
    ap.add_argument('legs_csv', nargs='+')
    ap.add_argument('--map', default=None)
    ap.add_argument('--stations', default=None)
    ap.add_argument('--compare', action='store_true', help='여러 실행 비교 그림')
    ap.add_argument('-o', '--out', default=None)
    args = ap.parse_args(argv)
    if args.compare or len(args.legs_csv) > 1:
        out = args.out or 'compare_strategies.png'
        plot_compare(args.legs_csv, out)
    else:
        out = args.out or args.legs_csv[0].replace('_legs.csv', '_report.png')
        s = plot_single(args.legs_csv[0], args.map, args.stations, out)
        print(f"배달 {s['ok']}/{s['n']}  계획 {s['planned']:.1f} m  실제 {s['driven']:.1f} m  "
              f"시간 {s['time']:.1f} s  충전 {s['charges']}회")
    print(f'그림 저장 → {out}')


if __name__ == '__main__':
    main()
