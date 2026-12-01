"""ROS 없이(노트북에서도) 돌려 보는 '미션 계획 미리보기'.

정답 지도(또는 SLAM 지도) 위에서 로봇 반지름만큼 장애물을 부풀린 뒤 Dijkstra 로
거점 사이 최단 경로 길이를 구하고, 4가지 전략(fixed/nearest/priority/best)의
예상 총 주행거리·충전 횟수를 비교한다.  Nav2 의 전역 플래너(NavFn)가 하는 일을
직접 구현해 보는 셈이다.

  ros2 run tb3_mission_lab plan_preview --map maps/office_gt.yaml \
      --stations config/office_stations.yaml --mission config/mission.yaml --png plan.png
"""
import argparse
import heapq
import math

import numpy as np

from .map_compare import dilate
from .map_io import load_map
from .mission_core import STRATEGIES, load_mission, load_stations, simulate

SQ2 = math.sqrt(2.0)
NBRS = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, SQ2), (-1, 1, SQ2), (1, -1, SQ2), (1, 1, SQ2)]


def dijkstra(blocked, src):
    """8-이웃 Dijkstra. blocked=True 셀은 통과 불가. 반환: (거리[px], 부모 인덱스)."""
    h, w = blocked.shape
    dist = np.full(h * w, np.inf)
    parent = np.full(h * w, -1, dtype=np.int64)
    s = src[0] * w + src[1]
    dist[s] = 0.0
    pq = [(0.0, s)]
    flat_block = blocked.ravel()
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        r, c = divmod(u, w)
        for dr, dc, cost in NBRS:
            rr, cc = r + dr, c + dc
            if 0 <= rr < h and 0 <= cc < w:
                v = rr * w + cc
                if flat_block[v]:
                    continue
                if dr and dc and (flat_block[r * w + cc] or flat_block[rr * w + c]):
                    continue        # 대각선으로 모서리 뚫고 지나가기 금지
                nd = d + cost
                if nd < dist[v]:
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd, v))
    return dist.reshape(h, w), parent


class GridPlanner:
    def __init__(self, grid, robot_radius=0.22, unknown_is_blocked=True):
        self.grid = grid
        occ = grid.state == 1
        if unknown_is_blocked:
            occ = occ | (grid.state == -1)
        self.blocked = dilate(occ, robot_radius / grid.resolution)
        self._cache = {}

    def _cell(self, xy):
        r, c = self.grid.world_to_pixel(xy[0], xy[1])
        return int(r), int(c)

    def from_point(self, key, xy):
        if key not in self._cache:
            cell = self._cell(xy)
            if self.blocked[cell]:
                raise ValueError(f"거점 {key} {xy} 가 장애물(+로봇 반지름) 안에 있습니다.")
            self._cache[key] = (cell, *dijkstra(self.blocked, cell))
        return self._cache[key]

    def length(self, a_key, a_xy, b_xy):
        _, dist, _ = self.from_point(a_key, a_xy)
        d = dist[self._cell(b_xy)]
        return float(d * self.grid.resolution)

    def path(self, a_key, a_xy, b_xy):
        _, dist, parent = self.from_point(a_key, a_xy)
        h, w = self.blocked.shape
        r, c = self._cell(b_xy)
        if not np.isfinite(dist[r, c]):
            return []
        u, pts = r * w + c, []
        X, Y = self.grid.pixel_centers()
        while u != -1:
            rr, cc = divmod(int(u), w)
            pts.append((X[rr, cc], Y[rr, cc]))
            u = parent[u]
        return pts[::-1]


def make_dist(planner, stations, start_xy):
    pts = {k: (v[0], v[1]) for k, v in stations.items()}
    pts['@'] = start_xy
    cache = {}

    def dist(a, b):
        if a == b:
            return 0.0
        key = tuple(sorted((a, b)))
        if key not in cache:
            L = planner.length(key[0], pts[key[0]], pts[key[1]])
            if not math.isfinite(L):
                raise ValueError(f'{a}↔{b} 사이에 길이 없습니다 (문/통로를 확인하세요).')
            cache[key] = L
        return cache[key]
    return dist, pts


def main(argv=None):
    ap = argparse.ArgumentParser(description='미션 계획 미리보기 (ROS 불필요)')
    ap.add_argument('--map', required=True)
    ap.add_argument('--stations', required=True)
    ap.add_argument('--mission', required=True)
    ap.add_argument('--radius', type=float, default=0.22, help='로봇 반지름 [m] (waffle ≈ 0.22)')
    ap.add_argument('--png', default=None, help='전략별 경로 그림 저장')
    args = ap.parse_args(argv)

    grid = load_map(args.map)
    stations = load_stations(args.stations)
    cfg = load_mission(args.mission)
    planner = GridPlanner(grid, args.radius)
    dist, pts = make_dist(planner, stations, cfg.start[:2])

    print(f'[plan_preview] 주문 {len(cfg.orders)}건, 배터리 {cfg.battery.capacity_m:.0f} m, '
          f'충전소 {cfg.dock}')
    print(f"{'전략':<10}{'총 거리[m]':>12}{'충전':>6}   방문 순서")
    results = {}
    for s in STRATEGIES:
        cfg.strategy = s
        legs, total = simulate('@', cfg.orders, dist, cfg)
        results[s] = (legs, total)
        n_charge = sum(1 for leg in legs if leg[3] == 'charge')
        order = ' → '.join(['@'] + [leg[1] + ('⚡' if leg[3] == 'charge' else '') for leg in legs])
        print(f'{s:<10}{total:>12.2f}{n_charge:>6}   {order}')

    if args.png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from .plot_utils import setup_korean_font
        setup_korean_font()
        fig, axes = plt.subplots(2, 2, figsize=(11, 9))
        img = np.where(grid.state == 1, 0.15, np.where(grid.state == 0, 1.0, 0.75))
        cmap = plt.get_cmap('viridis')
        for ax, s in zip(axes.ravel(), STRATEGIES):
            legs, total = results[s]
            ax.imshow(img, cmap='gray', vmin=0, vmax=1, extent=grid.extent(), origin='upper')
            ax.imshow(np.ma.masked_where(~planner.blocked | (grid.state == 1), planner.blocked),
                      cmap='Oranges', alpha=0.35, extent=grid.extent(), origin='upper',
                      vmin=0, vmax=2)
            for i, (a, b, d, kind) in enumerate(legs):
                p = np.array(planner.path(a, pts[a], pts[b]))
                if len(p):
                    col = '#e0451f' if kind == 'charge' else cmap(i / max(1, len(legs) - 1))
                    ax.plot(p[:, 0], p[:, 1], lw=2.2, color=col,
                            ls='--' if kind != 'deliver' else '-')
            for k, (x, y) in pts.items():
                ax.plot(x, y, 'o', ms=13, color='#1f6fe0' if k != '@' else '#e0451f')
                ax.text(x, y, k, color='white', ha='center', va='center', fontsize=8,
                        fontweight='bold')
            n_charge = sum(1 for leg in legs if leg[3] == 'charge')
            ax.set_title(f'{s}: {total:.1f} m, 충전 {n_charge}회')
            ax.set_xticks([])
            ax.set_yticks([])
        fig.suptitle('전략별 예상 경로 (실선=배달, 점선=충전/복귀, 색=순서 보라→노랑)')
        fig.tight_layout()
        fig.savefig(args.png, dpi=120)
        plt.close(fig)
        print(f'  그림 저장 → {args.png}')
    return results


if __name__ == '__main__':
    main()
