"""SLAM 지도 정확도 정량 평가: SLAM 지도 vs 정답(Ground Truth) 지도.

  ros2 run tb3_mission_lab map_compare <slam.yaml> <gt.yaml> [--tol 0.10] [--align] [--png out.png]

지표
  precision  SLAM이 '벽'이라고 한 픽셀 중 실제 벽에서 tol 이내인 비율 (헛것을 그렸나?)
  recall     로봇이 볼 수 있는 실제 벽 표면 중 SLAM이 tol 이내로 그려낸 비율 (빠뜨렸나?)
  F1         precision 과 recall 의 조화평균
  coverage   로봇이 갈 수 있는 실제 빈 공간 중 SLAM이 '빈 공간'으로 탐사한 비율
  free_err   SLAM이 '빈 공간'이라 했는데 실제로는 장애물인 비율 (충돌 위험!)

--align 을 주면 (dx, dy, dθ)를 작은 범위에서 격자 탐색하여 F1이 최대가 되는 정렬을 찾는다.
찾은 오프셋 = SLAM 지도 좌표계가 실제 세계와 어긋난 정도 (스폰 위치 오차, 오도메트리 드리프트).
"""
import argparse
import math
from collections import deque

import numpy as np

from .map_io import load_map


def dilate(mask, radius_px):
    """원형 구조요소 팽창 (scipy 없이 numpy 시프트로 구현)."""
    if radius_px <= 0:
        return mask.copy()
    out = mask.copy()
    h, w = mask.shape
    r = int(math.ceil(radius_px))
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy > radius_px * radius_px or (dx == 0 and dy == 0):
                continue
            ys0, ys1 = max(0, dy), min(h, h + dy)
            xs0, xs1 = max(0, dx), min(w, w + dx)
            out[ys0:ys1, xs0:xs1] |= mask[ys0 - dy:ys1 - dy, xs0 - dx:xs1 - dx]
    return out


def reachable_free(gt, start_xy=(0.0, 0.0)):
    """시작점에서 4-이웃으로 연결된 빈 공간(로봇이 실제로 탐사 가능한 영역)."""
    free = gt.state == 0
    r0, c0 = gt.world_to_pixel(start_xy[0], start_xy[1])
    r0, c0 = int(r0), int(c0)
    h, w = free.shape
    seen = np.zeros_like(free)
    if not (0 <= r0 < h and 0 <= c0 < w) or not free[r0, c0]:
        return free  # 시작점이 이상하면 전체 빈 공간 사용
    q = deque([(r0, c0)])
    seen[r0, c0] = True
    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < h and 0 <= cc < w and free[rr, cc] and not seen[rr, cc]:
                seen[rr, cc] = True
                q.append((rr, cc))
    return seen


def resample(slam, gt, dx=0.0, dy=0.0, dth=0.0):
    """GT 픽셀 중심 위치에서 SLAM 지도를 샘플링. (dx,dy,dθ)는 SLAM 지도에 가할 보정 변환."""
    X, Y = gt.pixel_centers()
    # GT 좌표 p 에 대응하는 SLAM 좌표 = T^-1 (p)
    c, s = math.cos(-dth), math.sin(-dth)
    xs, ys = X - dx, Y - dy
    return slam.sample(c * xs - s * ys, s * xs + c * ys)


def evaluate(slam, gt, tol=0.10, start_xy=(0.0, 0.0), pose=(0.0, 0.0, 0.0), _cache=None):
    cache = _cache if _cache is not None else {}
    if 'reach' not in cache:
        reach = reachable_free(gt, start_xy)
        gt_occ = gt.state == 1
        tol_px = tol / gt.resolution
        cache['reach'] = reach
        cache['gt_occ'] = gt_occ
        cache['edge'] = gt_occ & dilate(reach, 1.5)           # 로봇이 볼 수 있는 벽 표면
        cache['gt_occ_tol'] = dilate(gt_occ, tol_px)
        cache['zone'] = dilate(reach, 3.0) | gt_occ            # 평가 영역(바깥 여백 제외)
        cache['tol_px'] = tol_px
    reach, edge = cache['reach'], cache['edge']
    s = resample(slam, gt, *pose)
    s_occ = (s == 1) & cache['zone']
    s_free = (s == 0)
    tp_mask = s_occ & cache['gt_occ_tol']
    n_s = int(s_occ.sum())
    precision = tp_mask.sum() / n_s if n_s else 0.0
    s_occ_tol = dilate(s_occ, cache['tol_px'])
    n_e = int(edge.sum())
    found = edge & s_occ_tol
    recall = found.sum() / n_e if n_e else 0.0
    f1 = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
    coverage = (s_free & reach).sum() / max(1, reach.sum())
    free_err = (s_free & cache['gt_occ']).sum() / max(1, s_free.sum())
    return dict(precision=float(precision), recall=float(recall), f1=float(f1),
                coverage=float(coverage), free_err=float(free_err),
                masks=dict(s_occ=s_occ, s_free=s_free, tp=tp_mask, edge=edge,
                           found=found, reach=reach))


def search_alignment(slam, gt, tol, start_xy, span=0.25, step=0.05, ang_span=4.0, ang_step=1.0):
    cache = {}
    best = (None, -1.0)
    ds = np.arange(-span, span + 1e-9, step)
    angs = np.radians(np.arange(-ang_span, ang_span + 1e-9, ang_step))
    for th in angs:
        for dx in ds:
            for dy in ds:
                r = evaluate(slam, gt, tol, start_xy, (dx, dy, th), cache)
                if r['f1'] > best[1]:
                    best = ((float(dx), float(dy), float(th)), r['f1'])
    return best[0]


def save_error_image(gt, result, path, title=''):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    from .plot_utils import setup_korean_font
    setup_korean_font()
    m = result['masks']
    h, w = gt.shape
    rgb = np.ones((h, w, 3))
    rgb[gt.state == 1] = (0.80, 0.80, 0.80)                      # 실제 장애물(회색)
    rgb[m['reach'] & ~m['s_free']] = (1.0, 0.95, 0.70)          # 탐사 못 한 영역(연노랑)
    rgb[m['edge'] & ~m['found']] = (0.15, 0.35, 0.95)           # 놓친 벽(파랑)
    rgb[m['tp']] = (0.10, 0.65, 0.25)                           # 맞게 그린 벽(초록)
    rgb[m['s_occ'] & ~m['tp']] = (0.90, 0.15, 0.15)             # 헛그린 벽(빨강)
    fig, ax = plt.subplots(figsize=(7, 6.4))
    ax.imshow(rgb, extent=gt.extent(), origin='upper', interpolation='nearest')
    ax.set_title(title or 'SLAM vs 정답 지도')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.legend(handles=[Patch(color=(0.10, 0.65, 0.25), label='맞게 그린 벽'),
                       Patch(color=(0.90, 0.15, 0.15), label='헛그린 벽(FP)'),
                       Patch(color=(0.15, 0.35, 0.95), label='놓친 벽(FN)'),
                       Patch(color=(1.0, 0.95, 0.70), label='미탐사 빈 공간'),
                       Patch(color=(0.80, 0.80, 0.80), label='실제 장애물 내부')],
              loc='upper center', bbox_to_anchor=(0.5, -0.09), ncol=3, fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description='SLAM 지도 vs 정답 지도 정량 평가')
    ap.add_argument('slam_yaml')
    ap.add_argument('gt_yaml')
    ap.add_argument('--tol', type=float, default=0.10, help='허용 오차 [m] (기본 0.10)')
    ap.add_argument('--start', type=float, nargs=2, default=[0.0, 0.0], metavar=('X', 'Y'),
                    help='로봇 시작점(map 좌표). 탐사 가능 영역 계산에 사용')
    ap.add_argument('--align', action='store_true', help='최적 정렬(dx,dy,dθ) 탐색')
    ap.add_argument('--png', default=None, help='오차 시각화 그림 저장 경로')
    args = ap.parse_args(argv)

    slam, gt = load_map(args.slam_yaml), load_map(args.gt_yaml)
    pose = (0.0, 0.0, 0.0)
    base = evaluate(slam, gt, args.tol, tuple(args.start))
    print(f'[map_compare] tol = {args.tol:.2f} m')
    print('  정렬 없음  : P={precision:.3f}  R={recall:.3f}  F1={f1:.3f}  '
          'coverage={coverage:.3f}  free_err={free_err:.4f}'.format(**base))
    result = base
    if args.align:
        pose = search_alignment(slam, gt, args.tol, tuple(args.start))
        result = evaluate(slam, gt, args.tol, tuple(args.start), pose)
        print(f'  최적 정렬  : dx={pose[0]:+.2f} m, dy={pose[1]:+.2f} m, '
              f'dθ={math.degrees(pose[2]):+.1f}°')
        print('  정렬 후    : P={precision:.3f}  R={recall:.3f}  F1={f1:.3f}  '
              'coverage={coverage:.3f}  free_err={free_err:.4f}'.format(**result))
    if args.png:
        save_error_image(gt, result, args.png,
                         f"SLAM vs 정답  F1={result['f1']:.3f}, coverage={result['coverage']:.3f}")
        print(f'  그림 저장 → {args.png}')
    return result


if __name__ == '__main__':
    main()
