"""Gazebo SDF 월드 → '정답(Ground Truth) 점유 격자 지도' 변환기.

SDF 안의 정적(static) 모델의 box / cylinder 충돌체를 위에서 내려다본 2D 단면으로
래스터화한다. SLAM으로 만든 지도의 정확도를 평가할 때 기준 지도로 쓴다.

사용 예)
  ros2 run tb3_mission_lab sdf_to_map worlds/office_world.sdf -o maps/office_gt.yaml
  python3 -m tb3_mission_lab.sdf_to_map my_world.sdf -o gt.yaml --res 0.05

주의: Gazebo 월드 좌표 = 로봇 스폰 위치가 (0,0,0°)일 때의 map 좌표.
스폰 위치가 다르면 --spawn x y yaw 로 넘겨 map 좌표로 바꿔준다.
"""
import argparse
import math
import xml.etree.ElementTree as ET

import numpy as np

from .map_io import GridMap, save_map


def _pose2d(elem):
    """<pose>x y z roll pitch yaw</pose> → (x, y, yaw)."""
    if elem is None or not (elem.text or '').strip():
        return (0.0, 0.0, 0.0)
    v = [float(t) for t in elem.text.split()]
    v += [0.0] * (6 - len(v))
    return (v[0], v[1], v[5])


def _compose(a, b):
    """2D 변환 합성 a∘b."""
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return (ax + c * bx - s * by, ay + s * bx + c * by, at + bt)


def parse_shapes(sdf_path):
    """SDF에서 2D 도형 목록 추출: dict(kind='box'|'cylinder', x, y, yaw, sx, sy | r, name)."""
    root = ET.parse(sdf_path).getroot()
    shapes = []
    for model in root.iter('model'):
        if model.find('include') is not None:
            continue
        mpose = _pose2d(model.find('pose'))
        for link in model.findall('link'):
            lpose = _compose(mpose, _pose2d(link.find('pose')))
            for col in link.findall('collision'):
                cpose = _compose(lpose, _pose2d(col.find('pose')))
                geom = col.find('geometry')
                if geom is None:
                    continue
                box, cyl = geom.find('box'), geom.find('cylinder')
                if box is not None:
                    sx, sy, _ = [float(t) for t in box.find('size').text.split()]
                    shapes.append(dict(kind='box', x=cpose[0], y=cpose[1], yaw=cpose[2],
                                       sx=sx, sy=sy, name=model.get('name')))
                elif cyl is not None:
                    r = float(cyl.find('radius').text)
                    shapes.append(dict(kind='cylinder', x=cpose[0], y=cpose[1], yaw=0.0,
                                       r=r, name=model.get('name')))
                # plane(바닥) 등 다른 형상은 무시
    return shapes


def shapes_bounds(shapes):
    xs, ys = [], []
    for s in shapes:
        if s['kind'] == 'box':
            c, sn = abs(math.cos(s['yaw'])), abs(math.sin(s['yaw']))
            hx = 0.5 * (c * s['sx'] + sn * s['sy'])   # 회전된 상자의 축정렬 반폭
            hy = 0.5 * (sn * s['sx'] + c * s['sy'])
        else:
            hx = hy = s['r']
        xs += [s['x'] - hx, s['x'] + hx]
        ys += [s['y'] - hy, s['y'] + hy]
    return min(xs), max(xs), min(ys), max(ys)


def rasterize(shapes, resolution=0.05, margin=0.25, spawn=(0.0, 0.0, 0.0), bounds=None):
    """도형을 점유 격자로 변환. spawn 이 주어지면 월드→map 좌표 변환을 적용."""
    # 월드 → map: map 원점 = 스폰 위치
    sx0, sy0, syaw = spawn
    c, s = math.cos(-syaw), math.sin(-syaw)
    moved = []
    for sh in shapes:
        dx, dy = sh['x'] - sx0, sh['y'] - sy0
        sh = dict(sh, x=c * dx - s * dy, y=s * dx + c * dy, yaw=sh['yaw'] - syaw)
        moved.append(sh)
    xmin, xmax, ymin, ymax = bounds or shapes_bounds(moved)
    xmin, ymin = xmin - margin, ymin - margin
    xmax, ymax = xmax + margin, ymax + margin
    w = int(math.ceil((xmax - xmin) / resolution))
    h = int(math.ceil((ymax - ymin) / resolution))
    grid = GridMap(np.zeros((h, w), dtype=np.int8), resolution, (xmin, ymin))
    X, Y = grid.pixel_centers()
    occ = np.zeros((h, w), dtype=bool)
    for sh in moved:
        dx, dy = X - sh['x'], Y - sh['y']
        if sh['kind'] == 'cylinder':
            occ |= dx * dx + dy * dy <= sh['r'] ** 2
        else:
            ct, st = math.cos(sh['yaw']), math.sin(sh['yaw'])
            lx = ct * dx + st * dy
            ly = -st * dx + ct * dy
            occ |= (np.abs(lx) <= sh['sx'] / 2) & (np.abs(ly) <= sh['sy'] / 2)
    grid.state[occ] = 1
    return grid


def main(argv=None):
    ap = argparse.ArgumentParser(description='SDF 월드 → 정답 점유 격자 지도(.yaml/.pgm)')
    ap.add_argument('sdf')
    ap.add_argument('-o', '--out', required=True, help='출력 yaml 경로 (pgm은 같은 폴더)')
    ap.add_argument('--res', type=float, default=0.05)
    ap.add_argument('--margin', type=float, default=0.25)
    ap.add_argument('--spawn', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    metavar=('X', 'Y', 'YAW_DEG'))
    args = ap.parse_args(argv)
    shapes = parse_shapes(args.sdf)
    spawn = (args.spawn[0], args.spawn[1], math.radians(args.spawn[2]))
    grid = rasterize(shapes, args.res, args.margin, spawn)
    save_map(grid, args.out)
    print(f'[sdf_to_map] 도형 {len(shapes)}개 → {grid.shape[1]}x{grid.shape[0]} px, '
          f'origin={grid.origin} → {args.out}')


if __name__ == '__main__':
    main()
