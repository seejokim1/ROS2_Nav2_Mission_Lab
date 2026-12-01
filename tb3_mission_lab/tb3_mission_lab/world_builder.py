"""ASCII 레이아웃(텍스트 그림) → Gazebo 월드(.sdf) + 거점 목록(.yaml) + 정답 지도 + 미리보기.

  ros2 run tb3_mission_lab world_builder layouts/office.txt --name office
  (또는) python3 -m tb3_mission_lab.world_builder layouts/office.txt --name office

생성물 (기본 출력 폴더 = 레이아웃 파일이 있는 패키지 폴더)
  worlds/<name>_world.sdf      Gazebo 월드
  config/<name>_stations.yaml  거점 좌표 (map 좌표, '@' = 원점)
  maps/<name>_gt.yaml/.pgm     정답 점유 격자 지도 (SLAM 평가 기준 / Nav2 바로 실행용)
  maps/<name>_preview.png      미리보기 그림 (matplotlib 이 있을 때)

레이아웃 기호
  #  벽(높이 1.0 m)      X  상자 장애물(0.5 m 정육면체 + 높이 0.8 m)
  o  원기둥(반지름 0.2 m) . 또는 공백  빈 공간
  @  로봇 시작점 = 원점   A~Z  배달 거점
"""
import argparse
import math
import os

import yaml

from .sdf_to_map import parse_shapes, rasterize
from .map_io import save_map

SDF_HEADER = """<?xml version="1.0"?>
<!-- tb3_mission_lab/world_builder.py 가 {src} 에서 자동 생성한 파일입니다. -->
<sdf version="1.6" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="headless" default="true"/>
  <world name="default">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <xacro:unless value="$(arg headless)">
      <plugin filename="gz-sim-scene-broadcaster-system"
              name="gz::sim::systems::SceneBroadcaster"/>
    </xacro:unless>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal>
          <size>{gw:.1f} {gh:.1f}</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal>
          <size>{gw:.1f} {gh:.1f}</size></plane></geometry>
          <material><ambient>0.85 0.85 0.85 1</ambient>
            <diffuse>0.85 0.85 0.85 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

SDF_FOOTER = """  </world>
</sdf>
"""

COLORS = {
    'wall': '0.35 0.35 0.38 1',
    'box': '0.85 0.30 0.20 1',
    'cyl': '0.20 0.70 0.35 1',
    'station': '0.15 0.45 0.90 1',
}


def read_layout(path):
    rows = []
    with open(path, 'r', encoding='utf-8') as f:
        for line in f:
            line = line.rstrip('\n').rstrip('\r')
            if line.startswith('# '):   # 주석 줄 ('#' + 공백)
                continue
            if not line.strip():
                continue
            rows.append(line)
    width = max(len(r) for r in rows)
    return [r.ljust(width, '.') for r in rows]


class Layout:
    def __init__(self, rows, cell=0.5):
        self.rows = rows
        self.cell = float(cell)
        self.nrows, self.ncols = len(rows), len(rows[0])
        starts = [(r, c) for r, row in enumerate(rows) for c, ch in enumerate(row) if ch == '@']
        if len(starts) != 1:
            raise ValueError(f"레이아웃에 시작점 '@'가 정확히 1개 있어야 합니다 (현재 {len(starts)}개).")
        self.r0, self.c0 = starts[0]

    def cell_center(self, r, c):
        """셀 중심의 월드 좌표 ('@' 셀 중심 = 원점)."""
        return ((c - self.c0) * self.cell, (self.r0 - r) * self.cell)

    def stations(self):
        st = {}
        for r, row in enumerate(self.rows):
            for c, ch in enumerate(row):
                if ch.isupper() and ch != 'X':
                    if ch in st:
                        raise ValueError(f"거점 '{ch}'가 두 번 이상 나옵니다.")
                    x, y = self.cell_center(r, c)
                    st[ch] = {'x': round(x, 3), 'y': round(y, 3), 'yaw': 0.0}
        return dict(sorted(st.items()))

    def wall_boxes(self):
        """'#' 칸들을 큰 직사각형으로 병합 (행 방향 구간 → 같은 구간끼리 열 방향 병합)."""
        runs_per_row = []
        for row in self.rows:
            runs, c = [], 0
            while c < self.ncols:
                if row[c] == '#':
                    s = c
                    while c < self.ncols and row[c] == '#':
                        c += 1
                    runs.append((s, c - 1))
                else:
                    c += 1
            runs_per_row.append(runs)
        boxes, open_ = [], {}
        for r, runs in enumerate(runs_per_row + [[]]):
            nxt = {}
            for run in runs:
                nxt[run] = open_.pop(run, r)
            for run, r_start in open_.items():
                boxes.append((r_start, r - 1, run[0], run[1]))
            open_ = nxt
        return boxes  # (row_top, row_bottom, col_left, col_right)

    def size_m(self):
        return self.ncols * self.cell, self.nrows * self.cell


def _box_model(name, x, y, z, sx, sy, sz, color):
    return f"""    <model name="{name}">
      <static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry>
          <box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="v"><geometry>
          <box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>
      </link>
    </model>
"""


def _cyl_model(name, x, y, r, h, color):
    return f"""    <model name="{name}">
      <static>true</static><pose>{x:.3f} {y:.3f} {h / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry>
          <cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry></collision>
        <visual name="v"><geometry>
          <cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>
      </link>
    </model>
"""


def _marker_model(name, x, y, color):
    """거점 바닥 표시 (충돌 없음 → 라이다/지도에 안 보임)."""
    return f"""    <model name="{name}">
      <static>true</static><pose>{x:.3f} {y:.3f} 0.002 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry>
          <cylinder><radius>0.18</radius><length>0.004</length></cylinder></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>
      </link>
    </model>
"""


def build_sdf(layout, src_name='layout', wall_h=1.0, box_h=0.8, cyl_r=0.2, cyl_h=0.8):
    cs = layout.cell
    w, h = layout.size_m()
    parts = [SDF_HEADER.format(src=src_name, gw=w + 4, gh=h + 4)]
    parts.append('    <!-- 벽 (연속된 # 칸을 병합) -->\n')
    for i, (rt, rb, cl, cr) in enumerate(layout.wall_boxes()):
        x1, y1 = layout.cell_center(rt, cl)
        x2, y2 = layout.cell_center(rb, cr)
        sx, sy = (cr - cl + 1) * cs, (rb - rt + 1) * cs
        parts.append(_box_model(f'wall_{i:02d}', (x1 + x2) / 2, (y1 + y2) / 2, wall_h / 2,
                                sx, sy, wall_h, COLORS['wall']))
    parts.append('    <!-- 장애물 -->\n')
    nb = nc = 0
    for r, row in enumerate(layout.rows):
        for c, ch in enumerate(row):
            x, y = layout.cell_center(r, c)
            if ch == 'X':
                parts.append(_box_model(f'box_{nb:02d}', x, y, box_h / 2, cs, cs, box_h,
                                        COLORS['box']))
                nb += 1
            elif ch == 'o':
                parts.append(_cyl_model(f'cylinder_{nc:02d}', x, y, cyl_r, cyl_h, COLORS['cyl']))
                nc += 1
    parts.append('    <!-- 거점 바닥 표시 (시각용) -->\n')
    for name, p in layout.stations().items():
        parts.append(_marker_model(f'station_{name}', p['x'], p['y'], COLORS['station']))
    parts.append(SDF_FOOTER)
    return ''.join(parts)


def check_clearance(grid, stations, min_clear=0.6):
    """각 거점에서 가장 가까운 점유 셀까지 거리 [m] 계산. min_clear 미만이면 경고 목록에 추가."""
    import numpy as np
    X, Y = grid.pixel_centers()
    occ = grid.state == 1
    ox, oy = X[occ], Y[occ]
    report, warnings = {}, []
    for name, p in stations.items():
        d = float(np.min(np.hypot(ox - p['x'], oy - p['y']))) if ox.size else math.inf
        d = max(0.0, d - grid.resolution / 2)
        report[name] = round(d, 2)
        if d < min_clear:
            warnings.append(f"거점 {name}: 장애물까지 {d:.2f} m (< {min_clear} m) → 목표점이 "
                            f"inflation 영역에 들어가 계획 실패 가능")
    return report, warnings


def save_preview(layout, grid, stations, path):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('[world_builder] matplotlib 이 없어 미리보기를 건너뜁니다.')
        return
    from .plot_utils import setup_korean_font
    setup_korean_font()
    import numpy as np
    img = np.where(grid.state == 1, 0.15, 1.0)
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.imshow(img, cmap='gray', vmin=0, vmax=1, extent=grid.extent(), origin='upper')
    for name, p in stations.items():
        ax.plot(p['x'], p['y'], 'o', ms=14, color='#1f6fe0', alpha=0.85)
        ax.text(p['x'], p['y'], name, color='white', ha='center', va='center',
                fontsize=10, fontweight='bold')
    ax.plot(0, 0, marker='^', ms=13, color='#e0451f')
    ax.annotate('시작(@) = 원점', (0, 0), xytext=(8, -16), textcoords='offset points',
                color='#e0451f', fontsize=9)
    w, h = layout.size_m()
    ax.set_title(f'월드 미리보기  {w:.1f} m × {h:.1f} m  (격자 0.5 m)')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_xticks(np.arange(math.floor(grid.extent()[0]), grid.extent()[1] + 0.01, 1.0))
    ax.set_yticks(np.arange(math.floor(grid.extent()[2]), grid.extent()[3] + 0.01, 1.0))
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description='ASCII 레이아웃 → Gazebo 월드/거점/정답지도')
    ap.add_argument('layout')
    ap.add_argument('--name', default=None, help='출력 이름 (기본: 레이아웃 파일 이름)')
    ap.add_argument('--cell', type=float, default=0.5, help='한 칸 크기 [m]')
    ap.add_argument('--out', default=None, help='패키지 폴더 (기본: 레이아웃 폴더의 상위)')
    ap.add_argument('--min-clear', type=float, default=0.6)
    args = ap.parse_args(argv)

    name = args.name or os.path.splitext(os.path.basename(args.layout))[0]
    out = args.out or os.path.dirname(os.path.dirname(os.path.abspath(args.layout)))
    for sub in ('worlds', 'config', 'maps'):
        os.makedirs(os.path.join(out, sub), exist_ok=True)

    layout = Layout(read_layout(args.layout), args.cell)
    stations = layout.stations()

    sdf_path = os.path.join(out, 'worlds', f'{name}_world.sdf')
    with open(sdf_path, 'w', encoding='utf-8') as f:
        f.write(build_sdf(layout, os.path.basename(args.layout)))

    grid = rasterize(parse_shapes(sdf_path), resolution=0.05, margin=0.25)
    gt_path = os.path.join(out, 'maps', f'{name}_gt.yaml')
    save_map(grid, gt_path)

    st_path = os.path.join(out, 'config', f'{name}_stations.yaml')
    with open(st_path, 'w', encoding='utf-8') as f:
        f.write(f'# world_builder 자동 생성 ({os.path.basename(args.layout)}). '
                'map 좌표 [m], yaw [deg]\n')
        yaml.safe_dump({'stations': stations}, f, sort_keys=False, default_flow_style=None,
                       allow_unicode=True)

    clear, warns = check_clearance(grid, stations, args.min_clear)
    save_preview(layout, grid, stations, os.path.join(out, 'maps', f'{name}_preview.png'))

    w, h = layout.size_m()
    print(f'[world_builder] {name}: {w:.1f} m x {h:.1f} m, 벽 블록 {len(layout.wall_boxes())}개, '
          f'거점 {len(stations)}개')
    print(f'  월드   → {sdf_path}\n  거점   → {st_path}\n  정답지도 → {gt_path}')
    print('  거점별 최소 여유거리[m]:', clear)
    for w_ in warns:
        print('  [경고]', w_)
    return 0 if not warns else 1


if __name__ == '__main__':
    raise SystemExit(main())
