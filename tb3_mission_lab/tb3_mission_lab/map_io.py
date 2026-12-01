"""Nav2 지도(.yaml + .pgm) 읽기/쓰기 유틸리티 (ROS 없이 동작, numpy + PyYAML만 사용).

Nav2 map_server 규칙 요약
  - PGM 픽셀 0(검정) = 점유, 254(흰색) = 빈 공간, 205(회색) = 미탐사
  - 이미지의 첫 행은 지도의 '위쪽'(+y)이다. origin 은 왼쪽-아래 픽셀의 월드 좌표.
"""
import os

import numpy as np
import yaml

OCC, FREE, UNKNOWN = 0, 254, 205


def read_pgm(path):
    """P5(바이너리) / P2(ASCII) PGM 읽기."""
    with open(path, 'rb') as f:
        data = f.read()
    tokens, idx = [], 0
    # 헤더 토큰 4개(매직, 폭, 높이, 최댓값)를 주석(#)을 건너뛰며 읽는다
    while len(tokens) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b'#':
            while data[idx:idx + 1] not in (b'\n', b''):
                idx += 1
            continue
        start = idx
        while not data[idx:idx + 1].isspace():
            idx += 1
        tokens.append(data[start:idx])
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    idx += 1  # 헤더 뒤 공백 1바이트
    if magic == b'P5':
        dtype = np.uint8 if maxval < 256 else '>u2'
        img = np.frombuffer(data, dtype=dtype, count=w * h, offset=idx).reshape(h, w)
    elif magic == b'P2':
        img = np.array(data[idx:].split()[:w * h], dtype=np.int32).reshape(h, w)
    else:
        raise ValueError(f'지원하지 않는 PGM 형식: {magic!r}')
    return img.astype(np.uint8)


def write_pgm(path, img):
    img = np.asarray(img, dtype=np.uint8)
    h, w = img.shape
    with open(path, 'wb') as f:
        f.write(f'P5\n# tb3_mission_lab\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())


class GridMap:
    """점유 격자 지도. state: 1=점유, 0=빈공간, -1=미탐사 (행 0 = 지도 위쪽)."""

    def __init__(self, state, resolution, origin):
        self.state = np.asarray(state, dtype=np.int8)
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))

    @property
    def shape(self):
        return self.state.shape

    def extent(self):
        """matplotlib imshow 용 [xmin, xmax, ymin, ymax]."""
        h, w = self.shape
        x0, y0 = self.origin
        return [x0, x0 + w * self.resolution, y0, y0 + h * self.resolution]

    def world_to_pixel(self, x, y):
        h, _ = self.shape
        col = np.floor((np.asarray(x) - self.origin[0]) / self.resolution).astype(int)
        row = h - 1 - np.floor((np.asarray(y) - self.origin[1]) / self.resolution).astype(int)
        return row, col

    def pixel_centers(self):
        h, w = self.shape
        xs = self.origin[0] + (np.arange(w) + 0.5) * self.resolution
        ys = self.origin[1] + (h - 1 - np.arange(h) + 0.5) * self.resolution
        return np.meshgrid(xs, ys)

    def sample(self, x, y):
        """월드 좌표 배열에서 상태값을 샘플링 (지도 밖 = 미탐사)."""
        row, col = self.world_to_pixel(x, y)
        h, w = self.shape
        inside = (row >= 0) & (row < h) & (col >= 0) & (col < w)
        out = np.full(np.shape(x), -1, dtype=np.int8)
        out[inside] = self.state[row[inside], col[inside]]
        return out


def load_map(yaml_path):
    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
    img = read_pgm(img_path).astype(float)
    if int(meta.get('negate', 0)):
        img = 255.0 - img
    p = (255.0 - img) / 255.0          # 점유 확률 (어두울수록 높음)
    occ_t = float(meta.get('occupied_thresh', 0.65))
    free_t = float(meta.get('free_thresh', 0.196))
    state = np.full(img.shape, -1, dtype=np.int8)
    state[p > occ_t] = 1
    state[p < free_t] = 0
    return GridMap(state, meta['resolution'], meta['origin'][:2])


def save_map(grid, yaml_path, image_name=None):
    image_name = image_name or os.path.splitext(os.path.basename(yaml_path))[0] + '.pgm'
    os.makedirs(os.path.dirname(os.path.abspath(yaml_path)), exist_ok=True)
    img = np.full(grid.shape, UNKNOWN, dtype=np.uint8)
    img[grid.state == 1] = OCC
    img[grid.state == 0] = FREE
    write_pgm(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image_name), img)
    meta = {
        'image': image_name,
        'mode': 'trinary',
        'resolution': grid.resolution,
        'origin': [round(grid.origin[0], 4), round(grid.origin[1], 4), 0.0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.196,
    }
    with open(yaml_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(meta, f, sort_keys=False, default_flow_style=None)
