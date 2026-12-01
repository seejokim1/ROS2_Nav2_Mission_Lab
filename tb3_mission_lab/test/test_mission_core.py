"""ROS 없이 실행되는 단위 테스트:  cd tb3_mission_lab && python3 -m pytest test -q"""
import os

import pytest

from tb3_mission_lab.map_compare import evaluate, search_alignment
from tb3_mission_lab.map_io import load_map, save_map
from tb3_mission_lab.mission_core import (Battery, BatteryConfig, MissionConfig, Order,
                                          choose_next, euclid_dist, load_mission, load_stations,
                                          plan_sequence, route_length, simulate, validate)
from tb3_mission_lab.plan_preview import GridPlanner, make_dist
from tb3_mission_lab.sdf_to_map import parse_shapes, rasterize
from tb3_mission_lab.world_builder import Layout, build_sdf

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LINE = {'A': (1.0, 0.0, 0.0), 'B': (2.0, 0.0, 0.0), 'C': (5.0, 0.0, 0.0), 'H': (0.0, 0.0, 0.0)}


def test_nearest_greedy_order():
    d = euclid_dist(LINE)
    orders = [Order(1, 'C'), Order(2, 'A'), Order(3, 'B')]
    seq = plan_sequence('@', orders, d, 'nearest')
    assert [o.station for o in seq] == ['A', 'B', 'C']
    assert [o.station for o in plan_sequence('@', orders, d, 'fixed')] == ['C', 'A', 'B']


def test_priority_first_then_nearest():
    d = euclid_dist(LINE)
    orders = [Order(1, 'A', 2), Order(2, 'C', 1), Order(3, 'B', 1)]
    assert [o.station for o in plan_sequence('@', orders, d, 'priority')] == ['B', 'C', 'A']


def test_best_is_never_worse_than_nearest():
    st = {'P': (0, 3, 0), 'Q': (4, 0, 0), 'R': (-4, 0, 0), 'S': (0, -3.2, 0), 'H': (0, 0, 0)}
    d = euclid_dist(st)
    orders = [Order(i, k) for i, k in enumerate('PQRS')]
    for end in (None, 'H'):
        L = {}
        for s in ('nearest', 'best'):
            seq = [o.station for o in plan_sequence('@', orders, d, s, end)]
            L[s] = route_length('@', seq, d, end)
        assert L['best'] <= L['nearest'] + 1e-9


def test_battery_forces_charge_detour():
    d = euclid_dist(LINE)
    # 용량 12 m, 예비 0: C(5) → B(3) 후 잔량 4 m, 다시 C 는 3+5=8 m 필요 → 충전 먼저
    cfg = MissionConfig(dock='H', strategy='fixed', battery=BatteryConfig(12.0, 0.0, 1.0),
                        orders=[Order(1, 'C'), Order(2, 'B'), Order(3, 'C')])
    legs, total = simulate('@', cfg.orders, d, cfg)
    kinds = [leg[3] for leg in legs]
    assert kinds == ['deliver', 'deliver', 'charge', 'deliver', 'home']
    assert total == pytest.approx(5 + 3 + 2 + 5 + 5)
    b = Battery(BatteryConfig(10.0, 0.2))
    assert b.can_go(4.0, 4.0) and not b.can_go(4.5, 4.0)


def test_unreachable_station_raises():
    d = euclid_dist(LINE)
    cfg = MissionConfig(dock='H', battery=BatteryConfig(5.0, 0.2), orders=[Order(1, 'C')])
    with pytest.raises(RuntimeError):
        simulate('H', cfg.orders, d, cfg)


def test_choose_next_rejects_empty():
    with pytest.raises(ValueError):
        choose_next('@', [], euclid_dist(LINE), 'nearest')


def test_package_config_is_consistent():
    st = load_stations(os.path.join(PKG, 'config', 'office_stations.yaml'))
    cfg = load_mission(os.path.join(PKG, 'config', 'mission.yaml'))
    assert validate(cfg, st) == []


def test_layout_world_and_gt_map(tmp_path):
    rows = ['#######',
            '#A...B#',
            '#..@..#',
            '#..o..#',
            '#######']
    lay = Layout(rows, 0.5)
    st = lay.stations()
    assert st['A'] == {'x': -1.0, 'y': 0.5, 'yaw': 0.0}
    assert len(lay.wall_boxes()) == 4          # 위/아래 + 좌/우 기둥
    sdf = tmp_path / 'w.sdf'
    sdf.write_text(build_sdf(lay))
    shapes = parse_shapes(str(sdf))
    assert sum(s['kind'] == 'cylinder' for s in shapes) == 1
    grid = rasterize(shapes, 0.05, 0.0)
    assert grid.shape == (50, 70)              # 3.5 m x 2.5 m
    save_map(grid, str(tmp_path / 'gt.yaml'))
    g2 = load_map(str(tmp_path / 'gt.yaml'))
    assert (g2.state == grid.state).all()
    # 원점은 비어 있고, (0,-0.5) 원기둥 중심은 점유
    assert g2.sample([0.0, 0.0], [0.0, -0.5]).tolist() == [0, 1]


def test_map_compare_perfect_and_shifted(tmp_path):
    rows = ['##########', '#........#', '#...@....#', '#........#', '##########']
    sdf = tmp_path / 'w.sdf'
    sdf.write_text(build_sdf(Layout(rows)))
    gt = rasterize(parse_shapes(str(sdf)), 0.05, 0.25)
    assert evaluate(gt, gt, 0.05)['f1'] == pytest.approx(1.0)
    shifted = rasterize(parse_shapes(str(sdf)), 0.05, 0.25, spawn=(0.2, 0.1, 0.0))
    assert evaluate(shifted, gt, 0.05)['f1'] < 0.8
    dx, dy, _ = search_alignment(shifted, gt, 0.05, (0.0, 0.0))
    assert dx == pytest.approx(0.2, abs=0.051) and dy == pytest.approx(0.1, abs=0.051)


def test_grid_planner_goes_around_wall():
    rows = ['#########',
            '#A..#..B#',
            '#...#...#',
            '#...@...#',
            '#########']
    lay = Layout(rows)
    tmp = os.path.join(os.path.dirname(__file__), '_tmp_world.sdf')
    try:
        with open(tmp, 'w') as f:
            f.write(build_sdf(lay))
        grid = rasterize(parse_shapes(tmp), 0.05, 0.25)
    finally:
        os.remove(tmp)
    st = {k: (v['x'], v['y'], 0.0) for k, v in lay.stations().items()}
    dist, _ = make_dist(GridPlanner(grid, 0.15), st, (0.0, 0.0))
    straight = abs(st['B'][0] - st['A'][0])
    assert dist('A', 'B') > straight + 0.5     # 벽을 돌아가야 하므로 직선보다 길다
