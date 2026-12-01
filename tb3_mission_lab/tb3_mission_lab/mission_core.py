"""배달 미션의 '두뇌' — ROS 없이도 동작하는 순수 파이썬 로직.

  * 주문 처리 순서 결정 (fixed / nearest / priority / best)
  * 가상 배터리 모델과 충전 복귀 판단
  * 미션 전체 시뮬레이션(예상 이동거리) — 실제 주행 결과와 비교용

ROS 노드(delivery_node.py)는 여기의 함수에 'Nav2 플래너가 계산한 경로 길이'를
거리 함수(dist)로 넘겨 사용하고, 단위 테스트(test/test_mission_core.py)는
직선거리(유클리드)를 넘겨 로직만 검증한다.
"""
from dataclasses import dataclass, field
import itertools
import math

import yaml

STRATEGIES = ('fixed', 'nearest', 'priority', 'best')


@dataclass
class Order:
    id: int
    station: str
    priority: int = 2          # 1 = 긴급, 2 = 보통, 3 = 여유
    label: str = ''


@dataclass
class BatteryConfig:
    capacity_m: float = 40.0   # 완충 시 주행 가능 거리 [m]
    reserve_ratio: float = 0.2  # 이 비율 이하로는 절대 내려가지 않게 계획
    charge_time_s: float = 10.0


@dataclass
class MissionConfig:
    name: str = 'mission'
    dock: str = 'H'
    strategy: str = 'nearest'
    return_to_dock: bool = True
    goal_timeout_s: float = 120.0
    max_retries: int = 1
    dwell_time_s: float = 2.0
    start: tuple = (0.0, 0.0, 0.0)
    battery: BatteryConfig = field(default_factory=BatteryConfig)
    orders: list = field(default_factory=list)
    station_names: dict = field(default_factory=dict)


def load_stations(path):
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    st = data.get('stations', data)
    return {str(k): (float(v['x']), float(v['y']), float(v.get('yaw', 0.0)))
            for k, v in st.items()}


def load_mission(path):
    with open(path, 'r', encoding='utf-8') as f:
        m = (yaml.safe_load(f) or {}).get('mission', {})
    b = m.get('battery', {}) or {}
    s = m.get('start', {}) or {}
    cfg = MissionConfig(
        name=m.get('name', 'mission'),
        dock=str(m.get('dock', 'H')),
        strategy=m.get('strategy', 'nearest'),
        return_to_dock=bool(m.get('return_to_dock', True)),
        goal_timeout_s=float(m.get('goal_timeout_s', 120.0)),
        max_retries=int(m.get('max_retries', 1)),
        dwell_time_s=float(m.get('dwell_time_s', 2.0)),
        start=(float(s.get('x', 0.0)), float(s.get('y', 0.0)), float(s.get('yaw', 0.0))),
        battery=BatteryConfig(float(b.get('capacity_m', 40.0)),
                              float(b.get('reserve_ratio', 0.2)),
                              float(b.get('charge_time_s', 10.0))),
        orders=[Order(int(o['id']), str(o['station']), int(o.get('priority', 2)),
                      str(o.get('label', ''))) for o in m.get('orders', [])],
        station_names={str(k): str(v) for k, v in (m.get('station_names', {}) or {}).items()},
    )
    if cfg.strategy not in STRATEGIES:
        raise ValueError(f'strategy 는 {STRATEGIES} 중 하나여야 합니다: {cfg.strategy}')
    return cfg


def validate(cfg, stations):
    """미션이 참조하는 거점이 모두 있는지 확인. 문제 목록을 반환."""
    problems = []
    if cfg.dock not in stations:
        problems.append(f"충전 거점(dock) '{cfg.dock}'가 stations 에 없습니다.")
    for o in cfg.orders:
        if o.station not in stations:
            problems.append(f"주문 {o.id}: 거점 '{o.station}'가 stations 에 없습니다.")
    return problems


def euclid_dist(stations, start_xy=(0.0, 0.0)):
    """직선거리 함수 생성. 키 '@' = 시작점."""
    pts = {k: (v[0], v[1]) for k, v in stations.items()}
    pts['@'] = tuple(start_xy[:2])

    def dist(a, b):
        (x1, y1), (x2, y2) = pts[a], pts[b]
        return math.hypot(x2 - x1, y2 - y1)
    return dist


def route_length(start, seq, dist, end=None):
    total, cur = 0.0, start
    for s in seq:
        total += dist(cur, s)
        cur = s
    if end is not None:
        total += dist(cur, end)
    return total


def choose_next(current, pending, dist, strategy, end=None, max_exact=8):
    """대기 중인 주문(pending: list[Order]) 중 다음에 처리할 주문의 인덱스."""
    if not pending:
        raise ValueError('pending 이 비었습니다.')
    if strategy == 'fixed':
        return 0
    if strategy == 'nearest':
        return min(range(len(pending)), key=lambda i: (dist(current, pending[i].station), i))
    if strategy == 'priority':
        top = min(o.priority for o in pending)
        cand = [i for i, o in enumerate(pending) if o.priority == top]
        return min(cand, key=lambda i: (dist(current, pending[i].station), i))
    if strategy == 'best':
        if len(pending) > max_exact:      # n! 폭발 방지 → 근사(nearest)
            return choose_next(current, pending, dist, 'nearest')
        best_i, best_len = 0, math.inf
        for perm in itertools.permutations(range(len(pending))):
            L = route_length(current, [pending[i].station for i in perm], dist, end)
            if L < best_len - 1e-9:
                best_i, best_len = perm[0], L
        return best_i
    raise ValueError(f'알 수 없는 strategy: {strategy}')


def plan_sequence(start, orders, dist, strategy, end=None):
    pending, seq, cur = list(orders), [], start
    while pending:
        o = pending.pop(choose_next(cur, pending, dist, strategy, end))
        seq.append(o)
        cur = o.station
    return seq


class Battery:
    def __init__(self, cfg: BatteryConfig):
        self.cfg = cfg
        self.remaining_m = cfg.capacity_m

    @property
    def percent(self):
        return 100.0 * self.remaining_m / self.cfg.capacity_m

    def consume(self, meters):
        self.remaining_m = max(0.0, self.remaining_m - max(0.0, meters))

    def recharge(self):
        self.remaining_m = self.cfg.capacity_m

    def can_go(self, d_to_next, d_next_to_dock):
        """다음 거점에 갔다가 충전소로 돌아와도 예비량(reserve)이 남는가?"""
        reserve = self.cfg.reserve_ratio * self.cfg.capacity_m
        return self.remaining_m - d_to_next - d_next_to_dock >= reserve


def simulate(start, orders, dist, cfg: MissionConfig):
    """미션 전체를 거리 함수로 '머릿속 시뮬레이션'. 실제 주행 전 예상치 계산용.

    반환: (legs, total_m)  legs = [(from, to, meters, kind)]  kind = 'deliver' | 'charge' | 'home'
    """
    bat = Battery(cfg.battery)
    pending, legs, cur = list(orders), [], start
    end = cfg.dock if cfg.return_to_dock else None
    while pending:
        i = choose_next(cur, pending, dist, cfg.strategy, end)
        o = pending[i]
        d1, d2 = dist(cur, o.station), dist(o.station, cfg.dock)
        if not bat.can_go(d1, d2):
            if cur == cfg.dock:
                raise RuntimeError(f"거점 {o.station} 은(는) 완충 상태로도 왕복할 수 없습니다 "
                                   f"(필요 {d1 + d2:.1f} m). capacity_m 을 늘리세요.")
            dd = dist(cur, cfg.dock)
            legs.append((cur, cfg.dock, dd, 'charge'))
            bat.consume(dd)
            bat.recharge()
            cur = cfg.dock
            continue                       # 충전소에서 다시 다음 주문 선택
        pending.pop(i)
        legs.append((cur, o.station, d1, 'deliver'))
        bat.consume(d1)
        cur = o.station
    if cfg.return_to_dock and cur != cfg.dock:
        legs.append((cur, cfg.dock, dist(cur, cfg.dock), 'home'))
    return legs, sum(leg[2] for leg in legs)
