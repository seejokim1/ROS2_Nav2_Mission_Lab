"""사무실 배달 로봇 미션 노드 (ROS 2 Jazzy + Nav2 Simple Commander).

my_tb3_nav/patrol_node.py(고정 순서 순찰)를 확장한 버전:
  1) 거점·주문을 YAML 파일에서 읽는다 (코드 수정 없이 미션 변경)
  2) Nav2 플래너(getPath)로 '실제 경로 길이'를 구해 주문 순서를 정한다 (전략 4가지)
  3) 가상 배터리: 다음 배달 후 충전소까지 못 돌아올 것 같으면 먼저 충전하러 간다
  4) 제한시간(시뮬레이션 시간 기준) 초과/실패 시 코스트맵을 비우고 재시도, 그래도 안 되면 건너뜀
  5) 주행 중 새 주문을 토픽으로 받는다:  ros2 topic pub --once /delivery_order std_msgs/String "{data: 'B:1'}"
  6) 결과를 CSV(구간별 결과 + 주행 궤적)로 저장 → plot_report 로 분석

실행 (nav.launch.py 로 Gazebo·Nav2·RViz 를 띄운 뒤 새 터미널):
  ros2 run tb3_mission_lab delivery_node --ros-args -p use_sim_time:=true -p strategy:=nearest
"""
import csv
import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from std_msgs.msg import String

from .mission_core import (Battery, Order, choose_next, load_mission, load_stations,
                           simulate, validate, STRATEGIES)


def make_pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    yaw = math.radians(yaw_deg)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def path_length(path):
    if path is None or not path.poses:
        return None
    pts = [(ps.pose.position.x, ps.pose.position.y) for ps in path.poses]
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


class DeliveryMission:
    def __init__(self):
        self.nav = BasicNavigator(node_name='delivery_mission')
        n = self.nav
        share = get_package_share_directory('tb3_mission_lab')
        n.declare_parameter('mission_file', os.path.join(share, 'config', 'mission.yaml'))
        n.declare_parameter('stations_file', os.path.join(share, 'config', 'office_stations.yaml'))
        n.declare_parameter('strategy', '')           # 비우면 mission.yaml 값 사용
        n.declare_parameter('report_dir', os.path.expanduser('~/mission_reports'))

        self.cfg = load_mission(n.get_parameter('mission_file').value)
        self.stations = load_stations(n.get_parameter('stations_file').value)
        strat = n.get_parameter('strategy').value
        if strat:
            if strat not in STRATEGIES:
                raise ValueError(f'strategy 는 {STRATEGIES} 중 하나')
            self.cfg.strategy = strat
        problems = validate(self.cfg, self.stations)
        if problems:
            raise ValueError('미션 설정 오류:\n  ' + '\n  '.join(problems))

        self.report_dir = n.get_parameter('report_dir').value
        os.makedirs(self.report_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.base = os.path.join(self.report_dir, f'{self.cfg.name}_{self.cfg.strategy}_{stamp}')

        self.battery = Battery(self.cfg.battery)
        self._dist_cache = {}
        self.trace = []            # (sim_t, x, y)  — odom 기준 궤적
        self._last_xy = None
        self.odom_m = 0.0          # 누적 실제 주행거리 (odom)
        self.pending = list(self.cfg.orders)
        self._next_id = max([o.id for o in self.pending] + [0]) + 1
        n.create_subscription(Odometry, 'odom', self._on_odom, 10)
        n.create_subscription(String, 'delivery_order', self._on_order, 10)

    # ---------- 콜백 (BasicNavigator 가 spin 할 때 호출됨) ----------
    def _on_odom(self, msg):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if self._last_xy is not None:
            d = math.hypot(x - self._last_xy[0], y - self._last_xy[1])
            if d < 1.0:                    # 순간이동(리셋) 값은 무시
                self.odom_m += d
        self._last_xy = (x, y)
        t = self.nav.get_clock().now().nanoseconds * 1e-9
        if not self.trace or t - self.trace[-1][0] >= 0.2:
            self.trace.append((t, x, y))

    def _on_order(self, msg):
        """'B' 또는 'B:1'(거점:우선순위) 형식의 새 주문."""
        txt = msg.data.strip()
        st, _, pr = txt.partition(':')
        st = st.strip().upper()
        if st not in self.stations:
            self.log(f'[주문 거부] 알 수 없는 거점: {txt}')
            return
        o = Order(self._next_id, st, int(pr) if pr.strip().isdigit() else 2, '실시간 주문')
        self._next_id += 1
        self.pending.append(o)
        self.log(f'[새 주문] #{o.id} → {self.name(st)} (우선순위 {o.priority}), 대기 {len(self.pending)}건')

    # ---------- 유틸 ----------
    def log(self, text):
        self.nav.get_logger().info(text)

    def name(self, key):
        return f"{key}({self.cfg.station_names.get(key, key)})" if key != '@' else '시작점'

    def xyyaw(self, key):
        return self.cfg.start if key == '@' else self.stations[key]

    def sim_now(self):
        return self.nav.get_clock().now().nanoseconds * 1e-9

    def sim_sleep(self, sec):
        t0 = self.sim_now()
        while rclpy.ok() and self.sim_now() - t0 < sec:
            rclpy.spin_once(self.nav, timeout_sec=0.05)

    def dist(self, a, b):
        """Nav2 플래너 경로 길이 (실패하면 직선거리). 결과는 캐시."""
        if a == b:
            return 0.0
        key = tuple(sorted((a, b)))
        if key not in self._dist_cache:
            (x1, y1, _), (x2, y2, _) = self.xyyaw(a), self.xyyaw(b)
            L = path_length(self.nav.getPath(make_pose(self.nav, x1, y1, 0.0),
                                             make_pose(self.nav, x2, y2, 0.0), use_start=True))
            if L is None:
                L = math.hypot(x2 - x1, y2 - y1)
                self.log(f'  (경고) {a}→{b} 경로 계산 실패 — 직선거리 {L:.2f} m 사용')
            self._dist_cache[key] = L
        return self._dist_cache[key]

    # ---------- 한 구간 주행 ----------
    def drive_to(self, key):
        x, y, yaw = self.xyyaw(key)
        tries, result, t_used = 0, None, 0.0
        odom0 = self.odom_m
        while tries <= self.cfg.max_retries:
            if tries > 0:
                self.log(f'  ↻ 재시도 {tries}/{self.cfg.max_retries}: 코스트맵 초기화')
                self.nav.clearAllCostmaps()
                self.sim_sleep(1.0)
            self.nav.goToPose(make_pose(self.nav, x, y, yaw))
            last_print, nav_t = -1e9, 0.0
            while not self.nav.isTaskComplete():
                fb = self.nav.getFeedback()
                if fb:
                    nav_t = Duration.from_msg(fb.navigation_time).nanoseconds * 1e-9
                    if nav_t - last_print >= 5.0:
                        last_print = nav_t
                        self.log(f'    → {self.name(key)} 남은 {fb.distance_remaining:5.2f} m | '
                                 f'sim {nav_t:5.1f} s | 복구 {fb.number_of_recoveries}회')
                    if nav_t > self.cfg.goal_timeout_s:
                        self.log(f'  ⏱ 제한시간 {self.cfg.goal_timeout_s:.0f} s 초과 → 취소')
                        self.nav.cancelTask()
                        break
                time.sleep(0.1)
            # 취소 직후에는 결과가 들어올 때까지 잠깐 기다린다
            while not self.nav.isTaskComplete():
                time.sleep(0.05)
            result = self.nav.getResult()
            t_used += nav_t
            if result == TaskResult.SUCCEEDED:
                break
            tries += 1
        driven = self.odom_m - odom0
        self.battery.consume(driven)
        return result, tries, t_used, driven

    # ---------- 미션 ----------
    def run(self):
        sx, sy, syaw = self.cfg.start
        self.nav.setInitialPose(make_pose(self.nav, sx, sy, syaw))
        self.log('Nav2 활성화 대기 중...')
        self.nav.waitUntilNav2Active()

        self.log(f'경로 길이 표 계산 중 (전략: {self.cfg.strategy}) ...')
        legs, total = simulate('@', self.pending, self.dist, self.cfg)
        self.log(f'[예상 계획] 총 {total:.1f} m')
        for i, (a, b, d, kind) in enumerate(legs, 1):
            tag = {'deliver': '배달', 'charge': '충전', 'home': '복귀'}[kind]
            self.log(f'   {i:2d}. [{tag}] {self.name(a)} → {self.name(b)}  {d:5.2f} m')

        rows, cur, seq = [], '@', 0
        t_mission0 = self.sim_now()
        end = self.cfg.dock if self.cfg.return_to_dock else None
        try:
            while self.pending and rclpy.ok():
                i = choose_next(cur, self.pending, self.dist, self.cfg.strategy, end)
                o = self.pending[i]
                d_go = self.dist(cur, o.station)
                d_back = self.dist(o.station, self.cfg.dock)
                if not self.battery.can_go(d_go, d_back):
                    if cur == self.cfg.dock:
                        self.log(f'[건너뜀] #{o.id} {self.name(o.station)}: 완충해도 왕복 불가')
                        self.pending.pop(i)
                        continue
                    self.log(f'🔋 배터리 {self.battery.percent:.0f}% → 충전소로 이동')
                    seq += 1
                    rows.append(self._leg(seq, None, cur, self.cfg.dock, 'charge'))
                    cur = self.cfg.dock
                    self.sim_sleep(self.cfg.battery.charge_time_s)
                    self.battery.recharge()
                    self.log('🔋 충전 완료 100%')
                    continue
                self.pending.pop(i)
                seq += 1
                self.log(f'[{seq}] 주문 #{o.id} "{o.label}" → {self.name(o.station)} '
                         f'(우선순위 {o.priority}, 남은 주문 {len(self.pending)})')
                row = self._leg(seq, o, cur, o.station, 'deliver')
                rows.append(row)
                if row['result'] == 'SUCCEEDED':
                    cur = o.station
                    self.sim_sleep(self.cfg.dwell_time_s)
                else:
                    cur = self._nearest_known()   # 실패 시 현재 위치를 모름 → 가까운 거점으로 가정
            if self.cfg.return_to_dock and cur != self.cfg.dock and rclpy.ok():
                seq += 1
                rows.append(self._leg(seq, None, cur, self.cfg.dock, 'home'))
        except KeyboardInterrupt:
            self.log('사용자 중단 → 현재 주행 취소')
            self.nav.cancelTask()
        finally:
            self._save(rows, self.sim_now() - t_mission0, total)

    def _leg(self, seq, order, a, b, kind):
        planned = self.dist(a, b)
        result, tries, t_used, driven = self.drive_to(b)
        res = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.CANCELED: 'TIMEOUT',
               TaskResult.FAILED: 'FAILED'}.get(result, 'UNKNOWN')
        self.log(f'    {"✅" if res == "SUCCEEDED" else "❌"} {res}  계획 {planned:.2f} m / '
                 f'실제 {driven:.2f} m / {t_used:.1f} s / 배터리 {self.battery.percent:.0f}%')
        return dict(seq=seq, kind=kind, order_id=order.id if order else '',
                    label=order.label if order else '', priority=order.priority if order else '',
                    from_st=a, to_st=b, x=self.xyyaw(b)[0], y=self.xyyaw(b)[1],
                    planned_m=round(planned, 3), driven_m=round(driven, 3),
                    sim_time_s=round(t_used, 2), result=res, retries=tries,
                    battery_pct=round(self.battery.percent, 1))

    def _nearest_known(self):
        if self._last_xy is None:
            return '@'
        x, y = self._last_xy
        return min(self.stations,
                   key=lambda k: math.hypot(self.stations[k][0] - x, self.stations[k][1] - y))

    def _save(self, rows, mission_t, planned_total):
        if rows:
            with open(self.base + '_legs.csv', 'w', newline='', encoding='utf-8') as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
        with open(self.base + '_trace.csv', 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y'])
            w.writerows([(round(t, 3), round(x, 3), round(y, 3)) for t, x, y in self.trace])
        ok = sum(r['result'] == 'SUCCEEDED' and r['kind'] == 'deliver' for r in rows)
        nd = sum(r['kind'] == 'deliver' for r in rows)
        self.log('=' * 60)
        self.log(f'미션 종료 [{self.cfg.strategy}]  배달 성공 {ok}/{nd}  '
                 f'총 주행 {self.odom_m:.1f} m (예상 {planned_total:.1f} m)  sim 시간 {mission_t:.1f} s')
        self.log(f'결과 저장: {self.base}_legs.csv , _trace.csv')
        self.log('분석: ros2 run tb3_mission_lab plot_report ' + self.base + '_legs.csv')


def main():
    rclpy.init()
    mission = DeliveryMission()
    try:
        mission.run()
    finally:
        mission.nav.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
