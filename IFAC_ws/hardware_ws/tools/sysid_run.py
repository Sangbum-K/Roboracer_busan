#!/usr/bin/env python3
"""공터에서 차량 물리를 측정하는 반자동 주행 시퀀스.

  python3 sysid_run.py plan  --vmax 2          # 필요한 공간만 계산 (ROS 불필요)
  python3 sysid_run.py run static tape accel   # 순서대로 실행 + rosbag 기록
  python3 sysid_run.py run accel --vmax 2      # 앞쪽 허용 길이 기본 15 m

bringup(f1tenth_stack bringup_launch.py)만 띄운 상태에서 쓴다. control_node 와
같이 켜면 안 된다 (같은 토픽에 쓰므로 시작을 거부한다).

조작
  버튼 5  수동 <-> 자율. 수동으로 출발점에 세운 뒤 자율로 바꾼다.
  버튼 0  (--deadman) 누르고 있는 동안만 움직인다. 떼면 제동하고 그 동작은 중단.
  버튼 4  E-stop. 언제나 우선한다.

자동 제동 조건: 버튼 뗌, joy/odom 두절, 수동 전환, E-stop, 남은 거리 부족,
시간 초과. 거리는 odom 기준이라 바퀴가 미끄러지면 틀린다 -> 공간은 넉넉히.
이 프로세스가 강제 종료되면 제동이 아니라 VESC 타임아웃에 맡겨진다. 차 옆에
사람이 있어야 한다.
"""
import argparse
import json
import math
import signal
import subprocess
import sys
import time
from pathlib import Path

RATE = 40.0
STALE = 0.25            # s, joy/odom 두절 판정
STEER_LIMIT = 0.33      # rad, 플래닝/컨트롤과 같은 한계
DIST_FACTOR = 1.3       # odom 거리 오차 여유
WHEELBASE = 0.33
ORDER = ['static', 'tape', 'accel', 'steer', 'circle']
TOPICS = ['/scan', '/odom', '/pf/pose/odom', '/sensors/imu/raw', '/sensors/imu',
          '/sensors/core', '/ackermann_cmd', '/autonomy/ackermann_cmd', '/teleop',
          '/estop_cmd', '/safety/emergency_stop', '/joy', '/commands/motor/speed',
          '/commands/motor/current', '/commands/motor/brake',
          '/commands/servo/position', '/tf', '/tf_static']


def steps_up_to(vmax):
    """0.5 m/s 부터 0.5 간격으로 vmax 까지. 한 번에 최고속도로 가지 않는다."""
    vals = [0.5 * i for i in range(1, int(vmax / 0.5 + 1e-6) + 1)]
    if not vals or vals[-1] < vmax - 1e-6:
        vals.append(vmax)
    return vals


def build(names, a):
    """동작 목록. speed(t) 는 목표속도, steer(t) 는 조향각. straight 는 거리 제한 적용."""
    out = []

    def add(name, dur, speed, steer, straight=True, hold=None):
        out.append(dict(name=name, dur=dur, speed=speed, steer=steer,
                        straight=straight, hold=hold))

    def ramp(v, rate=1.0):
        return lambda t: min(v, rate * t)

    for n in names:
        if n == 'static':
            add('static', 5.0, lambda t: 0.0, lambda t: 0.0)
        elif n == 'tape':
            v = min(1.0, a.vmax)
            for i in range(3):
                add(f'tape_{v:.1f}_{i + 1}', a.tape / v + v, ramp(v), lambda t: 0.0)
        elif n == 'accel':
            for v in [x for x in steps_up_to(a.vmax) if x >= a.vmin - 1e-6]:
                # 계단 입력: 가속 한계와 구동 지연을 본다. 목표의 95 % 에
                # 닿고 hold 초 뒤 급제동. 모터가 세도 거리가 늘지 않는다.
                add(f'accel_{v:.1f}', v / 1.0 + 1.0, lambda t, v=v: v,
                    lambda t: 0.0, hold=0.5)
        elif n == 'steer':
            v = min(1.0, a.vmax)
            for d in (0.10, -0.10, 0.20, -0.20):
                add(f'steer_{d:+.2f}', v + 2.5, ramp(v),
                    lambda t, d=d, t0=v + 1.0: d if t >= t0 else 0.0)
        elif n == 'circle':
            # 횡가속 8 m/s^2 이상은 어차피 미끄러지므로 거기서 멈춘다
            vc = min(a.vmax, math.sqrt(8.0 * WHEELBASE / math.tan(a.steer)))
            for d in (a.steer, -a.steer):
                # 0.5 m/s 로 시작해 0.15 m/s^2 로 천천히 올려 준정상 상태를 유지
                add(f'circle_{d:+.2f}', max(0.0, vc - 0.5) / 0.15 + 3.0,
                    lambda t: min(vc, 0.5 + 0.15 * t), lambda t, d=d: d,
                    straight=False)
    return out


def stop_dist(v, decel):
    return v * v / (2.0 * decel) + 0.15 * v     # 0.15 s 반응 지연


def travel(m, a):
    """직선 동작의 예상 이동거리(제동 포함)."""
    v = x = t = 0.0
    dt = 0.01
    reached = None
    while t < m['dur']:
        v = min(m['speed'](t), v + a.accel * dt)
        if m['hold'] is not None and v >= 0.95 * m['speed'](t):
            reached = t if reached is None else reached
            if t - reached >= m['hold']:
                break
        x += v * dt
        t += dt
    return x + stop_dist(v, a.decel)


def show_plan(moves, a):
    print(f'vmax {a.vmax} m/s, 허용 길이 {a.length} m, '
          f'가속 가정 {a.accel} / 제동 가정 {a.decel} m/s^2')
    ok = True
    for m in moves:
        if m['straight']:
            need = travel(m, a) * DIST_FACTOR
            bad = need > a.length
            ok = ok and not bad
            print(f"  {m['name']:<14} 앞으로 {need:4.1f} m" +
                  ('   <- 허용 길이 초과, 도중에 자동 제동됨' if bad else ''))
        else:
            r = WHEELBASE / math.tan(abs(m['steer'](0.0)))
            print(f"  {m['name']:<14} 반경 {r:.1f} m 원, 사방 {2 * r + 1.5:.1f} m, "
                  f"횡가속 최대 {m['speed'](m['dur']) ** 2 / r:.1f} m/s^2")
    return ok


def run(moves, a):
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import Imu, Joy
    from std_msgs.msg import Bool

    class Runner(Node):
        def __init__(self):
            super().__init__('sysid_run')
            self.pub = self.create_publisher(
                AckermannDriveStamped, '/autonomy/ackermann_cmd', 10)
            self.t = {}
            self.held = self.estop = False
            self.v = self.dist = 0.0
            self.xy = None
            self.imu = None
            self.create_subscription(Joy, '/joy', self.on_joy, 10)
            self.create_subscription(Odometry, '/odom', self.on_odom, 10)
            self.create_subscription(Imu, '/sensors/imu/raw', self.on_imu, 10)
            self.create_subscription(Bool, '/safety/emergency_stop', self.on_estop, 10)
            self.create_subscription(AckermannDriveStamped, '/teleop',
                                     lambda m: self.mark('teleop'), 10)

        def mark(self, k):
            self.t[k] = time.monotonic()

        def age(self, k):
            return time.monotonic() - self.t.get(k, -1e9)

        def on_joy(self, m):
            self.mark('joy')
            self.held = len(m.buttons) > a.deadman and m.buttons[a.deadman] == 1

        def on_odom(self, m):
            now = time.monotonic()
            v = m.twist.twist.linear.x
            if self.age('odom') < STALE:
                self.dist += abs(v) * (now - self.t['odom'])
            self.v = v
            self.xy = (m.pose.pose.position.x, m.pose.pose.position.y)
            self.t['odom'] = now

        def on_imu(self, m):
            self.mark('imu')
            g = m.linear_acceleration
            self.imu = (g.x, g.y, g.z, m.angular_velocity.z)

        def on_estop(self, m):
            self.mark('estop')
            self.estop = m.data

        def fault(self):
            """움직이면 안 되는 이유. 없으면 None."""
            if self.age('joy') > STALE:
                return '조이스틱 신호 두절'
            if self.age('odom') > STALE:
                return 'odom 두절'
            if self.age('estop') > 0.5:
                return 'teleop 노드 두절'
            if self.estop:
                return 'E-stop'
            if self.age('teleop') < 0.3:
                return '수동 모드 (버튼 5로 자율 전환)'
            return None

        def send(self, speed, steer, acc=0.0):
            m = AckermannDriveStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.drive.speed = float(max(0.0, min(a.vmax, speed)))
            m.drive.steering_angle = float(max(-STEER_LIMIT, min(STEER_LIMIT, steer)))
            m.drive.acceleration = float(acc)
            self.pub.publish(m)

        def tick(self):
            """한 주기 동안 콜백을 처리한다."""
            end = time.monotonic() + 1.0 / RATE
            while (left := end - time.monotonic()) > 0:
                rclpy.spin_once(self, timeout_sec=left)

        def brake(self, steer=0.0, timeout=8.0):
            """정지할 때까지 0 명령. 완전히 선 뒤 0.5 s 더 보낸다."""
            t0 = time.monotonic()
            still = None
            while time.monotonic() - t0 < timeout:
                self.send(0.0, steer, -5.0)
                self.tick()
                if self.age('odom') < STALE and abs(self.v) < 0.03:
                    still = still or time.monotonic()
                    if time.monotonic() - still > 0.5:
                        return True
                else:
                    still = None
            return False

        def wait_start(self, name):
            """버튼을 한 번 뗐다가 새로 눌러야 시작한다."""
            last = None
            released = False
            while True:
                self.send(0.0, 0.0, -5.0)
                self.tick()
                why = self.fault()
                if why is None and not self.held:
                    released = True
                if why:
                    released = False
                msg = why or f'준비됨. 버튼 {a.deadman}을 누르고 있으면 출발'
                if msg != last:
                    print(f'[{name}] {msg}', flush=True)
                    last = msg
                if why is None and released and self.held and abs(self.v) < 0.05:
                    return

        def execute(self, m):
            self.dist = 0.0
            start = self.xy
            peak = 0.0
            lo, hi = [1e9] * 4, [-1e9] * 4
            end = 'done'
            r = None if m['straight'] else WHEELBASE / math.tan(abs(m['steer'](0.0)))
            t0 = time.monotonic()
            reached = None
            while (t := time.monotonic() - t0) < m['dur']:
                if m['hold'] is not None and self.v >= 0.95 * m['speed'](t):
                    reached = t if reached is None else reached
                if reached is not None and t - reached >= m['hold']:
                    break
                why = self.fault() or (
                    None if self.held or m['name'] == 'static' else '버튼 뗌')
                if why is None and m['straight']:
                    used = (self.dist + stop_dist(abs(self.v), a.decel)) * DIST_FACTOR
                    if used > a.length:
                        why = '거리 한계'
                if why is None and r is not None:
                    if math.dist(start, self.xy) > 2 * r + 1.0:
                        why = '원 이탈 (미끄러짐)'
                if why:
                    end = why
                    break
                self.send(m['speed'](t), m['steer'](t))
                self.tick()
                peak = max(peak, abs(self.v))
                if self.imu:
                    lo = [min(x, y) for x, y in zip(lo, self.imu)]
                    hi = [max(x, y) for x, y in zip(hi, self.imu)]
            v_brake, d_brake, t_brake = abs(self.v), self.dist, time.monotonic()
            stopped = self.brake(m['steer'](m['dur']) if r else 0.0)
            res = dict(name=m['name'], end=end, stopped=stopped,
                       time_to_speed=reached and round(reached, 3),
                       wall_time=time.time(), v_peak_odom=round(peak, 3),
                       v_at_brake=round(v_brake, 3), dist_odom=round(self.dist, 3),
                       brake_dist_odom=round(self.dist - d_brake, 3),
                       brake_time=round(time.monotonic() - t_brake - 0.5, 2))
            if self.imu:
                res['imu_raw_min_ax_ay_az_wz'] = [round(x, 3) for x in lo]
                res['imu_raw_max_ax_ay_az_wz'] = [round(x, 3) for x in hi]
            return res

    # rosbag/2026-12-26/2026-12-26_21-03-49/ : 폴더 자체가 백이고 결과도 같이 둔다
    now = time.localtime()
    out = (Path(a.out).expanduser() / time.strftime('%Y-%m-%d', now)
           / time.strftime('%Y-%m-%d_%H-%M-%S', now))
    log = out.with_suffix('.log')       # 백 폴더는 rosbag2 가 만들어야 해서 밖에 쓴다
    # Ctrl-C 가 rclpy 컨텍스트를 먼저 닫으면 제동 명령을 못 보낸다 -> 직접 처리
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Runner()
    rec = None
    results = []

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    try:
        for _ in range(int(2 * RATE)):
            node.tick()
        others = [i.node_name for i in
                  node.get_publishers_info_by_topic('/autonomy/ackermann_cmd')
                  if i.node_name != 'sysid_run']
        names = [n for n in node.get_node_names() if n in
                 ('ackermann_to_vesc_node', 'vesc_driver_node', 'ackermann_mux',
                  'joy_toggle_teleop', 'joy')]
        dup = sorted({n for n in names if names.count(n) > 1})
        if others or dup:
            sys.exit(f'중단: 다른 자율 명령 노드 {others}, 중복 노드 {dup}')
        if node.age('odom') > 1 or node.age('joy') > 1:
            sys.exit('중단: /odom 또는 /joy 가 없음. bringup 과 조이스틱을 확인할 것')
        out.parent.mkdir(parents=True, exist_ok=True)
        rec = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', str(out), *TOPICS],
            # stdin 을 넘기면 rosbag2 의 키보드 입력이 터미널을 가로채 input() 이 죽는다
            stdin=subprocess.DEVNULL,
            stdout=open(log, 'w'), stderr=subprocess.STDOUT,
            start_new_session=True)
        for _ in range(int(2 * RATE)):
            node.tick()
        if rec.poll() is not None:
            sys.exit(f'중단: rosbag 기록 실패, {log} 확인')
        for m in moves:
            node.wait_start(m['name'])
            print(f"[{m['name']}] 출발", flush=True)
            res = node.execute(m)
            if m['name'].startswith('tape') and res['end'] == 'done' and not a.no_input:
                try:
                    s = input(f"  odom {res['dist_odom']} m. 줄자 실측 거리(m), 모르면 엔터: ")
                    res['dist_tape'] = float(s)
                    if not 0.7 < res['dist_tape'] / res['dist_odom'] < 1.4:
                        print('  ! odom 과 차이가 크다. 다시 재 볼 것 (단위는 m)')
                except (ValueError, EOFError):
                    pass
            results.append(res)
            print('  ' + json.dumps(res, ensure_ascii=False), flush=True)
            (out / 'results.json').write_text(
                json.dumps(results, ensure_ascii=False, indent=1))
        ratio = [r['dist_tape'] / r['dist_odom'] for r in results
                 if r.get('dist_tape') and r['dist_odom'] > 0]
        if ratio:
            k = sum(ratio) / len(ratio)
            print(f'줄자/odom = {k:.4f} -> 새 speed_to_erpm_gain = 현재값 / {k:.4f}')
    except KeyboardInterrupt:
        print('\n중단 요청 -> 제동', flush=True)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.brake()
    finally:
        if rec and rec.poll() is None:
            rec.send_signal(signal.SIGINT)
            try:
                rec.wait(10)
            except subprocess.TimeoutExpired:
                rec.terminate()
        node.destroy_node()
        rclpy.try_shutdown()
        if out.exists():
            if log.exists():
                log.rename(out / 'record.log')
            print(f'저장: {out}')


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['plan', 'run'])
    p.add_argument('moves', nargs='*', help=f'{ORDER} (생략하면 전부)')
    p.add_argument('--vmax', type=float, default=1.0, help='최고 속도 m/s (기본 1.0)')
    p.add_argument('--vmin', type=float, default=0.5,
                   help='accel 시작 속도 m/s (낮은 단계 건너뛰기)')
    p.add_argument('--length', type=float, default=15.0, help='앞쪽 허용 길이 m (기본 15)')
    p.add_argument('--tape', type=float, default=5.0, help='줄자 직진 거리 m')
    p.add_argument('--decel', type=float, default=1.2, help='제동 감속 가정 m/s^2')
    p.add_argument('--accel', type=float, default=3.0,
                   help='가속 가정 m/s^2 (plan 거리 계산용)')
    p.add_argument('--steer', type=float, default=0.25,
                   help=f'circle 조향각 rad (기본 0.25, 최대 {STEER_LIMIT})')
    p.add_argument('--deadman', type=int, default=0, help='누르고 있을 버튼 번호')
    p.add_argument('--out', default=str(Path(__file__).resolve().parents[2] / 'rosbag'),
                   help='저장 폴더 (기본 IFAC_ws/rosbag/날짜/날짜_시각)')
    p.add_argument('--no-input', action='store_true', help='줄자 값을 묻지 않음')
    a = p.parse_args()
    bad = [m for m in a.moves if m not in ORDER]
    if bad:
        p.error(f'모르는 동작 {bad}')
    if not 0.3 <= a.vmax <= 7.0 or a.decel <= 0 or a.accel <= 0 or a.length <= 0 or a.tape <= 0:
        p.error('vmax 는 0.3~7.0, accel/decel/length/tape 는 양수')
    if not 0 < a.vmin <= a.vmax:
        p.error('vmin 은 0 보다 크고 vmax 이하')
    if not 0.05 <= a.steer <= STEER_LIMIT:
        p.error(f'steer 는 0.05~{STEER_LIMIT}')
    if a.deadman in (4, 5):
        p.error('버튼 4, 5 는 E-stop / 모드 전환용')
    moves = build(a.moves or ORDER, a)
    show_plan(moves, a)
    if a.mode == 'run':
        run(moves, a)


if __name__ == '__main__':
    main()
