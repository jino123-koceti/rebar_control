#!/usr/bin/env python3
"""L3 — 주행부를 **거리로** 움직인다.

    /drive/step (Float32 mm)  →  그만큼 전진·후진하고 정지한다

`position_control_node` 는 `/cmd_vel` 로 속도만 받는다. 거리를 가려면 바퀴
각도를 보며 속도를 끊어야 하는데, 그 판단을 이 노드가 한다.

## 왜 바퀴 각도를 쓰는가

시간으로 적분하면(속도×시간) 가감속 램프와 슬립이 전부 오차가 된다. 2026-10-04
실측에서 0.03m/s × 1.5s = 45mm 를 명령했는데 바퀴는 42.8mm 만 돌았다 — 램프만으로
5~7% 다. 바퀴 각도는 램프를 자동으로 포함한다.

⚠ **전진 시 두 바퀴의 부호가 반대다** (2026-10-04 실측: 우측 +84°, 좌측 -82°).
  그래서 전진거리는 `(Δ우 - Δ좌)/2 × mm_per_deg` 다. 합으로 쓰면 0 이 나와 안
  움직인 것처럼 보인다. CAN ID 는 `axes.yaml` 의 `drive` 에만 있다.

⚠ 바퀴 각도(멀티턴 각도 읽기)는 `position_control_node` 의 `wheel_angle_poll` 이 켜져 있어야
  온다. 2차년도는 위치 제어(S20) 응답에서만 발행해서 `/cmd_vel` 로 달릴 때는
  각도가 아예 없었다. 표본이 안 오면 **이동을 거부한다** — 없는 것을 0 으로 보면
  거리 제어가 열린 루프가 된다.

## 정밀도는 어느 정도여야 하는가

정지마다 카메라로 **다시 검출**하므로, 주행은 "다음 철근 띠가 스테이지 작업영역에
들어올 만큼" 이면 된다. ±수십 mm 로 충분하고 위치추정도 경로추종도 필요 없다.
그래서 이 노드는 한 축(전진)만 다루고 회전은 직진 유지용으로만 쓴다.

## 토픽

  구독  /drive/step       Float32   mm. + 전진, - 후진
        /drive/abort      Empty     즉시 정지
        /motor_<우>_position  Float32  우측 바퀴 출력축 각도(도).
        /motor_<좌>_position  Float32  ID 는 axes.yaml 의 drive 에서 읽는다
        /safety/state     SafetyState
        /control_mode     String
  발행  /cmd_vel          Twist     속도 명령
        /control_mode_request String  'auto' 요청 / 'release'
        /drive/status     String(JSON)  상태·남은거리·사유
"""

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Empty, Float32, String
from rebar_base_interfaces.msg import SafetyState

from .axis_config import load_drive


class DriveNode(Node):
    def __init__(self):
        super().__init__('drive_node')

        self.cfg = load_drive()
        # 순항 속도. 정격 0.249m/s 의 1/3 쯤 — 철근 위를 가므로 보수적으로 둔다.
        self.declare_parameter('speed_mps', 0.08)
        # 목표 근처에서 기어가는 속도. 램프 때문에 순항으로 가면 넘어간다.
        self.declare_parameter('creep_mps', 0.025)
        self.declare_parameter('approach_mm', 80.0)    # 이 안에서 creep
        self.declare_parameter('tol_mm', 5.0)
        self.declare_parameter('timeout_sec', 90.0)
        # 직진 유지. 좌우 바퀴가 간 거리 차이에 비례해 각속도를 준다.
        # ⚠ 과하면 사행한다. 0 이면 보정하지 않는다 (드리프트가 그대로 남는다).
        self.declare_parameter('straight_gain', 0.004)  # rad/s per mm
        self.declare_parameter('grant_wait_sec', 3.0)
        # 바퀴 각도가 이보다 오래 묵으면 거부·중단한다. 10Hz 로 오므로 0.5초면 넉넉하다
        self.declare_parameter('angle_stale_sec', 0.5)
        # ⚠ 좌우차가 이만큼 벌어지면 **스스로 멈춘다.** 직진 보정의 부호가
        #   틀리면 양의 피드백이 되어 선회로 커지는데, 그걸 사람이 보고 이스탑
        #   누르기 전에 코드가 끊어야 한다 (2026-10-04 에 그렇게 당했다).
        #   실측 정상 좌우차는 전진 700mm 에서 ±0.4mm 였다.
        self.declare_parameter('max_drift_mm', 30.0)
        # ── 헤딩 보정 (2026-11-18) — **다음 주행 하나에서 완만히 조향해 갚는다** ──────────
        #   궤도 미끄럼은 바퀴 엔코더에 안 보인다: 좌우차를 0 으로 지켜도 헤딩이 스텝마다
        #   0.1~0.4° 돌았다 (336L 배근 격자 실측, datasets/drive_test_20261118). 그래서 정지마다
        #   카메라로 잰 헤딩 오차를 `/drive/heading_fix`(Float32, °, + = 반시계/왼쪽으로) 로 받아
        #   다음 스텝의 **좌우차 목표**(= Δθ × heading_base_mm)로 바꾼다.
        #   ⚠ 제자리 선회는 쓰지 않는다 — RC 테스트베드 철근이 스페이서에 얹혀 있어 무너진다
        #     (사용자 2026-11-18). 그래서 갚는 양을 **주행 거리에 비례**로 묶는다 (100mm 당
        #     heading_fix_per100_deg). 못 갚은 나머지는 버린다 — 다음 정지에서 다시 잰다.
        #   목표는 진행률에 비례해 늘린다 (끝에서 다 채운다). 시뮬(scripts/rebar_robot/run_autonomy.py
        #   --fix-mode steer --fix-per100 0.2) 정차 헤딩 평균 1.2° → 0.56°.
        # ⚠ [2026-12-03 리허설] 명령을 보내는데 바퀴가 90초 동안 0mm — 타임아웃까지 서 있었다
        #   (cmd_vel 이 position_control 에 안 닿음). `stall_retry_max` > 0 이면 `stall_check_sec`
        #   동안 `stall_min_mm` 도 못 가면 정지 명령 → `stall_pause_sec` 쉼 → 다시 출발. 그 횟수를
        #   넘기면 중단 (90초를 기다리지 않는다). 0 = 옛 동작.
        self.declare_parameter('stall_retry_max', 0)
        self.declare_parameter('stall_check_sec', 3.0)
        self.declare_parameter('stall_min_mm', 2.0)
        self.declare_parameter('stall_pause_sec', 1.0)
        self.declare_parameter('heading_fix_enable', False)
        self.declare_parameter('heading_fix_per100_deg', 0.2)
        self.declare_parameter('heading_fix_max_deg', 1.0)
        self.declare_parameter('heading_base_mm', 500.0)   # 유효 축거 — ⚠ 실측으로 바꿀 값 (axes.yaml wheel_base_m 0.5)

        g = self.get_parameter
        self.speed = float(g('speed_mps').value)
        self.creep = float(g('creep_mps').value)
        self.approach = float(g('approach_mm').value)
        self.tol = float(g('tol_mm').value)
        self.timeout = float(g('timeout_sec').value)
        self.kstraight = float(g('straight_gain').value)
        self.grant_wait = float(g('grant_wait_sec').value)
        self.stale = float(g('angle_stale_sec').value)
        self.max_drift = float(g('max_drift_mm').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(String, '/control_mode_request', 10)
        self.status_pub = self.create_publisher(String, '/drive/status', 10)

        self.ang = {}            # 'right'/'left' → (각도, 받은 시각)
        if self.cfg:
            for side in ('right', 'left'):
                self.create_subscription(
                    Float32, f"/motor_{self.cfg[side]}_position",
                    (lambda s: (lambda m: self.ang.__setitem__(
                        s, (float(m.data), time.time()))))(side), 20)
        self.safety = None
        self.mode = None
        self.create_subscription(SafetyState, '/safety/state', self._on_safety, 1)
        # ⚠ `/control_mode` 는 **JSON** 이다 (평문 'auto' 가 아니다). 2026-10-04 에
        #   평문으로 비교해 "제어 권한 없음" 으로 매번 멈췄다.
        self.create_subscription(String, '/control_mode', self._on_mode, 10)
        self.create_subscription(Float32, '/drive/step', self._on_step, 10)
        self.create_subscription(Float32, '/drive/heading_fix', self._on_heading_fix, 10)
        self.fix_pending = 0.0   # 다음 스텝에 갚을 헤딩 [deg]
        self.drift_goal = 0.0    # 이번 스텝의 최종 좌우차 목표 [mm]
        self.create_subscription(Empty, '/drive/abort',
                                 lambda m: self._stop('중단 명령'), 10)

        self.moving = False
        self.t_lost = 0.0        # 권한을 마지막으로 쥐고 있던 시각
        self.goal = 0.0          # 목표 거리 mm (부호 있음)
        self.base = None         # 시작 시점의 (우, 좌) 각도
        self.detail = '대기'
        self.rejects = 0
        self.t_start = 0.0

        self.create_timer(0.05, self.tick)
        self.create_timer(0.5, self._publish)
        if not self.cfg:
            self.get_logger().error(
                "axes.yaml 의 drive 제원을 못 읽었다 — 거리 제어를 할 수 없다. "
                "모든 /drive/step 을 거부한다")
        else:
            self.get_logger().info(
                f"주행 노드 시작 — /drive/step 에 mm 를 준다 (+전진). "
                f"순항 {self.speed:.2f}m/s, 접근 {self.approach:.0f}mm 에서 "
                f"{self.creep:.3f}m/s, 허용오차 {self.tol:.0f}mm, "
                f"{self.cfg['mm_per_deg']:.5f}mm/도")

    # ---- 입력 --------------------------------------------------------------
    def _on_safety(self, msg):
        self.safety = msg

    def _on_heading_fix(self, msg):
        v = float(msg.data)
        if math.isfinite(v):
            self.fix_pending = v
            self.get_logger().info(f"헤딩 보정 예약 {v:+.2f}° (다음 주행에서)")

    def _on_step(self, msg):
        if self.moving:
            return self._reject(f'이미 주행 중이다 (남은 {self._left():+.0f}mm)')
        if not self.cfg:
            return self._reject('주행 제원이 없다')
        d = float(msg.data)
        if not math.isfinite(d) or abs(d) < self.tol:
            return self._reject(f'거리가 너무 작거나 값이 아니다 ({d})')
        a = self._angles()
        if a is None:
            return self._reject(
                '바퀴 각도가 없다 — position_control_node 의 wheel_angle_poll 을 확인하라')
        stop = self._safety_stop()
        if stop:
            return self._reject(stop)
        blk = self._dir_blocked(d)
        if blk:
            return self._reject(f'{blk} — 그 방향으로 출발하지 않는다')
        self._blk_t = None
        self.goal = d
        self.base = a
        # 헤딩 보정 — 이번 스텝에서 갚을 양 (거리 비례 상한), 예약은 소비한다
        g = self.get_parameter
        fix, self.fix_pending = self.fix_pending, 0.0
        self.drift_goal = 0.0
        if bool(g('heading_fix_enable').value) and fix:
            cap = min(float(g('heading_fix_max_deg').value),
                      float(g('heading_fix_per100_deg').value) * abs(d) / 100.0)
            use = max(-cap, min(cap, fix))
            self.drift_goal = math.radians(use) * float(g('heading_base_mm').value)
            self.get_logger().info(
                f"헤딩 보정 {use:+.2f}° (요청 {fix:+.2f}°, 상한 {cap:.2f}°) → 좌우차 목표 {self.drift_goal:+.1f}mm")
        self.moving = True
        self.t_start = self.t_lost = time.time()
        self._prog, self._retries, self._pause_until = None, 0, None   # 정체 재시도 상태
        self.detail = f'주행 시작 {d:+.0f}mm'
        self._request('auto')
        self.get_logger().info(f"주행 시작 — {d:+.0f}mm")

    # ---- 상태 --------------------------------------------------------------
    def _angles(self):
        """(우, 좌) 각도. 하나라도 없거나 묵었으면 None."""
        now = time.time()
        out = []
        for side in ('right', 'left'):
            v = self.ang.get(side)
            if v is None or now - v[1] > self.stale:
                return None
            out.append(v[0])
        return tuple(out)

    def _moved(self):
        """지금까지 간 거리 mm (부호 있음). 각도가 없으면 None.

        ⚠ 전진 시 우측 +, 좌측 - 다 — **차를 2로 나눈다.**
        """
        a = self._angles()
        if a is None or self.base is None:
            return None
        dr, dl = a[0] - self.base[0], a[1] - self.base[1]
        return (dr - dl) / 2.0 * self.cfg['mm_per_deg']

    def _drift(self):
        """좌우가 간 거리 차이 mm. + 면 우측이 더 갔다 (왼쪽으로 휜다)."""
        a = self._angles()
        if a is None or self.base is None:
            return 0.0
        dr, dl = a[0] - self.base[0], -(a[1] - self.base[1])
        return (dr - dl) * self.cfg['mm_per_deg']

    def _dir_blocked(self, sign):
        """가려는 방향이 안전 계층(deck_edge 포함)에 막혀 있으면 사유, 아니면 None."""
        s = self.safety
        if s is None:
            return None
        if sign > 0 and getattr(s, 'block_forward', False):
            return f"전진 차단 ({getattr(s, 'reason', '') or '안전 계층'})"
        if sign < 0 and getattr(s, 'block_backward', False):
            return f"후진 차단 ({getattr(s, 'reason', '') or '안전 계층'})"
        return None

    def _drift_target(self):
        """이번 스텝의 좌우차 목표 [mm] — 진행률에 비례해 늘린다 (끝에서 drift_goal)."""
        if not self.drift_goal:
            return 0.0
        m = self._moved()
        if m is None or not self.goal:
            return 0.0
        # ⚠ [2026-11-18] **감속(접근) 구간 전에 다 채우고 그 뒤로는 늘리지 않는다.** 끝에서 목표를
        #   늘리면 저속·정지 직전에 회전 명령이 커지고, 오른쪽 모터(0x141)가 정지 뒤에 더 도는
        #   것과 겹쳐 좌우차가 목표의 6배(+22mm, 목표 +3.5)까지 갔다 (장비 1회).
        span = max(abs(self.goal) - self.approach, 0.5 * abs(self.goal))
        return self.drift_goal * min(1.0, abs(m) / span + 0.1)

    def _left(self):
        m = self._moved()
        return 0.0 if m is None else self.goal - m

    def _safety_stop(self):
        s = self.safety
        if s is None:
            return None               # 안전 노드가 없으면 막지 않는다 (stage_node 와 같다)
        if s.estop:
            return '비상정지'
        if s.stop_switch:
            return 'STOP 스위치'
        if s.inputs_stale:
            return '안전 입력이 묵었다'
        return None

    def _on_mode(self, msg):
        try:
            self.mode = (json.loads(msg.data) or {}).get('mode')
        except ValueError:
            pass

    def _request(self, what):
        # 요청 형식은 "<노드이름> <무엇>" 이다 (중재기가 소유자를 기록한다)
        self.mode_pub.publish(String(data=f"drive_node {what}"))

    def _stall_guard(self):
        """바퀴가 안 움직이면 정지 → 쉼 → 재출발 (`stall_retry_max`). True 면 이번 tick 은 끝."""
        g = self.get_parameter
        mx = int(g('stall_retry_max').value)
        if mx <= 0:
            return False
        now = time.time()
        m = self._moved() or 0.0
        pu = getattr(self, '_pause_until', None)
        if pu is not None:
            if now < pu:
                self.cmd_pub.publish(Twist())
                return True
            self._pause_until = None
            self._prog = None
        pr = getattr(self, '_prog', None)
        if pr is None or abs(m - pr[1]) >= float(g('stall_min_mm').value):
            self._prog = (now, m)
            return False
        if now - pr[0] <= float(g('stall_check_sec').value):
            return False
        n = getattr(self, '_retries', 0)
        if n >= mx:
            self.rejects += 1
            self._stop(f"정체 — 재시도 {n}회 뒤에도 바퀴가 안 움직인다 "
                       f"({g('stall_check_sec').value:.0f}초에 {abs(m - pr[1]):.1f}mm)")
            return True
        self._retries = n + 1
        self.get_logger().warning(
            f"주행 정체 — {g('stall_check_sec').value:.0f}초 동안 {abs(m - pr[1]):.1f}mm. "
            f"정지 후 다시 출발 ({self._retries}/{mx})")
        for _ in range(3):
            self.cmd_pub.publish(Twist())
        self._pause_until = now + float(g('stall_pause_sec').value)
        self.detail = f'정체 — 재출발 대기 ({self._retries}/{mx})'
        return True

    def _granted(self):
        # 중재기가 없으면(모드를 못 받으면) 막지 않는다 — stage_node 와 같다
        return self.mode is None or self.mode == 'auto'

    # ---- 진행 --------------------------------------------------------------
    def _reject(self, why):
        self.rejects += 1
        self.detail = f'거부: {why}'
        self.get_logger().error(f"거부 — {why}")
        self._publish()

    def _stop(self, why):
        if self.moving:
            m = self._moved()
            self.get_logger().info(
                f"주행 종료 — {why}"
                + ('' if m is None else f" (간 거리 {m:+.1f}mm)"))
        self.moving = False
        self.base = None
        self.detail = why
        for _ in range(3):            # 정지는 확실하게 — 한 번은 놓칠 수 있다
            self.cmd_pub.publish(Twist())
        self._request('release')
        self._publish()

    def tick(self):
        if not self.moving:
            return
        stop = self._safety_stop()
        if stop:
            self.rejects += 1
            return self._stop(f'안전 — {stop}')
        if time.time() - self.t_start > self.timeout:
            self.rejects += 1
            return self._stop(f'타임아웃 {self.timeout:.0f}s')
        # ⚠⚠ **잃은 지 얼마나 됐는가로 본다** (이동 시작 시점이 아니다).
        #   `stage_node` 와 같은 중재기 토큰을 쓰는데, 복귀가 끝나면서 그쪽이
        #   권한을 반납하면 중재기가 manual 로 돌아간다 — 재요청으로 50ms 뒤
        #   되찾는데도 "시작 뒤 grant_wait 지났다" 로 즉시 중단됐다
        #   (2026-10-04 복귀 중 주행을 겹치자 374mm 남기고 죽었다).
        if not self._granted():
            self._prog = None
            self._request('auto')
            if time.time() - self.t_lost < self.grant_wait:
                self.cmd_pub.publish(Twist())
                return
            self.rejects += 1
            return self._stop(f'제어 권한 없음 (모드 {self.mode})')
        self.t_lost = time.time()              # 쥐고 있는 동안 계속 갱신
        # ⚠ **하트비트가 필요하다.** 중재기는 재요청이 끊기면 권한을 회수한다 —
        #   2026-10-04 에 시작할 때만 요청해서 200mm 중 167mm 에서 manual 로
        #   돌아가 멈췄다. `stage_node` 도 매 tick 재요청한다.
        self._request('auto')

        dr = self._drift() - self._drift_target()
        if self.max_drift > 0 and abs(dr) > self.max_drift:
            self.rejects += 1
            return self._stop(
                f'좌우차 {dr:+.1f}mm 가 한계 {self.max_drift:.0f}mm 를 넘었다 — '
                f'직진이 깨졌다 (보정 부호나 바퀴 슬립을 보라)')
        left = self._left()
        if self._moved() is None:
            self.rejects += 1
            return self._stop('바퀴 각도가 묵었다 — 거리를 알 수 없어 멈춘다')
        if abs(left) <= self.tol:
            return self._stop('목표 도달')

        # ⚠⚠ [2026-11-18] **가는 방향이 막히면 회전도 보내지 않고, 1초 넘게 막히면 끝낸다.**
        #   position_control 은 막힌 방향의 직진 속도만 0 으로 자른다 — 회전 명령은 통과해
        #   제자리 선회가 될 수 있다 (테스트베드 철근이 무너진다). 그리고 이 노드가 막힌 줄 모르고
        #   90초 타임아웃까지 기다렸다 (작은 테스트베드에서 deck_edge 전·후진 차단, 3회).
        blk = self._dir_blocked(left)
        if blk:
            self._prog = None
            self.cmd_pub.publish(Twist())
            if getattr(self, '_blk_t', None) is None:
                self._blk_t = time.time()
            if time.time() - self._blk_t > 1.0:
                self.rejects += 1
                return self._stop(f'막힘 — {blk}')
            self.detail = f'막힘 대기 — {blk}'
            return
        self._blk_t = None
        if self._stall_guard():
            return
        v = self.speed if abs(left) > self.approach else self.creep
        v = math.copysign(v, left)
        # 직진 유지 — 많이 간 쪽을 늦춘다.
        # ⚠⚠ **전진·후진에서 부호가 같다.** 방향각 변화는
        #   θ ≈ (오른쪽 이동거리 - 왼쪽 이동거리) / 축거 로 진행 방향과 무관하다.
        #   2026-10-04 에 후진에서 부호를 뒤집어 놓았더니 **양의 피드백**이 되어
        #   장비가 선회했다 (사람이 이스탑으로 멈췄다). 전진 두 번은 멀쩡했으니
        #   전진만 시험하면 드러나지 않는다.
        w = -self.kstraight * (self._drift() - self._drift_target())
        w = max(-self.cfg['max_angular_radps'], min(self.cfg['max_angular_radps'], w))
        _ = dr                                 # 위에서 이미 한계를 봤다
        t = Twist()
        t.linear.x = max(-self.cfg['max_linear_mps'],
                         min(self.cfg['max_linear_mps'], v))
        t.angular.z = float(w)
        self.cmd_pub.publish(t)
        self.detail = (f'주행 중 — 남은 {left:+.0f}mm, '
                       f'{t.linear.x:+.3f}m/s, 좌우차 {self._drift():+.1f}mm')

    # ---- 발행 --------------------------------------------------------------
    def _publish(self):
        m = self._moved()
        self.status_pub.publish(String(data=json.dumps({
            'moving': self.moving,
            'goal_mm': round(self.goal, 1) if self.moving else None,
            'moved_mm': None if m is None else round(m, 1),
            'left_mm': round(self._left(), 1) if self.moving else None,
            'drift_mm': round(self._drift(), 1) if self.moving else None,
            'angles_ok': self._angles() is not None,
            'rejects': self.rejects,
            'detail': self.detail,
        }, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DriveNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node._stop('노드 종료')
                time.sleep(0.1)
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
