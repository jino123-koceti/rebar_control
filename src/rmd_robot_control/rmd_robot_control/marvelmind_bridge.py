#!/usr/bin/env python3
"""L5 — Marvelmind 실내측위 브릿지. 비컨 좌표를 **믿을 수 있는 형태로** 넘긴다.

    /hedgehog_pos_ang  ─▶  flags 검사 · 끊김 감시 · 좌표 변환  ─▶  /marvelmind/pose

## 왜 업스트림 토픽을 그대로 쓰지 않나

**세 가지가 그대로 쓰면 틀린다.**

### ① `flags` 비트 0 을 안 보면 "맵 원점으로 순간이동" 이 된다

업스트림 `marvelmind_hedge.c` 를 읽어 확정한 것 (2026-11-30):

      flags 비트 0  좌표 사용 불가   `flags |= (1<<0); // coordiantes not available`
      flags 비트 1  타임스탬프가 ms  (유효성과 **무관**)

노트북 셋업에서 관측된 `flags` 2 와 3 은 각각 **유효**(비트1만) 와
**무효**(비트1+비트0) 다. 그런데 무효일 때 좌표가 비워지지 않는다 —

      int32_t avg_x=0, avg_y=0, avg_z=0;      // 함수 머리의 초기값
      ...
      position->x=avg_x; position->y=avg_y;   // 무효여도 그대로 대입

즉 **끊김이 (0, 0, 0) 으로 들어온다.** 지오펜스에서 (0,0) 은 영역 안일 수도
밖일 수도 있고, 어느 쪽이든 장비가 틀린 판정을 자신 있게 내린다. 그래서
여기서 **버린다.**

### ② 끊김은 "메시지가 안 오는 것" 으로만 보인다

업스트림 노드는 **새 데이터가 올 때만** 발행한다
(`if (this->hedgeReceiveCheck())`). 묵은 값을 재발행하지 않으므로 소비자가
"마지막 수신 뒤 얼마나 지났나" 를 직접 세야 한다. 초음파 TOF 라 사람·장비가
가리면 끊기는 것이 **정상 동작**이고, 그때 제어가 묵은 좌표를 쓰면 안 된다.

### ③ 단위와 프레임이 다르다

비컨은 **m · 맵 프레임**, 이 저장소는 **mm · 작업 좌표**(정준 좌표계)다.
변환은 `marvelmind_frame.Frame` 하나로 모았다 (3자유도 강체).

⚠ **Z 는 쓰지 않는다.** 노트북 측정에서 정지 상태인데도 Z 가 0.03~0.70m 로
  흔들렸다 — 고정 비컨이 전부 비슷한 높이(0.67~0.98m)라 수직 기하가 거의
  평면이어서다. 2D 판정에는 X·Y 만 쓴다.

## 이 노드가 하지 않는 것

**포즈를 보정하지 않는다.** `coverage_map` 의 `(ru, rv)` 를 건드리는 것은
별도 결정이다 (게인·거부 조건·격자 정렬과의 우선순위). 여기는 "믿을 수 있는
좌표와 그 신선도" 까지만 책임진다. 그래서 측위 수단이 바뀌어도 소비자 쪽은
안 바뀐다.

발행  /marvelmind/pose    PointStamped  (x=U, y=V, z=0) mm · 작업 좌표.
                                        **유효할 때만** 나온다
      /marvelmind/status  String(JSON)  {ok, age_s, rate_hz, flags, n_*, xy_mm, raw_m}
구독  /hedgehog_pos_ang   HedgePositionAngle (marvelmind_ros2)
"""
import json
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String

try:
    from .marvelmind_frame import Frame
except ImportError:                      # 스크립트로 직접 돌릴 때
    from rmd_robot_control.marvelmind_frame import Frame

# `flags` 비트 0 — 좌표 사용 불가. 출처는 업스트림 `marvelmind_hedge.c`.
FLAG_NO_COORD = 1 << 0


class MarvelmindBridge(Node):
    def __init__(self):
        super().__init__('marvelmind_bridge')

        # 이만큼 새 좌표가 없으면 '끊김' 으로 본다. 실측 갱신률 8Hz(125ms)
        #   이므로 0.6초는 약 5회 연속 결측이다. 너무 짧으면 한 번 가린 것에
        #   끊김이라 하고, 너무 길면 묵은 좌표를 믿는 창이 길어진다.
        self.declare_parameter('stale_sec', 0.6)
        # 변환 파일. '' = data/marvelmind_frame.yaml
        self.declare_parameter('frame_file', '')
        # 변환이 없을 때 그대로(맵 mm) 낼 것인가. **기본은 안 낸다** —
        #   변환 안 된 좌표를 작업 좌표로 착각하면 영역 판정이 통째로 틀린다.
        #   변환을 맞추는 중(짝 수집)에만 켠다.
        self.declare_parameter('publish_untransformed', False)
        # 같은 좌표가 이만큼 연속으로 똑같으면 '멈춘 값' 으로 본다.
        #   ⚠ 0 이면 검사하지 않는다. 노트북 측정에서 **정지 10초간 74개
        #   샘플이 mm 까지 동일**했다 — 즉 정지 중 같은 값이 계속 오는 것은
        #   정상이다. 그래서 기본을 끈다. 주행 중 멈춘 값을 잡고 싶을 때만
        #   켜고, 그때도 '끊김' 과는 다른 항목으로 보고한다.
        self.declare_parameter('frozen_warn_n', 0)

        g = self.get_parameter
        self.stale = float(g('stale_sec').value)
        self.raw_ok = bool(g('publish_untransformed').value)
        self.frozen_n = int(g('frozen_warn_n').value)
        ff = str(g('frame_file').value or '') or None

        try:
            self.frame = Frame.load(ff)
        except Exception as e:
            self.get_logger().error(f'변환 파일을 못 읽었다 — {e}')
            self.frame = None
        if self.frame is None:
            self.get_logger().warning(
                '맵→작업 변환이 없다 — 좌표를 발행하지 않는다 '
                '(`publish_untransformed:=true` 로 맵 mm 를 그대로 볼 수 있다). '
                '변환은 `tools/calib/fit_marvelmind_frame.py` 로 맞춘다')
        else:
            self.get_logger().info(f'맵→작업 변환 {self.frame}')
            for w in self.frame.warnings():
                self.get_logger().warning(f'   ⚠ {w}')

        self.t_last = 0.0        # 마지막 **유효** 수신 시각
        self.t_msg = 0.0         # 마지막 수신(유효 불문) 시각
        self.n_ok = 0
        self.n_bad = 0           # flags 로 버린 수
        self.last_raw = None     # (x_m, y_m)
        self.last_uv = None      # (U, V) mm
        self.last_flags = None
        self.same = 0            # 같은 좌표 연속 횟수
        self.dt = []             # 최근 간격 (갱신률 추정)
        self._warned_stale = False

        self.pub = self.create_publisher(PointStamped, '/marvelmind/pose', 10)
        self.pub_st = self.create_publisher(String, '/marvelmind/status', 10)

        # ⚠ **BEST_EFFORT 로 받는다.** 업스트림은 기본(RELIABLE)으로 내지만,
        #   측위는 최신값만 쓸모 있고 밀린 샘플을 재전송받을 이유가 없다.
        #   이 저장소는 큰 샘플에서 RELIABLE 때문에 수신이 통째로 막힌 전력이
        #   있어(카메라) 측위에서는 같은 함정을 피한다.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        try:
            from marvelmind_ros2_msgs.msg import HedgePositionAngle
        except ImportError as e:
            # 패키지가 없으면 **조용히 죽지 않는다** — 왜 안 도는지 알려준다.
            self.get_logger().error(
                f'marvelmind_ros2_msgs 가 없다 ({e}) — '
                f'`colcon build --packages-select marvelmind_ros2_msgs '
                f'marvelmind_ros2` 먼저')
            raise
        self.create_subscription(HedgePositionAngle, '/hedgehog_pos_ang',
                                 self._on_pos, qos)
        self.create_timer(0.5, self._tick)
        self.get_logger().info(
            f'Marvelmind 브릿지 시작 — 끊김 판정 {self.stale:.2f}s · '
            f'flags 비트0(좌표 불가) 거부')

    # ---- 수신 ----
    def _on_pos(self, m):
        now = time.time()
        if self.t_msg:
            self.dt.append(now - self.t_msg)
            del self.dt[:-20]
        self.t_msg = now
        self.last_flags = int(m.flags)

        if int(m.flags) & FLAG_NO_COORD:
            # ⚠ 이때 x/y/z 는 (0,0,0) 이다 — 절대 통과시키지 않는다.
            self.n_bad += 1
            return

        raw = (float(m.x_m), float(m.y_m))
        self.same = (self.same + 1) if raw == self.last_raw else 0
        self.last_raw = raw
        self.n_ok += 1
        self.t_last = now
        if self._warned_stale:
            self.get_logger().info('측위 복구')
            self._warned_stale = False

        if self.frame is not None:
            self.last_uv = self.frame.apply(*raw)
        elif self.raw_ok:
            # 변환 없이 맵 mm 그대로. 짝 수집 중에만 쓴다.
            self.last_uv = (raw[0] * 1000.0, raw[1] * 1000.0)
        else:
            self.last_uv = None
            return

        p = PointStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        # ⚠ 프레임 이름을 'map' 으로 쓰지 않는다 — 이 좌표는 **작업 좌표**다.
        #   TF 트리에 올릴 때 Marvelmind 맵 프레임과 혼동되면 안 된다.
        p.header.frame_id = 'work' if self.frame is not None else 'mm_map'
        p.point.x, p.point.y = self.last_uv
        p.point.z = 0.0          # Z 는 쓰지 않는다 (모듈 문서 참고)
        self.pub.publish(p)

    # ---- 감시 ----
    def _age(self):
        return (time.time() - self.t_last) if self.t_last else None

    def _rate(self):
        if len(self.dt) < 2:
            return None
        s = sum(self.dt)
        return (len(self.dt) / s) if s > 0 else None

    def _tick(self):
        age = self._age()
        ok = (age is not None) and (age <= self.stale)
        if not ok and not self._warned_stale and self.t_last:
            self.get_logger().warning(
                f'측위 끊김 — 유효 좌표가 {age:.1f}초째 없다 '
                f'(버린 샘플 {self.n_bad}개). 초음파가 가린 것이 가장 흔하다')
            self._warned_stale = True
        if self.frozen_n and self.same >= self.frozen_n:
            self.get_logger().warning(
                f'같은 좌표가 {self.same}회 연속이다 — 멈춘 값일 수 있다')
        self.pub_st.publish(String(data=json.dumps({
            'ok': bool(ok),
            'age_s': None if age is None else round(age, 2),
            'rate_hz': None if self._rate() is None else round(self._rate(), 1),
            'flags': self.last_flags,
            'n_ok': self.n_ok,
            'n_dropped': self.n_bad,
            'same_n': self.same,
            'frame': None if self.frame is None else {
                'theta_deg': round(self.frame.theta, 3),
                'tx_mm': round(self.frame.tx, 1),
                'ty_mm': round(self.frame.ty, 1),
                'rms_mm': self.frame.rms_mm,
            },
            'raw_m': None if self.last_raw is None else
                     [round(v, 4) for v in self.last_raw],
            'uv_mm': None if self.last_uv is None else
                     [round(v, 1) for v in self.last_uv],
        }, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    try:
        n = MarvelmindBridge()
    except ImportError:
        rclpy.shutdown()
        raise SystemExit(1)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
