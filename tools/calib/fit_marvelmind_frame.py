#!/usr/bin/env python3
"""Marvelmind 맵 좌표 ↔ 작업 좌표 변환을 **장비를 몰면서** 맞춘다.

    python3 tools/calib/fit_marvelmind_frame.py            # 띄워 두고 토픽으로 조작
    python3 tools/calib/fit_marvelmind_frame.py --dry       # 저장하지 않는다

조작은 **토픽**이다 (`work_area` 티칭과 같은 방식). 현장에서 사람은 리모콘을
들고 장비 옆에 있고 노트북 앞에 없다 — 키보드 입력을 요구하면 두 사람이 필요하다.

    ros2 topic pub --once /mm_frame/cmd std_msgs/String "{data: 'pair'}"   # 지금 자리를 짝으로
    ros2 topic pub --once /mm_frame/cmd std_msgs/String "{data: 'fit'}"    # 적합 + 저장
    ros2 topic pub --once /mm_frame/cmd std_msgs/String "{data: 'drop'}"   # 마지막 짝 취소
    ros2 topic pub --once /mm_frame/cmd std_msgs/String "{data: 'clear'}"  # 전부 버리기
    ros2 topic pub --once /mm_frame/cmd std_msgs/String "{data: 'show'}"   # 지금 상태

## 짝을 어디서 가져오나

    맵 좌표 (m)   `/marvelmind/status` 의 `raw_m`      ← marvelmind_bridge
    작업 좌표(mm) `/autonomy/status` 의 `pose.u/.v`    ← drive_autonomy_node

⚠ **두 노드가 다 떠 있어야 한다.** 브릿지는 변환이 없어도 `raw_m` 은 보고하니
  (변환 전에도 짝을 모을 수 있다) `publish_untransformed` 를 켤 필요는 없다.

## 어떻게 몰아야 하나

⚠⚠ **같은 자리에서 여러 번 찍으면 안 된다.** 회전각이 정해지지 않는다
  (`Frame.fit` 이 거부한다). 두 축으로 벌어진 짝이 필요하다 —

    1. 지금 자리에서 `pair`
    2. 직선 주행으로 1m 이상 가서 `pair`
    3. 횡이동으로 1m 이상 옮겨서 `pair`
    4. 가능하면 네 번째 자리에서 한 번 더 (3개까지는 잔차가 검증이 안 된다)
    5. `fit`

⚠ 작업 좌표는 **호밍 원점 기준 누적 포즈**다. 중간에 재호밍하면 그 전에 모은
  짝은 무효다 — `clear` 하고 다시 시작할 것.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', 'src', 'rmd_robot_control'))

import rclpy                                            # noqa: E402
from rclpy.node import Node                             # noqa: E402
from std_msgs.msg import String                         # noqa: E402

from rmd_robot_control.marvelmind_frame import Frame     # noqa: E402


class Fitter(Node):
    def __init__(self, dry=False, path=None):
        super().__init__('fit_marvelmind_frame')
        self.dry = dry
        self.path = path
        self.pairs = []
        self.raw = None          # (x_m, y_m)
        self.pose = None         # (u_mm, v_mm)
        self.mm_ok = False
        self.create_subscription(String, '/marvelmind/status', self._on_mm, 10)
        self.create_subscription(String, '/autonomy/status', self._on_auto, 10)
        self.create_subscription(String, '/mm_frame/cmd', self._on_cmd, 10)
        self.create_timer(3.0, self._hint)
        print(__doc__)
        self.get_logger().info('짝 수집 시작 — `/mm_frame/cmd` 로 조작')

    # ---- 입력 ----
    def _on_mm(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.raw = tuple(d['raw_m']) if d.get('raw_m') else None
        self.mm_ok = bool(d.get('ok'))

    def _on_auto(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        p = d.get('pose') or {}
        if 'u' in p and 'v' in p:
            self.pose = (float(p['u']), float(p['v']))

    def _hint(self):
        """무엇이 모자란지 주기적으로 말해 준다 — 현장에서 조용히 막히지 않게."""
        miss = []
        if self.raw is None:
            miss.append('/marvelmind/status 의 raw_m (브릿지가 떴나)')
        if self.pose is None:
            miss.append('/autonomy/status 의 pose (drive_autonomy_node 가 떴나)')
        if miss:
            self.get_logger().warning('기다리는 중 — ' + ' · '.join(miss))

    # ---- 명령 ----
    def _on_cmd(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == 'pair':
            self._pair()
        elif cmd == 'fit':
            self._fit()
        elif cmd == 'drop':
            if self.pairs:
                p = self.pairs.pop()
                self.get_logger().warning(f'마지막 짝 취소 — {p}')
            else:
                self.get_logger().warning('취소할 짝이 없다')
        elif cmd == 'clear':
            self.pairs = []
            self.get_logger().warning('짝 전부 버렸다')
        elif cmd == 'show':
            self._show()
        else:
            self.get_logger().warning(
                f"모르는 명령 '{cmd}' — pair|fit|drop|clear|show")

    def _pair(self):
        if self.raw is None or self.pose is None:
            return self.get_logger().error(
                '짝을 못 만든다 — 맵 좌표나 작업 좌표가 아직 없다 (위 경고 참고)')
        if not self.mm_ok:
            # ⚠ 막지는 않는다. 다만 끊긴 좌표로 짝을 만들면 변환이 통째로
            #   틀어지므로 **반드시 알린다.**
            self.get_logger().error(
                '★ 측위가 끊긴 상태다 (ok=false) — 이 짝은 쓰지 말 것. '
                '초음파 가림을 치우고 `drop` 후 다시')
        p = (self.raw[0], self.raw[1], self.pose[0], self.pose[1])
        # 바로 앞 짝과 너무 가까우면 알린다 (회전각이 안 정해지는 원인 1위)
        if self.pairs:
            q = self.pairs[-1]
            d = math.hypot((p[0] - q[0]) * 1000.0, (p[1] - q[1]) * 1000.0)
            if d < 300.0:
                self.get_logger().warning(
                    f'직전 짝과 {d:.0f}mm 밖에 안 떨어졌다 — '
                    f'1m 이상 벌리는 것이 좋다')
        self.pairs.append(p)
        self.get_logger().info(
            f'짝 {len(self.pairs)}: 맵 ({p[0]:+.3f}, {p[1]:+.3f})m  ←→  '
            f'작업 ({p[2]:+.0f}, {p[3]:+.0f})mm')

    def _show(self):
        self.get_logger().info(
            f'짝 {len(self.pairs)}개 · 맵 {self.raw} (ok={self.mm_ok}) · '
            f'작업 {self.pose}')
        for i, p in enumerate(self.pairs, 1):
            self.get_logger().info(
                f'   {i}: ({p[0]:+.3f}, {p[1]:+.3f})m → '
                f'({p[2]:+.0f}, {p[3]:+.0f})mm')

    def _fit(self):
        try:
            f = Frame.fit(self.pairs)
        except ValueError as e:
            return self.get_logger().error(f'적합 실패 — {e}')
        self.get_logger().warning(f'적합 결과 {f}')
        for w in f.warnings():
            self.get_logger().warning(f'   ⚠ {w}')
        # 짝별 잔차를 보여 준다 — 한 짝이 나쁘면 그것만 빼야 한다
        for i, p in enumerate(self.pairs, 1):
            u, v = f.apply(p[0], p[1])
            self.get_logger().info(
                f'   짝 {i} 잔차 {math.hypot(u - p[2], v - p[3]):6.1f}mm')
        if self.dry:
            return self.get_logger().warning('--dry — 저장하지 않는다')
        try:
            path = f.save(self.path)
            self.get_logger().warning(f'저장: {path}')
            self.get_logger().warning(
                '★ 브릿지를 다시 띄워야 적용된다 (변환은 기동 때 읽는다)')
        except Exception as e:
            self.get_logger().error(f'저장 실패 — {e}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry', action='store_true', help='적합만 하고 저장 안 함')
    ap.add_argument('--out', default=None, help='저장 경로 (기본 data/marvelmind_frame.yaml)')
    a = ap.parse_args()
    rclpy.init()
    n = Fitter(dry=a.dry, path=a.out)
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
