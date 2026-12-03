#!/usr/bin/env python3
"""L4 — 결속 지점 하나를 끝까지 수행하는 시퀀스.

    자세 선택 → Z 확보 → XY 후퇴 → 회전 → XY 이동 → Z 하강 → 결속건 → Z 상승

**Z 와 결속건은 기본이 꺼짐이다.** 목표에 z 가 없으면 Z 단계를 건너뛰고 XY·자세만
한다 (2026-10-04 까지 실장비로 검증된 범위). `gun_enabled` 도 기본 False 다 —
되돌릴 수 없는 동작이라 켜는 것이 명시적 결정이어야 한다.

⚠ 후퇴 목표는 창 **경계에서 `transit_pad_mm` 안쪽**이다. 경계에 붙여 놓고 돌리면
여유가 0 이고, 자세 사이 범위는 표본 몇 점으로 가늠한 것이라 그 사이에 더 나쁜
각도가 있을 수 있다 (실측 셋 다 양 끝보다 나빴다).

`stage_node` 는 "축을 목표까지 어떻게 보내나" 만 안다. 이 노드는 그 위에서
**순서**를 정한다 (YEAR3_ARCHITECTURE.md §4 L4). 축도 CAN 도 직접 건드리지
않는다 — `/stage/*` 로만 명령한다.

## 왜 "선택 → 회전 → 이동" 이 아니라 네 단계인가

**회전은 중간 자세를 지나간다.** 1번에서 3번으로 가면 12시와 2번을 지나므로,
회전을 시작하기 전에 XY 가 *지나가는 자세 전부의 교집합* 안에 있어야 한다.
그래서 **후퇴**가 한 단계 들어간다:

    PRECHECK → (Z_CLEAR) → RETRACT → ROTATE → MOVE_XY → (Z_DOWN → FIRE → Z_UP)

**Z 는 회전·이동보다 먼저 올린다.** 건이 내려간 채로 돌리거나 옮기면 철근을
긁는다. 작업영역 검사(`envelope`)에는 X·Y 만 있어서 이것은 코드가 지켜야 한다.

이게 빠지면 회전 도중에 프레임을 친다. 2026-10-03 에 12시의 X 상한(361.0mm)을
안 재고 3번(383.2)을 최악으로 쓰던 동안 그 여유가 22mm 과했다.

## 자세는 왜 상위가 지정할 수 있나

캘리브레이션 모델은 **같은 교차점을 자세마다 다른 스테이지 좌표로** 내놓는다
(자세 오프셋 최대 122mm). 그러니 좌표를 계산한 쪽 — 모델을 가진 상위 — 만이
어느 자세의 좌표인지 안다. `/tying/goal_pose` 가 그 통로다. 지정이 없으면
아래 사분면 규칙으로 직접 고른다 (손으로 한 점 보낼 때의 경로다).

지정이 없으면 **지금 자세로 닿는지 먼저 본다** — 닿으면 바꾸지 않고, 못 닿으면
닿는 자세 중 회전이 가장 짧은 쪽으로 바꾼다 (사용자 지정 규칙, 2026-10-04).
자세 변경이 20초가 넘기 때문이다.

⚠ `axes.yaml` 의 `stage.pose_select`(사분면 규칙)는 **더 쓰지 않는다.** 점마다
독립으로 자세를 정해서 1→4→1 같은 왕복 회전이 생겼다. 설정은 남겨 두었다 —
지웠다가 "왜 없앴는지" 를 잃는 쪽이 더 나쁘다.

## 토픽

  구독  /tying/goal     geometry_msgs/Point  결속 지점 mm. z 는 결속 깊이
                                             (NaN 이면 `z_tie_mm`, 그것도 NaN 이면 Z 생략)
        /tying/goal_pose std_msgs/Int32      쓸 자세. 목표보다 **먼저** 와야 한다.
                                             없으면 사분면 규칙으로 직접 고른다
        /tying/abort    std_msgs/Empty       즉시 중단
        /stage/status   String(JSON)         현재 mm·자세·이동 여부
        /safety/state   SafetyState          비상정지·STOP
  발행  /stage/goal     geometry_msgs/Point  XY·Z 이동
        /motor_0/vel    std_msgs/Float32     결속건 (Pololu, `gun_enabled` 일 때만)
        /stage/yaw_pose std_msgs/Int32       자세 회전
        /stage/stop     std_msgs/Empty       중단 전파
        /tying/status   String(JSON)         단계·목표·사유

## 실패는 전부 거부다

호밍 안 됨 / 자세 판별 실패(자세 사이) / 목표가 선택 자세로 안 닿음 / 단계
타임아웃 — 모두 멈추고 사유를 남긴다. 추정해서 움직이지 않는다. yaw 는 끝
리미트가 없고 상부축에는 기구 끝단 보호가 없다.
"""

import json
import math
import time
from enum import Enum

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Float32, Int32, String
from rebar_base_interfaces.msg import SafetyState

from .axis_config import (envelope_violation, load_envelope, load_pose_id,
                          pose_label, transit_window)

NAN = float('nan')


class Step(Enum):
    IDLE = 'idle'
    PRECHECK = 'precheck'
    Z_CLEAR = 'z_clear'        # Z 를 안전높이로 (회전·이동 전)
    RETRACT = 'retract'        # XY 를 회전 안전창 안으로
    ROTATE = 'rotate'          # yaw 를 목표 자세로
    FINE_YAW = 'fine_yaw'      # 자세 안에서 건각 미세 조정 (배근 대각, /tying/goal_gun)
    MOVE_XY = 'move_xy'        # 결속 지점으로
    Z_DOWN = 'z_down'          # 결속 깊이로 하강
    FIRE = 'fire'              # 결속건 작동
    Z_UP = 'z_up'              # 안전높이로 복귀
    DONE = 'done'
    FAILED = 'failed'


class TyingSequence(Node):
    def __init__(self):
        super().__init__('tying_sequence')

        self.declare_parameter('step_timeout_sec', 45.0)
        self.declare_parameter('arrive_tol_mm', 2.0)
        # 후퇴 목표를 회전 안전창 **경계에서 이만큼 안쪽**으로 잡는다.
        # 경계에 딱 붙여 놓고 회전하면 여유가 0 이다 — 도달 판정이 ±2mm 고,
        # 자세 사이 범위는 표본 몇 점으로 가늠한 것이라 그 사이에 더 나쁜 각도가
        # 있을 수 있다 (실측 셋 다 양 끝보다 나빴다). `envelope.margin_mm` 은
        # 센서·측정 오차용이고, 이것은 **회전 중 자세 변화분**을 위한 별도 여유다.
        self.declare_parameter('transit_pad_mm', 15.0)
        # ── Z ──────────────────────────────────────────────────────────────
        # Z 는 **기본이 꺼짐**이다. 목표에 z 가 없고 `z_tie_mm` 도 NaN 이면
        # XY·자세만 하고 끝낸다 — 2026-10-04 까지 실장비로 검증된 범위가 그것이다.
        self.declare_parameter('z_safe_mm', 0.0)     # 회전·이동 중 Z 안전높이
        self.declare_parameter('z_tie_mm', NAN)      # 목표에 z 가 없을 때 쓸 깊이
        self.declare_parameter('z_tol_mm', 2.0)
        # ⚠ **건이 철근에서 빠져나온 높이.** Z 가 0 까지 올라오기를 기다리지 않고
        #   여기를 지나면 다음 동작(다음 점의 XY, 복귀 후퇴)을 시작한다 — 동작이
        #   이어져 보이고 점당 1.5초쯤 줄어든다 (2026-10-04 사용자 요청).
        #   실측: Z -15.31mm 에서 XY 를 움직여도 간섭이 없었다. -12 는 그보다
        #   1mm 이상 여유를 둔 값이다.
        # ⚠ **회전에는 쓰지 않는다** — yaw 는 건이 원을 그리며 돌아서 평행이동보다
        #   여유가 더 필요하다. 회전 전에는 `z_safe_mm` 까지 올린다.
        # ⚠ [2026-11-09 실측 기록] 사용자가 직접 확인한 높이 (1번 자세,
        #   X -4.0 / Y 117.4 자리):
        #       Z -30mm  공구가 배근에 **닿아 있었다**
        #       Z -8.5mm 빠져나왔다
        #   즉 이 자리에서는 -12 의 여유가 3.5mm 다. 한 번 -5.0 으로 올렸다가
        #   **사용자 판단으로 -12 를 유지하기로 했다** (실제 결속 지점은 이
        #   자리보다 배근이 낮고, 겹침 트리거 뒤에도 Z 가 계속 올라가므로
        #   실제 이동 시점에는 더 높다).
        #   ⚠ 배근 높이가 바뀌면 이 값도 바뀐다. **자세마다 다를 수 있다** —
        #     공구 끝단 앞부분이 더 깊게 내려온다. 위 측정은 1번 자세뿐이다.
        #   ⚠ 긁는 증상이 보이면 **여기부터 올려라** (-5 로).
        # ⚠ [2026-12-03] **복귀(z 없는 목표)는 자세가 같아도 z_safe 까지 올린다.** 기본 꺼짐.
        #   같은 자세 복귀는 평행이동만이라 z_clear(-25) 면 된다고 보고 Z 를 안 올렸다 — 결속
        #   뒤 Z 가 -20 에 남은 채 '복귀 완료' 가 되고, 다음이 주행이면 navigator 가
        #   (drive_overlap_z_mm -3) "내려간 채 주행 안 한다" 로 미션을 중단했다 (실장비 13:3x).
        #   다른 자세 복귀는 회전 때문에 z_safe 까지 올라가서 문제가 안 났다.
        self.declare_parameter('park_lift_safe', False)
        # [2026-12-03 리허설] yaw 가 자세 허용(±2°) 밖에 서면 PRECHECK ↔ Z_CLEAR 를 무한 반복했다
        #   (건 -14.42°, 1번 자세에서 +2.20°). 원인 둘:
        #   ① 자세 미확인이면 `_needs_z_clear` 는 z_safe(0) 를 요구하는데 `_do_z_clear` 는
        #      z_rot(-20) 도착으로 끝냈다 → 다시 PRECHECK → 다시 Z_CLEAR …
        #   ② Z 를 올려도 자세를 못 가리니 진행할 길이 없다.
        #   켜면: ① 자세 미확인 Z 올림은 z_safe 까지, ② Z 가 올라간 뒤 가장 가까운 자세가
        #   `unknown_pose_snap_deg` 안이면 그 자세로 **회전시켜** 되찾는다 (밖이면 거부).
        self.declare_parameter('unknown_pose_recover', False)
        self.declare_parameter('unknown_pose_snap_deg', 6.0)
        # [2026-12-03 리허설 시간 분석] 결속 1점 = 트리거 1.25s + Z 브레이크 해제 대기 0.7s + 상승 1.3s.
        #   `z_up_lead_sec` > 0 이면 결속건 원복이 끝나기 그만큼 **전에** Z 상승 목표를 보낸다 —
        #   브레이크 해제 대기(~0.7s)가 원복과 겹쳐, 실제 상승은 원복이 끝날 무렵 시작한다.
        #   ⚠ 해제 확인이 빨리 오면 원복 마지막 (lead − 0.2)초 동안 Z 가 이미 오를 수 있다.
        self.declare_parameter('z_up_lead_sec', 0.0)
        # `/tying/goal_lift_safe`(Bool) 가 목표 **전에** 오면 그 목표의 Z 상승을 z_rot(-20) 이 아니라
        #   z_safe(0) 까지 한 번에 한다 — 자리의 마지막 점. 전에는 -20 에서 서서 브레이크를 잠갔다가
        #   복귀가 오면 다시 풀어(0.7s) 0 까지 올라갔다 (자리마다 ~1.7s).
        self.declare_parameter('lift_safe_hint', False)
        # 대각 건각 미세 조정(fine_yaw) 중에 XY 를 같이 보낸다 (stage_node 가 회전 안전창 안으로
        #   끼워 합친다). 전에는 건각이 끝난 뒤에야 XY 이동을 시작했다.
        self.declare_parameter('fine_yaw_with_xy', False)
        self.declare_parameter('z_clear_mm', -25.0)  # [2026-11-18 RB441T 기본값] RB441T 끝이 611T 보다 24mm 높다 (-12 는 611T 값)
        # XY 가 목표에서 이만큼 안으로 들어오면 **Z 하강을 미리 시작**한다.
        # 건이 아직 결속깊이보다 한참 위에 있어 안전하고, 비스듬히 접근한다.
        self.declare_parameter('xy_blend_mm', 40.0)
        # ⚠ 캘리브레이션 모델이 틀린 깊이를 내도 **매트를 찍지 않도록** 범위를
        #   강제한다. 작업영역 검사(`envelope`)에는 X·Y 만 있다 — Z 는 자세별
        #   실측이 없다. 모델 잔차가 Z 2.7mm 라 여유를 넉넉히 둔다.
        self.declare_parameter('z_tie_min_mm', -120.0)  # [2026-11-18 RB441T 기본값] Z 바닥(z_max) -137
        self.declare_parameter('z_tie_max_mm', -40.0)
        # ⚠ [2026-11-18] **공구별 결속 깊이 보정.** 캘리(stage_camera.yaml)의 자세별 Z 는
        #   RB611T 로 받은 값이다. RB441T 는 공구 끝이 **24.1mm 짧다** (같은 자리에서
        #   상부근 접촉 Z: 611T -25.1 / 441T -49.3, 2026-11-18 실측) → 같은 깊이를
        #   묶으려면 목표 z 에 이만큼 더한다 (441T ≈ -24). 범위 검사는 **더한 뒤**에 한다.
        #   기본 0 = 기존 동작. z_tie_min_mm 도 함께 낮춰야 한다 (Z 바닥 z_max ≈ -137).
        # [2026-12-02] **+6.0 → 0.0.** 캘리 b[2] 를 짝의 **정답 Z(= 실제 결속
        #   깊이, 사용자 확인)** 에 직접 맞췄으므로 그 위에 더하면 이중 보정이다.
        #   Z 는 음수라 +6 은 6mm **얕게** 만든다 — 예전에 "살짝 스쳤다" 가 나온
        #   원인의 일부다 (그때는 모델도 5~10mm 얕아 합쳐서 11~16mm).
        #   이전 값의 근거: [2026-11-18 RB441T] RB611T 캘리 Z 보다 6mm 얕게.
        #   ⚠ 캘리 b[2] 를 다시 맞출 때마다 이 값의 전제가 바뀐다. b[2] 를
        #     "정답 Z" 로 맞추는 한 여기는 0 이어야 한다.
        # [2026-12-02 확정] **0.0 → 8.0** (시연 모션 테스트에서 문제 없음, 사용자 확인).
        #   ⚠⚠ **이것은 공구 치수가 아니다.** 캘리 b[2] 는 짝의 정답 Z(= 실제
        #   결속 깊이)에 맞춰져 있으므로 "공구 보정" 으로는 0 이 맞다. 8.0 은
        #   **Z 모델 산포를 덮는 안전 여유**다 —
        #     · 사용자 제약: 미세조정 Z 는 공구가 배근에 **최대로 닿는** 깊이였다.
        #       그보다 더 내려가면 배근을 누른다.
        #     · 그런데 Z 모델 잔차가 RMS 3.35mm 라 짝 24개 중 **11개가 정답보다
        #       깊게** 예측된다 (최대 8.46mm). 오프셋 0 이면 그만큼 누른다.
        #     · 오프셋별 "정답보다 깊어지는 짝" 실측: 0→11개 / 4→2개 / 6→1개 /
        #       8→1개(0.46mm 초과) / 10→0개. 8.0 은 거의 안 누르면서 가장 깊다.
        #   ⚠ 대가: 평균 8mm **얕게** 멈춘다. 결속이 안 걸리면 6 → 4 로 내리되,
        #     내릴수록 누를 위험이 는다. 근본 해법은 Z 모델이다 — A 3행이
        #     0.018085/mm 라 사실상 상수여서 배근 높이를 못 따라간다.
        #   ⚠ **캘리 b[2] 를 다시 맞추면 이 값의 전제가 바뀐다.** 위 표를 다시 낼 것.
        self.declare_parameter('z_tool_offset_mm', 8.0)
        # ── [2026-12-02] 실측 건각으로 XY 재보정 ────────────────────────────
        # 플래너는 **명령 건각**으로 스테이지 XY 를 낸다 (tying_planner 의
        #   kin.stage_for_gun). 그런데 yaw 는 `yaw_fine_tol_deg`(0.3°) 안에
        #   들면 "도착" 이라 **실제로 멈춘 각도는 다르다** (오늘 실측
        #   0.06~0.33°). 헤드는 건각의 k_yaw(8.36)배로 돌고 공구 끝은 yaw 축에서
        #   약 76mm 떨어져 있어, 건각 0.33° 가 **공구 끝 3.7mm** 가 된다.
        #   미세조정이 끝난 뒤 실측 `gun_deg` 로 XY 를 한 번 더 낸다.
        # ⚠ 보정량이 `gun_fix_max_mm` 를 넘으면 **쓰지 않고 알린다** — 건각을
        #   잘못 읽었거나 기구학이 안 맞는 상황에서 엉뚱한 데로 보내면 안 된다.
        self.declare_parameter('gun_fix_xy', True)
        self.declare_parameter('gun_fix_max_mm', 10.0)
        # ── 결속건 ─────────────────────────────────────────────────────────
        # **기본이 꺼짐**이다. 켜는 것은 명시적 결정이어야 한다 — 되돌릴 수 없고
        # 작업영역 안에 사람이 있을 수 있다. 꺼져 있으면 단계는 지나가되
        # 모터로는 아무것도 보내지 않는다 (시연 전 예행연습이 그 상태다).
        self.declare_parameter('gun_enabled', False)
        # ── 배근 대각 건각 (2026-11-18, `/tying/goal_gun`) ───────────────────────
        #   상위(tying_planner diag_mode)가 자세 대신 **건각**을 줄 수 있다. 자세(가장 가까운 1~4번)로
        #   먼저 돌리고 그 안에서 `/stage/yaw_deg` 로 미세 조정한다 — 작업영역·회전 안전창은 그 자세의
        #   것을 그대로 쓴다. 그래서 **자세에서 이만큼 안쪽**만 받는다 (자세 판별 허용 1.5° 보다 작게:
        #   돌린 뒤에도 stage_node 가 같은 자세로 알아본다). 대각 보정량은 실측 −0.1~+1.1° 였다.
        self.declare_parameter('diag_max_dev_deg', 1.4)
        self.declare_parameter('yaw_fine_tol_deg', 0.3)  # [2026-11-18 RB441T 기본값] stage_node 도달 판정(건 0.24°)보다 커야 무한 재전송이 안 난다
        # 회전 높이 — 회전(자세 변경·미세 조정) 전에 Z 를 올릴 높이. NaN 이면 z_safe_mm (지금과 같음).
        #   공구 끝이 높은 공구(RB441T: Z=0 에서 상부근 위 ~66mm)는 0 까지 안 올려도 된다 — 동시 동작
        #   1단계에서 상하 이동을 줄이는 데 쓴다. 복귀(z 없는 목표)는 항상 z_safe_mm 까지 올린다.
        self.declare_parameter('z_rot_mm', -20.0)  # [2026-11-18 RB441T 기본값]
        self.declare_parameter('gun_topic', '/motor_0/vel')
        self.declare_parameter('gun_speed', 1.0)     # Pololu Float32 -1.0~1.0
        # ⚠⚠ [2026-11-06] Z 상승과 XY 후퇴를 **겹친다.**
        #   예전에는 Z 가 `z_safe`(0mm)에 **완전히 도착한 뒤**에야 XY 후퇴를
        #   시작했다. 둘이 직렬로 쌓여 자세 변경이 13.8초였다 (실측 분해:
        #   Z 3.55 + XY후퇴 4.75 + 회전 4.60 + 접근 0.90).
        #   `stage_node` 는 **이동 중 목표를 합친다** (로그의 `이동 중 목표
        #   합침 — 새 축 y`). 그리고 건이 배근을 벗어나는 높이는 `z_clear`
        #   (-12mm)로 따로 정의돼 있다 — `_do_z_up` 이 이미 그 기준으로 끝낸다.
        #   그래서 Z 가 `z_clear` 만 지나면 XY 를 같이 보내도 안전하고,
        #   자세 변경이 **Z + XY → max(Z, XY)** 가 된다.
        #   ⚠ 회전은 못 겹친다 — `stage_node` 가 이동 중 회전을 **거부**한다
        #     (한 번에 한 동작). 후퇴가 끝나야 돌릴 수 있다.
        #   문제가 보이면 false 로 끄면 예전 동작이다.
        self.declare_parameter('overlap_z_retract', True)
        self.declare_parameter('gun_fire_sec', 1.0)
        self.declare_parameter('gun_return_sec', 1.0)

        self.step_timeout = float(self.get_parameter('step_timeout_sec').value)
        self.tol = float(self.get_parameter('arrive_tol_mm').value)
        self.pad = float(self.get_parameter('transit_pad_mm').value)
        self.z_safe = float(self.get_parameter('z_safe_mm').value)
        self.z_tie_default = float(self.get_parameter('z_tie_mm').value)
        self.z_tol = float(self.get_parameter('z_tol_mm').value)
        self.z_clear = float(self.get_parameter('z_clear_mm').value)
        self.blend = float(self.get_parameter('xy_blend_mm').value)
        self.z_lo = float(self.get_parameter('z_tie_min_mm').value)
        self.z_hi = float(self.get_parameter('z_tie_max_mm').value)
        self.gun_on = bool(self.get_parameter('gun_enabled').value)
        self.gun_speed = float(self.get_parameter('gun_speed').value)
        self.overlap_zr = bool(self.get_parameter('overlap_z_retract').value)
        self.gun_fire = float(self.get_parameter('gun_fire_sec').value)
        self.gun_back = float(self.get_parameter('gun_return_sec').value)

        self.env = load_envelope()
        self.pose_id = load_pose_id('yaw')
        if self.env is None or self.pose_id is None:
            self.get_logger().error(
                "axes.yaml 의 stage.envelope / yaw 자세표를 못 읽었다 — "
                "자세 선택도 회전 안전 검사도 할 수 없다. 목표를 거부한다")

        self.goal_pub = self.create_publisher(Point, '/stage/goal', 10)
        self.yaw_pub = self.create_publisher(Int32, '/stage/yaw_pose', 10)
        self.yaw_deg_pub = self.create_publisher(Float32, '/stage/yaw_deg', 10)
        self.stop_pub = self.create_publisher(Empty, '/stage/stop', 10)
        self.status_pub = self.create_publisher(String, '/tying/status', 10)
        self.gun_pub = self.create_publisher(
            Float32, str(self.get_parameter('gun_topic').value), 10)

        self.stage = None            # /stage/status 최신 JSON
        self.safety = None
        self.create_subscription(String, '/stage/status', self._on_stage, 10)
        self.create_subscription(SafetyState, '/safety/state', self._on_safety, 1)
        self.create_subscription(Point, '/tying/goal', self._on_goal, 10)
        # 자세를 **상위가 지정**할 수 있다. 캘리브레이션 모델은 같은 교차점을
        # 자세마다 다른 스테이지 좌표로 내놓는다 (오프셋 최대 122mm) — 그러니
        # 자세를 고른 쪽만이 그 자세의 좌표를 계산할 수 있다. 지정이 없으면
        # 사분면 규칙으로 직접 고른다 (손으로 한 점 보낼 때의 경로다).
        self.create_subscription(Int32, '/tying/goal_pose',
                                 self._on_goal_pose, 10)
        # 건각 지정 (배근 대각). 자세보다 먼저 와도 되고, 목표보다는 먼저 와야 한다.
        self.create_subscription(Float32, '/tying/goal_gun',
                                 lambda m: setattr(self, 'asked_gun', float(m.data)), 10)
        # ⚠ [2026-12-03 실측] 목표(/tying/goal)와 **다른 토픽**이라 도착 순서가 보장되지 않는다 —
        #   목표보다 늦게 와서 리허설 내내 한 번도 안 먹었다. 그래서 받은 **시각**을 들고, Z 상승
        #   시점에 "이 목표 접수 전후 1초 안에 온 값" 이면 쓴다 (`_z_up_target`).
        self.create_subscription(Bool, '/tying/goal_lift_safe',
                                 lambda m: setattr(self, '_lift_rx', (bool(m.data), time.time())), 10)
        self._lift_rx = (False, 0.0)
        self._goal_t = 0.0
        self.asked_lift = False      # (옛 이름 — 쓰지 않는다)
        self.lift_safe = False
        self._lead_sent = False
        self._fy_xy_sent = False
        self.create_subscription(Empty, '/tying/abort',
                                 lambda m: self._fail('중단 명령'), 10)

        self.step = Step.IDLE
        self.goal = None             # (x, y) mm
        self.goal_z = None           # 결속 깊이 mm (None = Z 단계 안 함)
        self.want_pose = None
        self.asked_pose = None       # /tying/goal_pose 로 지정된 자세
        self.asked_gun = None        # /tying/goal_gun 으로 지정된 건각 (이 목표 한 번만)
        self.want_gun = None         # 이번 목표의 건각 (None = 자세 각도 그대로)
        self._fire_t = 0.0           # 결속건 하위단계 시작 시각
        self._fire_phase = 0
        self._z_sent = False         # 이 목표에서 Z 하강을 이미 보냈는가
        self._xy_sent = False        # XY 목표를 한 번은 보냈는가
        self._xy_in_win = False      # 회전 중 XY 를 창 안으로 보냈는가
        # ⚠⚠ [2026-10-12] yaw 를 못 가려 거부하기 **전에** Z 를 올렸는가.
        #   Z 상승은 yaw 와 무관하고 안전 방향이다 — 아래 `_do_precheck` 참고.
        self._z_before_pose = False
        self._xy_t = 0.0
        # 접수한 목표 수. **상위가 "내 목표가 들어갔나" 를 가리는 유일한 근거다.**
        # `step` 만 보면 안 된다 — 목표가 **이미 충족된 자리**에서는
        # precheck→done 이 한 tick 안에 끝나서 상위는 'done' 밖에 못 보고
        # "시작하지 않았다" 로 오판한다 (2026-10-04 에 검출 자세에 이미 서 있어서
        # 미션이 첫 단계에서 죽었다).
        self.goals = 0
        self._retract_tgt = None     # 보낸 후퇴 목표 (도착까지 붙잡는다)
        self._rej0 = None            # 단계 시작 시점의 stage_node 거부 횟수
        self._passed = []            # 회전이 지나가는 자세들
        self.detail = '대기'
        self.t_step = 0.0
        self._sent = 0.0
        self._saw_move = False

        # ⚠ 5Hz 는 겹침 판단에 느리다 — XY 80mm/s 면 한 tick 에 16mm 를 가고
        #   `xy_blend_mm`(40mm) 창을 두세 tick 에 지나간다. 20Hz 로 올린다.
        self.create_timer(0.05, self.tick)
        self.create_timer(0.2, self._publish)
        self.get_logger().info(
            "결속 시퀀스 시작 — /tying/goal (x,y,z mm) 로 결속 지점을 준다. "
            "자세 선택 → Z 확보 → 후퇴 → 회전 → 이동"
            + (" → Z 하강 → 결속건 → Z 상승" if self.gun_on else
               " → Z 하강 → (결속건 꺼짐) → Z 상승")
            + f". 결속건 {'켜짐' if self.gun_on else '꺼짐'}, "
              f"Z 안전높이 {self.z_safe:.0f}mm, "
              f"결속깊이 허용 [{self.z_lo:.0f}, {self.z_hi:.0f}]mm")

    # ---- 입력 --------------------------------------------------------------
    def _on_stage(self, msg):
        try:
            self.stage = json.loads(msg.data)
        except ValueError:
            pass

    def _on_safety(self, msg):
        self.safety = msg

    def _on_goal_pose(self, msg):
        """다음 목표에 쓸 자세. 목표보다 **먼저** 와야 한다."""
        self.asked_pose = int(msg.data)

    def _on_goal(self, msg):
        if self.step not in (Step.IDLE, Step.DONE, Step.FAILED):
            return self._reject(f'이미 진행 중이다 ({self.step.value})')
        # ⚠ [2026-10-17] **결속마다 다시 읽는다.** 기동 때만 읽어서
        #   `ros2 param set` 이 조용히 안 먹었다 — 같은 함정을
        #   `crossing_detector`·`navigator`·`tying_planner` 에서도 겪었다.
        #   결속 깊이와 허용 범위는 **바닥이 바뀌면 같이 바뀌는 값**이라
        #   (데크플레이트 -85 → RC -96) 재시작 없이 조절돼야 한다.
        g = self.get_parameter
        self.z_tie_default = float(g('z_tie_mm').value)
        self.z_lo = float(g('z_tie_min_mm').value)
        self.z_hi = float(g('z_tie_max_mm').value)
        self.gun_on = bool(g('gun_enabled').value)
        self.z_tool_off = float(g('z_tool_offset_mm').value)
        # ⚠⚠ [2026-11-09] **Z 여유 높이도 결속마다 다시 읽는다.** 위 주석과 같은
        #   이유다 — 기동 때만 읽어서 `ros2 param set` 이 조용히 안 먹었다.
        #   이 값은 **배근 높이가 바뀌면 같이 바뀐다.** 현장에서 맞춰야 한다.
        self.z_clear = float(g('z_clear_mm').value)
        self.z_safe = float(g('z_safe_mm').value)
        self.diag_max = float(g('diag_max_dev_deg').value)
        self.yaw_tol = float(g('yaw_fine_tol_deg').value)
        zr = float(g('z_rot_mm').value)
        self.z_rot = self.z_safe if math.isnan(zr) else min(zr, self.z_safe)
        self.want_gun = None
        if math.isnan(msg.x) or math.isnan(msg.y):
            return self._reject('결속 지점은 X·Y 가 둘 다 있어야 한다')
        z = float(msg.z) if not math.isnan(msg.z) else self.z_tie_default
        if not math.isnan(z):
            z += self.z_tool_off          # 공구별 깊이 보정 (기본 0)
        if not math.isnan(z) and not (self.z_lo <= z <= self.z_hi):
            return self._reject(
                f'결속 깊이 z={z:.1f}mm 가 허용 범위 '
                f'[{self.z_lo:.0f}, {self.z_hi:.0f}] 밖이다 — 모델 예측을 의심하라')
        self.goal = (float(msg.x), float(msg.y))
        self.goal_z = None if math.isnan(z) else z
        self._goal_t = time.time()
        self._lead_sent = False
        self._fy_xy_sent = False
        self._z_sent = False
        self._xy_sent = False
        self.want_pose = None
        self._retract_tgt = None
        self._fire_phase = 0
        self._z_before_pose = False   # 새 목표 — 이전 목표의 상태를 끌고 가지 않는다
        self.goals += 1
        self._enter(Step.PRECHECK,
                    f'목표 x={self.goal[0]:.1f} y={self.goal[1]:.1f}mm'
                    + ('' if self.goal_z is None else f' z={self.goal_z:.1f}mm'))

    # ---- 단계 전이 ---------------------------------------------------------
    def _enter(self, step, detail):
        # 이 단계를 시작하는 시점의 거부 횟수를 기억한다 — 이후에 늘면 내 명령 탓이다
        self._rej0 = (self.stage or {}).get('rejects')
        self.step = step
        self.detail = detail
        self.t_step = time.time()
        self._sent = 0.0
        self._saw_move = False
        self.get_logger().info(f"[{step.value}] {detail}")
        self._publish()

    def _reject(self, why):
        self.get_logger().error(f"거부 — {why}")
        self.step = Step.FAILED
        self.asked_gun = None        # [2026-11-18] 남은 대각 건각이 다음 목표에 붙지 않게
        self.detail = f'거부: {why}'
        self._publish()

    def _fail(self, why, stop_stage=True):
        """진행 중이던 것을 멈추고 실패로 끝낸다. 축 정지는 stage_node 가 한다.

        ⚠⚠ [2026-11-17 실장비] `stop_stage=False` — **stage_node 가 충돌 후퇴 중이면
          세우지 않는다.** 예행연습에서 Z 가 -73.1mm 에서 충돌 감지 → stage_node 가
          -58.1mm 로 후퇴를 시작했는데, 51ms 뒤 여기서 보낸 `/stage/stop` 이 후퇴를
          취소해 Z 가 내려간 채(-89.4mm) 멈췄다. 후퇴는 stage_node 가 끝내게 둔다.
          건 정지는 그대로 항상 보낸다.
        """
        if self.step in (Step.IDLE, Step.DONE, Step.FAILED):
            return
        if stop_stage:
            self.stop_pub.publish(Empty())
        # ⚠ 결속건이 돌고 있을 수 있다 — 축을 멈춰도 건은 안 멈춘다
        if self.gun_on:
            self.gun_pub.publish(Float32(data=0.0))
        self._fire_phase = 0
        self.step = Step.FAILED
        self.asked_gun = None        # [2026-11-18] 중단된 목표의 대각 건각이 다음 목표에 붙었다 (+16.57° → 1번 자세 거부)
        self.detail = f'중단: {why}'
        self.get_logger().warning(self.detail)
        self._publish()

    # ---- 상태 읽기 ---------------------------------------------------------
    def _mm(self):
        c = (self.stage or {}).get('current_mm') or {}
        return c.get('x'), c.get('y')

    def _z(self):
        return ((self.stage or {}).get('current_mm') or {}).get('z')

    def _pose(self):
        return (self.stage or {}).get('pose')

    def _stage_busy(self):
        return bool((self.stage or {}).get('moving'))

    def _stage_detail(self):
        return (self.stage or {}).get('detail', '')

    # ---- 진행 --------------------------------------------------------------
    def tick(self):
        if self.step in (Step.IDLE, Step.DONE, Step.FAILED):
            return
        s = self.safety
        if s is not None and (s.estop or s.stop_switch or s.inputs_stale):
            return self._fail('안전 정지')
        if self.stage is None:
            return self._fail('/stage/status 가 없다 — stage_node 가 떠 있는가')
        # stage_node 가 거부했으면 사유를 그대로 올린다 (삼키면 진단이 어렵다).
        # ⚠ `detail` 문자열로 보면 **한참 전의 거부**에 걸린다 — 그 필드는 다음
        #   일이 생길 때까지 남는다. 2026-10-03 실장비에서 그래서 시작 즉시
        #   중단됐다 (몇 분 전 가드 시험의 "모르는 자세 7" 이 남아 있었다).
        #   **거부 횟수가 늘었는지**로 본다.
        rej = (self.stage or {}).get('rejects')
        if rej is not None and self._rej0 is not None and rej > self._rej0:
            self._rej0 = rej
            det = self._stage_detail()
            # ⚠ [2026-11-17] 충돌이면 stage_node 가 **이미 후퇴 중**이다 — 세우지 않는다
            #   (`_fail` 주석). detail 은 '충돌 후퇴 — ...' 로 시작한다 (`_retreat`).
            if det.startswith('충돌 후퇴'):
                return self._fail(f'stage_node — {det}', stop_stage=False)
            return self._fail(f"stage_node — {det[4:]}")
        if time.time() - self.t_step > self.step_timeout:
            return self._fail(f'{self.step.value} 타임아웃 {self.step_timeout:.0f}s')

        getattr(self, '_do_' + self.step.value)()

    def _do_precheck(self):
        if self.env is None or self.pose_id is None:
            return self._reject('범위 표나 yaw 자세표가 없다')
        x, y = self._mm()
        if x is None or y is None:
            return self._reject('현재 X·Y mm 를 모른다 — 먼저 호밍하세요 (/homing_cmd)')
        cur = self._pose()
        # ⚠⚠ [2026-10-12] **Z 상승을 yaw 판정보다 먼저 한다.**
        #   전에는 자세를 못 가리면 여기서 바로 거부했고, 그래서 뒤에 있는
        #   `Z_CLEAR` 가 **아예 실행되지 않았다** — Z 가 내려간 채로 거부만 남는다.
        #   실측 2026-10-12 15:06: 세게 박아(절대 4.13A) Z 가 -30mm 로 후퇴하고
        #   그 중단이 yaw 를 자세 사이에 남겼다. 그러자 '검출 자세 복귀'(= Z 를
        #   올리는 단계)가 이 거부에 걸려 실패하고, navigator 는 경고만 남긴 채
        #   **Z 가 내려간 상태로 650mm 주행을 시작했다.**
        #   ⚠ Z 를 올리는 것은 **yaw 를 아는지와 무관하고 가장 안전한 방향**이다.
        #     오히려 자세를 모를 때 더 필요하다. 같은 교훈이 아래 `_needs_z_clear`
        #     주석에도 이미 있다 ("Z 를 올리는 것은 이 목표가 Z 를 쓰는지와 무관").
        #   올린 뒤 `PRECHECK` 로 돌아와 자세 판정을 다시 한다 — 그래도 못 가리면
        #   그때 거부한다. 거부는 같지만 **Z 는 올라가 있다.**
        if cur is None and self._needs_z_clear():
            self._z_before_pose = True
            return self._enter(
                Step.Z_CLEAR,
                f"yaw 자세 미확인 — 먼저 Z 를 {self.z_safe:.0f}mm 로 올린다")
        if cur is None and bool(self.get_parameter('unknown_pose_recover').value):
            cur = self._nearest_pose()
            if cur is not None:
                self.get_logger().warning(
                    f'yaw 자세 사이 ({(self.stage or {}).get("pose_detail")}) — '
                    f'Z 올림 확인, {pose_label(cur)} 로 회전시켜 되찾는다')
        if cur is None:
            return self._reject(
                f"yaw 자세를 못 가린다 — {(self.stage or {}).get('pose_detail')}. "
                f"호밍하면 1번 자세로 정렬된다")
        if self.asked_pose is not None:
            want, why = self.asked_pose, f'{pose_label(self.asked_pose)} 지정'
            self.asked_pose = None            # 지정은 **이 목표 한 번만** 쓴다
        else:
            want, why = self._pick_pose(cur)
        if want is None:
            return self._reject(f'자세를 고를 수 없다 — {why}')
        bad = envelope_violation(self.env, want,
                                 {'x': self.goal[0], 'y': self.goal[1]})
        if bad:
            return self._reject(f'{why} 인데 그 자세로 닿지 않는다 — {bad}')
        self.want_pose = want
        if self.asked_gun is not None:
            gp = self.pose_id['poses'][want]['gun']
            ag, self.asked_gun = self.asked_gun, None          # 지정은 이 목표 한 번만
            if abs(ag - gp) > self.diag_max:
                return self._reject(f'건각 {ag:+.2f}° 는 {pose_label(want)}({gp:+.2f}°)에서 '
                                    f'{ag - gp:+.2f}° — 허용 ±{self.diag_max:.1f}° 밖이다')
            self.want_gun = ag
            why += f', 건각 {ag:+.2f}° (자세에서 {ag - gp:+.2f}°)'
        # ⚠ **Z 를 먼저 올린다.** 회전도 XY 이동도 건이 내려간 상태로 하면
        #   철근을 긁는다. 작업영역 검사는 X·Y 뿐이라 이것을 코드가 지켜야 한다.
        if self._needs_z_clear():
            return self._enter(Step.Z_CLEAR,
                               f'{why} — 회전·이동 전 Z 를 {self.z_safe:.0f}mm 로')
        return self._after_z_clear(why)

    def _nearest_pose(self):
        """건각에 가장 가까운 자세 — `unknown_pose_snap_deg` 안일 때만. (자세 사이 복구용)"""
        g = self._gun()
        if g is None or not self.pose_id:
            return None
        poses = self.pose_id['poses']
        k = min(poses, key=lambda p: abs(poses[p]['gun'] - g))
        lim = float(self.get_parameter('unknown_pose_snap_deg').value)
        return k if abs(poses[k]['gun'] - g) <= lim else None

    def _needs_z_clear(self):
        """움직이기 전에 Z 를 올려야 하는가. **목표에 z 가 없어도 본다.**

        ⚠⚠ 전에는 `goal_z is None` 이면 곧바로 False 였다. 복귀 목표는 z 가
          NaN 이라 거기서 빠졌고, 그래서 **Z 가 -46.9mm 로 내려간 채 XY 후퇴가
          시작됐다** (2026-10-04). 앞 점이 충돌로 실패해 Z 가 내려간 상태로
          남은 것이 방아쇠였다 — 충돌 감지는 제대로 돌았고 뒤처리가 틀렸다.
          **Z 를 올리는 것은 이 목표가 Z 를 쓰는지와 무관하다.**

        회전이 필요하면 `z_safe` 까지, 평행이동만이면 `z_clear_mm` 까지면 된다 —
        yaw 는 건이 원을 그려 여유가 더 필요하다.
        """
        z = self._z()
        if z is None:
            return False                      # 모르면 판단하지 않는다
        # ⚠ 자세를 모르면 **회전이 필요한지도 모른다** → 가장 높은 쪽(`z_safe`)으로
        #   본다. `None != None` 이 False 라 예전 식은 이 경우 `z_clear` 를 골랐다.
        if self._pose() is None:
            need = self.z_safe
        elif self.goal_z is None and bool(self.get_parameter('park_lift_safe').value):
            need = self.z_safe                # 복귀 — 다음이 주행일 수 있다 (위 파라미터 주석)
        else:
            need = (self._z_hold() if (self.want_pose != self._pose() or self._fine_needed())
                    else self.z_clear)
        return z < need - self.z_tol

    def _after_z_clear(self, why):
        # yaw 판정 전에 올린 경우 — 자세 판정을 다시 한다 (위 `_do_precheck` 참고)
        if self._z_before_pose:
            self._z_before_pose = False
            return self._enter(Step.PRECHECK, f'{why} — Z 올림 완료, 자세 판정 다시')
        if self.want_pose == self._pose():
            # 자세가 그대로면 후퇴도 회전도 필요 없다 (건각 미세 조정만 있을 수 있다)
            if self._fine_needed():
                return self._enter(Step.FINE_YAW, f'{why} (자세 유지) → 건각 {self.want_gun:+.2f}° 로 미세 조정')
            return self._enter(Step.MOVE_XY, f'{why} (자세 유지) → 바로 이동')
        return self._enter(Step.RETRACT, f'{why} — 회전 전 XY 후퇴')

    def _send_z(self, z):
        self._sent = time.time()
        self.goal_pub.publish(Point(x=NAN, y=NAN, z=float(z)))

    def _z_arrived(self, z):
        cur = self._z()
        return cur is not None and abs(cur - z) <= self.z_tol

    def _z_hold(self):
        """회전 전 Z 높이 — 결속 목표면 z_rot(기본 = z_safe), 복귀(z 없는 목표)는 z_safe."""
        return self.z_rot if self.goal_z is not None else self.z_safe

    def _gun(self):
        return (self.stage or {}).get('gun_deg')

    def _fine_needed(self):
        g = self._gun()
        return self.want_gun is not None and (g is None or abs(g - self.want_gun) > self.yaw_tol)

    def _do_z_clear(self):
        if self._z_before_pose and bool(self.get_parameter('unknown_pose_recover').value):
            # 자세 미확인 — `_needs_z_clear` 와 같은 높이(z_safe)까지 (위 파라미터 주석 ①)
            z = self._z()
            if z is not None and z >= self.z_safe - self.z_tol:
                return self._after_z_clear('Z 안전높이 확보')
            if self._stage_busy():
                return
            if time.time() - self._sent > 1.0:
                self._send_z(self.z_safe)
                self.detail = f'yaw 자세 미확인 — Z 를 {self.z_safe:.0f}mm 로 올리는 중'
            return
        if self._z_arrived(self._z_hold()):
            return self._after_z_clear('Z 안전높이 확보')
        # **벗어난 높이를 지나면 기다리지 않는다.** Z 는 계속 올라가고, 다음
        #   단계의 XY 목표가 `stage_node` 에서 합쳐진다. 근거는 위 파라미터 주석.
        z = self._z()
        if (self.overlap_zr and self._sent and z is not None
                and z >= self.z_clear):
            return self._after_z_clear(f'Z {z:.0f}mm — 벗어남, XY 를 겹쳐 보낸다')
        if self._stage_busy():
            return
        if time.time() - self._sent > 1.0:
            self._send_z(self._z_hold())
            self.detail = f'Z 를 {self._z_hold():.0f}mm 로 올리는 중'

    def _pick_pose(self, cur):
        """지정이 없을 때 쓸 자세. **지금 자세로 닿으면 바꾸지 않는다.**

        사용자 지정 규칙이다 (2026-10-04): 자세 변경이 20초가 넘으니 갈 수 있으면
        그대로 간다. 못 가면 닿는 자세 중 **회전이 가장 짧은** 쪽으로 바꾼다.

        ⚠ 사분면 규칙은 쓰지 않는다 — 점마다 독립으로 자세를 정하므로 왕복
        회전이 생긴다. 자동 순회에서는 상위(`tying_planner`)가 자세를 지정하고,
        이 경로는 손으로 한 점만 보낼 때 쓰인다.
        """
        g = {'x': self.goal[0], 'y': self.goal[1]}
        if envelope_violation(self.env, cur, g) is None:
            return cur, f'{pose_label(cur)} 유지 (닿는다)'
        ok = [p for p in sorted(self.pose_id['poses'])
              if envelope_violation(self.env, p, g) is None]
        if not ok:
            return None, '어느 자세로도 닿지 않는다'
        want = min(ok, key=lambda p: (abs(p - cur), p))
        return want, f'{pose_label(cur)}로는 안 닿아 {pose_label(want)}로 변경'

    def _retract_target(self):
        """회전 안전창 안으로 옮길 목표. 이미 다 안에 있으면 None.

        **목표를 창에 끼워 맞춘 값**으로 보낸다 (현재 위치를 끼운 값이 아니다).
        둘 다 창 안이라 회전 안전은 같은데, 이렇게 하면 축이 **되돌아가지 않는다** —
        현재 위치를 끼우면 Y 가 300 → 275.1 → 100 처럼 왔다 갔다 한다.
        창 안으로 끼운 값은 통과하는 모든 자세의 교집합 안이므로 **현재 자세에서도
        반드시 허용된다** (현재 자세가 통과 자세에 포함되기 때문이다).

        한 축이라도 창 밖이면 두 축을 함께 보낸다. 안에 있던 축도 어차피 목표
        방향으로 가는 것이라 헛걸음이 아니고, 회전 뒤 이동이 없어질 때가 많다.
        """
        win, passed = transit_window(self.env, self.pose_id,
                                     self._pose(), self.want_pose)
        if not win:
            return None, [], None
        cur = dict(zip(('x', 'y'), self._mm()))
        if all(win[ax][0] <= cur[ax] <= win[ax][1] for ax in ('x', 'y')):
            return None, passed, win
        tgt = {ax: self._inside(g, win[ax])
               for ax, g in zip(('x', 'y'), self.goal)}
        return tgt, passed, win

    def _inside(self, v, rng):
        """창 안으로 끼우되 **경계에 붙이지 않는다** (`transit_pad_mm` 만큼 안쪽).

        창이 여유 두 배보다 좁으면 **중앙**을 쓴다 — 그때는 어느 쪽 경계에서도
        최대한 떨어지는 것이 최선이다.
        """
        lo, hi = rng
        if hi - lo <= 2 * self.pad:
            return (lo + hi) / 2.0
        return min(max(v, lo + self.pad), hi - self.pad)

    def _do_retract(self):
        """후퇴를 **끝까지 기다린 뒤** 회전으로 넘어간다.

        ⚠ 창 안에 들어간 순간 넘어가면 안 된다. `stage_node` 는 이동 중 회전
        명령을 **거부**하므로(한 번에 한 동작) 거기서 시퀀스가 깨진다.
        2026-10-03 시뮬레이션에서 그렇게 잡혔다 — 창 안에 들자마자 회전을 보내
        XY 와 yaw 가 동시에 움직였고, 실장비라면 거부로 멈췄다.
        """
        if self._retract_tgt is None:
            tgt, passed, win = self._retract_target()
            if win is None:
                return self._fail('회전 안전창을 계산할 수 없다')
            self._passed = passed
            if tgt is None:
                names = ', '.join(passed)
                return self._enter(Step.ROTATE,
                                   f'[{names}] 교집합 안 — 후퇴 불필요, 회전')
            # 겹치기 중에는 Z 가 아직 올라가는 중이라 `moving` 이 참이다.
            #   그래도 보낸다 — `stage_node` 가 축별로 합친다.
            if self._stage_busy() and not self.overlap_zr:
                return
            self._retract_tgt = tgt
            self._sent = time.time()
            self.goal_pub.publish(Point(x=tgt['x'], y=tgt['y'], z=NAN))
            self.detail = ('후퇴 ' + ', '.join(f'{k}={v:.1f}'
                                             for k, v in sorted(tgt.items())))
            return
        # ⚠⚠ [2026-11-06] **고정 1초 대기를 없앴다.** 예전에는 목표를 보낸 뒤
        #   1초 동안 완료 검사 자체를 안 했다 — 명령 직후에는 `stage_node` 의
        #   `moving` 이 아직 False 라 바로 검사하면 "안 움직였는데 다 됐다" 로
        #   오판하기 때문이다. 그런데 1초는 너무 거칠다: 사용자가 "XY 이동 →
        #   1초 멈춤 → 회전" 으로 끊겨 보인다고 했고, 자세변경마다 1초씩 샜다.
        #   **움직이기 시작했는지**를 보면 고정 대기가 필요 없다 — 시작한 뒤에는
        #   멈추는 즉시 완료로 넘어가고, 끝내 안 움직이면(이미 목표에 있으면)
        #   예전처럼 1초 뒤에 통과한다.
        if self._stage_busy():
            self._saw_move = True
            return
        if not self._saw_move and time.time() - self._sent < 1.0:
            return
        cur = dict(zip(('x', 'y'), self._mm()))
        off = {ax: cur[ax] - v for ax, v in self._retract_tgt.items()
               if cur[ax] is None or abs(cur[ax] - v) > self.tol}
        if not off:
            names = ', '.join(self._passed)
            return self._enter(Step.ROTATE, f'후퇴 완료 — [{names}] 안에서 회전')
        # 멈췄는데 목표에 못 닿았다 — 안전 차단이나 리미트다. 다시 보내지 않는다
        return self._fail(
            '후퇴가 끝나지 않았다 ('
            + ', '.join(f'{k} {v:+.1f}mm 남음' for k, v in sorted(off.items()))
            + f") — stage_node: {self._stage_detail()}")

    def _do_rotate(self):
        """yaw 를 돌린다. **돌리면서 XY 도 목표 쪽으로 옮긴다.**

        회전 안전창은 지나가는 자세들의 작업영역 **교집합**(축별 min/max 박스)
        이고 박스는 볼록하다 — 그 안의 두 점을 잇는 직선은 전부 박스 안이다.
        그래서 창 안에서만 움직이면 모든 중간 자세에서 안전이 유지된다
        (사용자 요청 2026-10-04: "회전할 때도 기다리지 않고 XY 가 조금 움직였으면").

        회전이 끝나면 `MOVE_XY` 가 창 밖의 나머지를 간다.
        """
        # ⚠⚠ [2026-10-08] **자세 번호가 맞아도 멈출 때까지 기다린다.**
        #   자세 판별 허용오차가 건 1.5°(건끝 약 16mm) 라 **아직 돌고 있는데**
        #   `pose == want_pose` 가 참이 된다. 그대로 넘어가면 MOVE_XY → Z_DOWN 이
        #   회전 중에 들어가고 `stage_node` 가 거부한다 — 그 점은 실패로 버려진다.
        #   실측 2026-10-08 09:08~09:11 미션: 자세 변경이 있던 **3점이 모두** 이걸로
        #   날아갔고(8/11), 마지막 로그가 `건 -6.32°, 남은 모터축 -39.1°` 였다.
        #   같은 자세 점은 8/8 성공했다 — 원인이 이것뿐이라는 뜻이다.
        #   ⚠ 정착 재보정(최대 3회차)이 끝나야 `yaw_moving` 이 내려가므로 이 대기는
        #     그만큼 길어진다. 안 내려가면 점 타임아웃으로 넘어가니 실패 양상은
        #     지금과 같고, 성공할 때만 더 정확해진다.
        if self._pose() == self.want_pose and not self._yaw_turning():
            if self._fine_needed():
                return self._enter(Step.FINE_YAW, f'{pose_label(self.want_pose)} 도착 → 건각 {self.want_gun:+.2f}° 로 미세 조정')
            return self._enter(Step.MOVE_XY,
                               f'{pose_label(self.want_pose)} 도착 → 결속 지점으로')
        if self._stage_busy() and not self._yaw_turning():
            return
        if time.time() - self._sent > 1.5 and not self._yaw_turning():
            self._sent = time.time()
            self._xy_in_win = False
            self.yaw_pub.publish(Int32(data=int(self.want_pose)))
            self.detail = f'{pose_label(self.want_pose)}로 회전 중'
            return
        # 회전이 시작된 뒤 **한 번** XY 를 창 안쪽 목표로 보낸다
        if self._yaw_turning() and not self._xy_in_win:
            # ⚠ [2026-10-07] **강제하는 쪽(`stage_node`)이 발행한 창을 먼저 쓴다.**
            #   전에는 여기서 `transit_window()` 로 다시 계산했는데, 회전이 **시작된
            #   뒤**의 현재 자세로 계산해 stage_node 가 접수 시점에 잡은 창과 달라졌다.
            #   현재 자세를 못 읽으면 목표자세 단독 창으로 폴백했고 그건 교집합보다
            #   **넓어서**, 거기 맞춰 보낸 목표를 stage_node 가 거부했다 — 4번 자세
            #   결속점이 0.6mm 때문에 하강도 못 하고 죽었다.
            pub = (self.stage or {}).get('yaw_win')
            win = ({k: (float(v[0]), float(v[1])) for k, v in pub.items()}
                   if isinstance(pub, dict) and pub else None)
            if not win:
                win, _passed = transit_window(self.env, self.pose_id,
                                              self._pose(), self.want_pose)
            if not win:
                win, _passed = transit_window(
                    self.env, self.pose_id, self.want_pose, self.want_pose)
            if win:
                tgt = {ax: self._inside(g, win[ax])
                       for ax, g in zip(('x', 'y'), self.goal)}
                cur = dict(zip(('x', 'y'), self._mm()))
                self._xy_in_win = True
                if any(cur[ax] is None or abs(cur[ax] - tgt[ax]) > self.tol
                       for ax in ('x', 'y')):
                    self.goal_pub.publish(
                        Point(x=tgt['x'], y=tgt['y'], z=NAN))
                    self.detail = (f'{pose_label(self.want_pose)}로 회전 중 — '
                                   f"XY 도 함께 ({tgt['x']:.0f}, {tgt['y']:.0f})")

    def _do_fine_yaw(self):
        """자세 안에서 건각을 미세 조정한다 (`/stage/yaw_deg`). Z 는 이미 회전 높이다.

        ⚠ stage_node 는 이동 중 회전 명령을 거부한다 — 멈춘 뒤에 보낸다 (`_do_rotate` 와 같다).
        도착 판정은 stage_node 의 `gun_deg`(멀티턴 기준점) 로 한다.
        """
        g = self._gun()
        if g is not None and abs(g - self.want_gun) <= self.yaw_tol and not self._yaw_turning():
            fix = self._regoal_for_gun(g)
            return self._enter(Step.MOVE_XY,
                               f'건각 {g:+.2f}° 도착 → 결속 지점으로{fix}')
        if (self._yaw_turning() and not self._fy_xy_sent and self.goal is not None
                and bool(self.get_parameter('fine_yaw_with_xy').value)):
            # 건각이 돌기 시작한 뒤에 XY 를 보낸다 (먼저 가면 stage 가 이동 중 회전을 거부한다).
            #   stage_node 가 회전 안전창으로 끼워 합치고, 나머지·건각 보정은 MOVE_XY 가 간다.
            self._fy_xy_sent = True
            self.goal_pub.publish(Point(x=self.goal[0], y=self.goal[1], z=NAN))
        if self._stage_busy() or self._yaw_turning():
            return
        if time.time() - self._sent > 1.5:
            self._sent = time.time()
            self.yaw_deg_pub.publish(Float32(data=float(self.want_gun)))
            self.detail = f'건각 → {self.want_gun:+.2f}° 미세 조정 중 (지금 {g})'

    def _regoal_for_gun(self, g_act):
        """실측 건각 `g_act` 에서 **같은 공구 끝**을 유지할 XY 로 목표를 고친다.

        돌려주는 것은 로그에 붙일 짧은 문자열 (안 고쳤으면 '').
        """
        if not bool(self.get_parameter('gun_fix_xy').value):
            return ''
        if self.goal is None or self.want_gun is None:
            return ''
        d = g_act - self.want_gun
        if abs(d) < 1e-3:
            return ''
        try:
            from .tool_kinematics import ToolKinematics
            kin = ToolKinematics.load()
            X2, Y2 = kin.stage_for_gun(self.goal[0], self.goal[1],
                                       float(self.want_gun), float(g_act))
        except Exception as e:
            self.get_logger().warning(
                f'[gun_fix] 기구학을 못 썼다 — 목표 그대로 ({type(e).__name__}: {e})')
            return ''
        mv = math.hypot(X2 - self.goal[0], Y2 - self.goal[1])
        lim = float(self.get_parameter('gun_fix_max_mm').value)
        if mv > lim:
            # ⚠ 조용히 자르거나 쓰지 않는다 — 건각 오독·기구학 불일치의 신호다.
            self.get_logger().warning(
                f'[gun_fix] 보정 {mv:.1f}mm 가 상한 {lim:.0f}mm 초과 '
                f'(건각 {d:+.2f}°) — 쓰지 않는다. 기구학·건각을 확인하라')
            return f' · 건각보정 {mv:.1f}mm 한도초과 무시'
        self.goal = (float(X2), float(Y2))
        self._xy_sent = False          # 새 목표를 반드시 한 번 보낸다
        self.get_logger().info(
            f'[gun_fix] 실측 건각 {g_act:+.2f}° (명령 {self.want_gun:+.2f}°, '
            f'{d:+.2f}°) → XY {mv:.1f}mm 보정')
        return f' · 건각보정 {mv:.1f}mm'

    def _yaw_turning(self):
        return bool((self.stage or {}).get('yaw_moving'))

    def _do_move_xy(self):
        """결속 지점으로. 목표에 가까워지면 **Z 하강을 미리 보낸다.**

        ⚠ XY 목표를 **먼저 한 번은 반드시 보낸다.** 직전 점이 가까우면 첫 tick
          부터 이미 `xy_blend_mm` 안이라, Z 만 보내고 XY 를 안 보내 타임아웃으로
          죽는다 (2026-10-04 시뮬레이션에서 11mm 떨어진 점이 그랬다).
        """
        x, y = self._mm()
        if (x is not None and y is not None
                and abs(x - self.goal[0]) <= self.tol
                and abs(y - self.goal[1]) <= self.tol):
            if self.goal_z is None:
                return self._finish(f'x={x:.1f} y={y:.1f}mm')
            return self._enter(Step.Z_DOWN,
                               f'결속 깊이 {self.goal_z:.1f}mm 로 하강')
        if not self._xy_sent or time.time() - self._xy_t > 1.0:
            self._xy_sent = True
            self._xy_t = time.time()
            self.goal_pub.publish(Point(x=self.goal[0], y=self.goal[1], z=NAN))
            self.detail = f'결속 지점으로 이동 중 ({self.goal[0]:.1f}, {self.goal[1]:.1f})'
        # XY 가 나간 뒤에만 Z 를 미리 보낸다. 건이 아직 결속깊이보다 한참 위라
        # 안전하고, 비스듬히 내려가 동작이 이어진다 (`stage_node` 가 합쳐 준다).
        if (self.goal_z is not None and not self._z_sent and x is not None
                and y is not None
                and math.hypot(x - self.goal[0], y - self.goal[1]) <= self.blend):
            self._z_sent = True
            self._send_z(self.goal_z)
            self.detail = f'접근 중 Z 하강 시작 ({self.goal_z:.1f}mm)'

    def _finish(self, what):
        self.step = Step.DONE
        self.detail = f'완료 — {what}, {pose_label(self.want_pose)}'
        self.get_logger().info(f"[done] {self.detail}")
        self._publish()

    def _do_z_down(self):
        if self._z_arrived(self.goal_z):
            return self._enter(Step.FIRE,
                               '결속건 작동' if self.gun_on else '결속건 꺼짐 — 건너뜀')
        if not self._z_sent:
            self._z_sent = True       # 접근 중에 이미 보냈으면 다시 안 보낸다
            self._send_z(self.goal_z)
            self.detail = f'결속 깊이 {self.goal_z:.1f}mm 로 하강 중'

    def _do_fire(self):
        """당김 → 정지 → 역방향 원복 → 정지. 2차년도 시퀀스와 같은 순서다.

        ⚠ `gun_enabled` 가 꺼져 있으면 **모터로 아무것도 보내지 않는다.** 단계는
        지나간다 — 예행연습에서 나머지 흐름을 그대로 보려는 것이다.
        """
        if not self.gun_on:
            return self._enter(Step.Z_UP, 'Z 상승')
        now = time.time()
        if self._fire_phase == 0:
            # ⚠ **발사마다 다시 읽는다.** 기동 때 한 번만 읽으면 `ros2 param set`
            #   도 런치 수정도 안 먹는다 — respawn 은 **기동 당시 인자**를 다시
            #   쓰기 때문이다 (`stage_node._begin` 이 같은 이유로 매 이동 재독).
            #   건 시간은 현장에서 맞춰야 하는 값이라(2026-11-06 실측으로 1.0 →
            #   0.35) 서비스 재시작 없이 바꿀 수 있어야 한다. 재시작하면 호밍이
            #   날아간다.
            g = self.get_parameter
            self.gun_fire = float(g('gun_fire_sec').value)
            self.gun_back = float(g('gun_return_sec').value)
            self._fire_phase, self._fire_t = 1, now
            self.gun_pub.publish(Float32(data=self.gun_speed))
            self.detail = f'결속건 당김 {self.gun_fire:.1f}s'
        elif self._fire_phase == 1 and now - self._fire_t >= self.gun_fire:
            self._fire_phase, self._fire_t = 2, now
            self.gun_pub.publish(Float32(data=0.0))
            self.detail = '결속건 정지'
        elif self._fire_phase == 2 and now - self._fire_t >= 0.2:
            self._fire_phase, self._fire_t = 3, now
            self.gun_pub.publish(Float32(data=-self.gun_speed))
            self.detail = f'결속건 원복 {self.gun_back:.1f}s'
        elif (self._fire_phase == 3 and not self._lead_sent
              and float(self.get_parameter('z_up_lead_sec').value) > 0
              and now - self._fire_t >= self.gun_back + 0.2
              - float(self.get_parameter('z_up_lead_sec').value)):
            # 원복이 끝나기 전에 Z 상승을 보낸다 — 브레이크 해제 대기를 원복과 겹친다
            self._lead_sent = True
            self._send_z(self._z_up_target())
        elif self._fire_phase == 3 and now - self._fire_t >= self.gun_back:
            self._fire_phase, self._fire_t = 4, now
            self.gun_pub.publish(Float32(data=0.0))
            self.detail = '결속건 원복 완료'
        elif self._fire_phase == 4 and now - self._fire_t >= 0.2:
            self._fire_phase = 0
            self._enter(Step.Z_UP, 'Z 상승')

    def _do_z_up(self):
        """Z 를 올린다. **빠져나온 높이를 지나면 끝낸다** — 0 까지 기다리지 않는다.

        Z 이동은 그대로 진행되고, 다음 동작(다음 점의 XY, 복귀 후퇴)이 목표를
        합쳐 들어온다. 회전이 필요한 경우는 다음 점의 `Z_CLEAR` 가 0 까지
        올라오기를 다시 기다리므로 안전이 깨지지 않는다.
        """
        z = self._z()
        if z is not None and z >= self.z_clear:
            x, y = self._mm()
            return self._finish(
                f'x={x:.1f} y={y:.1f}mm z={z:.1f}mm (빠져나옴)')
        if time.time() - self._sent > 1.0:
            self._send_z(self._z_up_target())
            self.detail = f'Z 를 {self._z_up_target():.0f}mm 로 올리는 중'

    def _z_up_target(self):
        """결속 후 Z 상승 목표 — 자리의 마지막 점이면 z_safe 까지 (`lift_safe_hint`)."""
        v, t = self._lift_rx
        use = (v and bool(self.get_parameter('lift_safe_hint').value)
               and abs(t - self._goal_t) < 1.0 and self.goal_z is not None)
        return self.z_safe if use else self._z_hold()

    # ---- 발행 --------------------------------------------------------------
    def _publish(self):
        x, y = self._mm()
        self.status_pub.publish(String(data=json.dumps({
            'step': self.step.value,
            'goal_mm': ({'x': self.goal[0], 'y': self.goal[1],
                         'z': self.goal_z} if self.goal else None),
            'pose_now': self._pose(),
            'pose_want': self.want_pose,
            'current_mm': {'x': x, 'y': y, 'z': self._z()},
            'gun_enabled': self.gun_on,
            'want_gun': self.want_gun,
            'gun_now': self._gun(),
            'goals': self.goals,          # 늘었으면 내 목표가 접수된 것이다
            'detail': self.detail,
        }, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TyingSequence()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node._fail('노드 종료')
                time.sleep(0.1)
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
