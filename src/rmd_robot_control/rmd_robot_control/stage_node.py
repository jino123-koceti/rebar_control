#!/usr/bin/env python3
"""L3 — 상부 스테이지를 **mm 목표 위치로** 보낸다.

`homing_node` 가 "어떤 순서로 원점을 찾나" 를 맡듯, 이 노드는 "축을 목표까지 어떻게
보내나" 를 맡는다 (YEAR3_ARCHITECTURE.md §4 L3). **CAN 을 모른다** — 축 명령은
토픽으로 내고, 위치는 토픽으로 받는다.

## 왜 mm 인가

교차점 검출은 카메라 좌표에서 **mm** 를 낸다. 축은 **도** 로 움직인다. 그 사이를
누군가 바꿔야 하는데, 상위(인지·미션)가 축의 감속비를 알 이유가 없다. 여기서 바꾼다.

    검출 (mm) → [stage_node] → /joint_N/position (도) → position_control_node → CAN

## 원점 기준

mm 는 **호밍 원점에서의 거리**다. 그래서 호밍이 선행 조건이다. `/homing_status` 의
`refs` 에서 축별 원점 각도를 받아 기준으로 삼는다. 원점을 모르면 이동을 거부한다 —
기준 없이 절대 위치로 보내면 어디로 갈지 알 수 없다.

## 토픽

  구독  /stage/goal      geometry_msgs/Point  목표 (x,y,z) mm. NaN 인 축은 안 움직인다
        /stage/yaw_deg   std_msgs/Float32     yaw 를 **건 각도(12시 기준 도)** 로.
                                              자세 사이 임의 각도용 — `/stage/yaw_pose`
                                              는 자세 1~4 만 받는다. 발행자는
                                              `tools/test/` 의 수집 도구다
        /stage/stop      std_msgs/Empty       즉시 정지
        /homing_status   String(JSON)         원점 레퍼런스
        /safety/state    SafetyState          방향별 차단
        /control_mode    String(JSON)         제어 권한
  발행  /joint_N/position Float64MultiArray   [목표각도, 최대속도dps]
        /joint_N/speed    Float32             정지(0) 를 확실히 보낼 때
        /brake_cmd        String              축별 브레이크
        /stage/status     String(JSON)        현재 mm·목표·도달 여부

## yaw 자세를 어떻게 아는가 — **멀티턴 기준점**

⚠⚠ **단회전만으로는 못 가린다.** 단회전은 모터 1회전(건 28.8°)마다 접히고 yaw
구동범위는 1.23바퀴라, 별칭이 엉뚱한 자세 옆에 떨어지는 각도가 실제로 존재한다.
2026-10-03 에 건 +10.80° 를 **1번 자세로 읽었다**(별칭 −18.00° 가 1.26° 차이).
그 상태에서 회전을 시키면 27.6° 를 지나쳐 밀고, yaw 는 끝 리미트가 없다.
허용오차를 조여도 그런 구간이 남는다 — 원리적 한계다.

그래서 **각도를 아는 순간에 기준점을 잡고** 그 뒤로는 멀티턴 차이로 추적한다:

  · 호밍 완료 → 준비자세(`ready.yaw_pose`) 에 서 있다
  · 자세 회전 성공 → 그 자세에 서 있다

기준점이 없으면 **자세를 모르는 것으로 취급한다**(교집합 적용). 단회전 추정은
참고로만 상태에 싣는다 — 강제에는 쓰지 않는다. 전원이 꺼지면 멀티턴이 날아가
기준점도 무효이므로 재호밍이 필요하다.

## 자세별 가동 범위 (2026-10-03)

**yaw 자세에 따라 X·Y 가 갈 수 있는 거리가 다르다** — 결속건이 회전하며 간섭
방향이 바뀐다. 그래서 목표를 받으면 **지금 yaw 자세를 판별해서** 그 자세의
범위 밖이면 거부한다. 이게 없으면 검출 지점으로 보낼 때 프레임을 친다.
자세를 못 가리면(자세 사이) 네 자세의 **교집합**으로 본다 — 모르면 좁게 잡는다.

## 결속 자세 선택

결속 지점의 사분면으로 **어느 자세로 결속할지**도 같이 알려준다 (`/stage/status`
의 `pose_want`). X 가 xmax 쪽이면 1·4번, xmin 쪽이면 2·3번, Y 가 ymin 쪽이면
1·2번, ymax 쪽이면 3·4번 — 겹치면 하나로 떨어진다. 규칙은 `axes.yaml` 에 있다.
고르기만 한다 — "언제 돌릴지" 는 상위(결속 시퀀스)가 정한다.

## yaw 자세 이동 (`/stage/yaw_pose`)

**원점이 필요 없다.** 자세 판별이 현재 건 각도를 유일하게 정해 주므로 상대
이동으로 간다 (실측 도착 오차 건 +0.02°):

    목표 토픽각 = 현재 토픽각 + (현재 건각 − 목표 건각) × gear

`axis_config.ready_target()` 은 호밍이 **실제 적용한** 에지→12시 오프셋을 알아야
해서 `homing_node` 밖에서는 쓸 수 없다. 이 경로는 그 값이 필요 없다.

⚠⚠ **회전은 중간 자세를 지나간다.** 1번에서 3번으로 가면 12시와 2번을 지나므로,
XY 가 **지나가는 자세 전부의 교집합** 안에 있어야 한다. 아니면 거부한다 —
후퇴는 상위가 시킨다 (이 노드는 막는 쪽만 맡는다).

## 안전

  · `mm_per_deg` 가 `axes.yaml` 에 없으면(미측정) **이동을 거부한다.** 환산값을
    모르는 채로 움직이면 엉뚱한 거리를 간다.
  · 목표가 **현재 yaw 자세의 가동 범위 밖**이면 거부한다 (위 참조)
  · Z 는 브레이크를 풀면 떨어진다 → 이동 직전에 풀고 도달 즉시 잠근다
  · 안전 차단(`blocked_axes`)에 걸린 방향으로는 안 보낸다
  · 제어 권한이 없으면 명령하지 않는다 (mode_arbiter)
"""

import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Float32, Float64MultiArray, Int32, String
from rebar_base_interfaces.msg import SafetyState

from .axis_config import (HOME_MM_DIR, envelope_for, envelope_violation, identify_pose,
                          pose_reason,
                          load_axis_motor_ids,
                          load_envelope, load_pose_id, load_pose_select,
                          load_ready_yaw_pose, load_stage_axes, gun_from_anchor,
                          pose_from_gun, pose_label, select_pose, transit_window)

AXES = ('x', 'y', 'z')          # yaw 는 mm 개념이 아니라 여기서 다루지 않는다


def _axis_list(v):
    """축 목록 파라미터 — 'x,y' 문자열이나 ['x','y'] 리스트 둘 다 받는다.

    ⚠⚠ 기본은 **문자열**이다. 리스트로 launch 에 넘기면 ros2 launch 가 YAML
      수열로 쓰고 — `- x` / `- y` — **YAML 1.1 에서 `y` 는 불리언**이라
      (y/n/yes/no/on/off) 문자열과 불리언이 섞인 수열이 된다. rcl 이 그걸
      거부해서 `Sequence should be of same type. Value type 'bool' do not
      belong` 으로 노드가 **아예 못 뜬다** (2026-10-04 에 크래시 루프였다).
    """
    if v is None:
        return ()
    if isinstance(v, str):
        return tuple(x.strip() for x in v.split(',') if x.strip())
    return tuple(str(x).strip() for x in v if str(x).strip())


class StageNode(Node):
    def __init__(self):
        super().__init__('stage_node')

        self.declare_parameter('move_speed_dps', 30.0)
        # ⚠ **같은 dps 는 축마다 다른 mm/s 다** — 감속비가 다르다
        #   (X 0.2906 / Y 0.2227 / Z 0.0906 mm/도). 60dps 면 X 17.4 · Y 13.4 ·
        #   **Z 5.4** mm/s 가 되어 Z 가 사이클 시간을 지배했다 (2026-10-04 실측:
        #   한 점 41초 중 Z 하강·상승이 32초). `move_speed_mm_s` 를 0 보다 크게
        #   주면 축마다 환산해 **세 축을 같은 선속도**로 맞춘다.
        self.declare_parameter('move_speed_mm_s', 0.0)
        # ⚠⚠ **축별로 달라야 한다.** 2026-10-04 실측:
        #   · X·Y 는 80mm/s 까지 올려도 전류가 4.45→4.72A 로 거의 안 늘고
        #     도달오차도 ≤0.89mm 다 (속도가 아니라 정지마찰·하중이 전류를 정한다).
        #   · Z 는 행정이 80mm 뿐이라 **설정을 올려도 안 빨라진다** — 30 에서
        #     11.4mm/s, 60 에서 10.3mm/s 로 가속 한계다.
        #   · 그런데 **속도를 올리면 충돌이 세진다** — 같은 접촉인데 30mm/s 에서
        #     4.67A, 60mm/s 에서 5.93A 였다. Z 는 교차점이 아닌 곳에서 철근을
        #     찍는 축이라 느린 쪽이 안전하다.
        self.declare_parameter('move_speed_mm_s_x', 0.0)   # 0 = 공통값 사용
        self.declare_parameter('move_speed_mm_s_y', 0.0)
        self.declare_parameter('move_speed_mm_s_z', 0.0)
        # 환산한 dps 의 상한. Z 는 mm/도가 가장 촘촘해서(0.0906) 같은 mm/s 에
        # 가장 큰 dps 를 요구한다 — 상한이 없으면 Z 만 과속한다.
        self.declare_parameter('max_speed_dps', 150.0)
        # ── 충돌 감지 ──────────────────────────────────────────────────────
        # 교차점이 아닌 곳에서 Z 를 내리면 건이 **철근을 찍는다.** 작업영역
        # 검사(X·Y)로는 막을 수 없다 — 작업영역 안이어도 그 자리에 철근이 있다.
        # 그래서 전류가 뛰면 이동을 **취소하고 반대 방향으로 물러난다.**
        # ⚠ 전류는 `0xA4` 응답에 실려 오므로 **명령을 보내는 동안만** 갱신된다.
        #   표본이 안 오면 판정하지 않는다 (없는 것을 0 으로 보면 안 된다).
        self.declare_parameter('collide_detect', True)
        # ⚠⚠ **문턱은 축마다 달라야 한다.** 2026-10-04 에 Z 기준 3.0A 를 세 축에
        #   같이 썼더니 X 가 정상 이동에서 헛걸렸다 — 실측 정상 이동 전류가
        #   X 최대 3.09A·평균 2.66A, Z 최대 1.87A·평균 0.72A 로 3배 넘게 다르다
        #   (X 는 행정이 길고 질량이 크다). 속도를 올리면 전류도 오르므로
        #   **최종 속도에서 다시 재서** 넣어야 한다.
        self.declare_parameter('collide_current_a', 3.0)        # 축별 값이 없을 때
        self.declare_parameter('collide_current_a_x', 0.0)      # 0 = 공통값 사용
        self.declare_parameter('collide_current_a_y', 0.0)
        self.declare_parameter('collide_current_a_z', 0.0)
        self.declare_parameter('collide_samples', 3)       # 절대 문턱용 연속 표본
        # ── 상승분 감지 ────────────────────────────────────────────────────
        # ⚠⚠ **절대 문턱만 보면 늦다.** 2026-10-04 실측: 접촉 후 전류가
        #   1.19 → 2.03A 로 오르는 데 250ms, 거기서 문턱 2.5A 를 3표본 연속
        #   넘는 데 100ms 가 더 걸렸다 — 상승이 거의 끝날 때까지 기다린 것이다.
        #   접촉은 **급히** 오르고 정상 주행의 변동은 느리다. 그래서 이동 중
        #   전류의 느린 평균(기준선)을 따라가며 그보다 `rise` 만큼 튀면 끊는다.
        #   절대 문턱은 **느린 접촉**(기준선이 같이 올라가는 경우)용 백스톱이다.
        # 실측 정상 변동폭(2026-10-04) 위로 잡아야 한다 — Z 하강은 중력으로
        # 내려가서 전류가 0 근처에서 튀고 폭이 0.9A 다 (평균 0.4 · 최대 1.3A).
        # X 는 평균 3.9 · 최대 4.7A 로 폭이 0.8A 다.
        self.declare_parameter('collide_rise_a', 1.2)
        self.declare_parameter('collide_rise_a_x', 0.0)    # 0 = 공통값
        self.declare_parameter('collide_rise_a_y', 0.0)
        self.declare_parameter('collide_rise_a_z', 0.0)
        self.declare_parameter('collide_rise_samples', 2)
        # 기준선 시간상수. 짧으면 기준선이 접촉을 따라가 버리고, 길면 가속
        # 전류를 오래 물고 있어 헛걸린다.
        # 기준선이 **올라갈 때**의 시정수. 접촉이 자라는 시간(~1초)보다
        #   충분히 느려야 상승 경로가 산다. 내려갈 때는 아래 값을 쓴다.
        self.declare_parameter('collide_base_tau_up_sec', 6.0)
        self.declare_parameter('collide_base_tau_sec', 0.6)
        # ⚠⚠ **내려갈 때만 보는 축.** 2026-10-04: Z 를 올릴 때도 감지가 걸려
        #   결속점 3개가 전부 실패했다. 위에는 부딪힐 것이 없고, 건이 철근에
        #   걸려 빠져나올 때 전류가 오르는 것은 정상이다. 보호의 목적은
        #   **교차점이 아닌 곳으로 내려가 철근을 찍는 것**을 막는 것이다.
        self.declare_parameter('collide_down_only_axes', 'z')
        # ⚠⚠ **감지를 켤 축 — 기본 Z 만.** (2026-10-07 사용자 결정)
        #   X·Y 를 빼는 이유: 수평면 충돌은 **자세별 작업영역 강제**가 막고,
        #   전류 문턱은 감속비가 바뀌면 조용히 무효가 된다. X 는 X4-10 →
        #   X4-36 으로 바뀌며 감속비가 2.88배가 되어 4.8A 가 더는 근거가 없다.
        #   틀린 문턱은 보호가 아니라 **헛트립**이고, 그러면 결속점이 '이동만
        #   하고 하강 없이 패스' 된다 — 2026-10-04 에 실제로 그렇게 잃었다.
        #   Z 만 남기는 이유: 교차점이 아닌 곳으로 내려가 철근을 찍는 것은
        #   작업영역 검사로 **막을 수 없다**(영역 안에도 철근이 있다).
        # ⚠ X 의 진짜 위험은 충돌이 아니라 **지속 과전류**다 — 10모터가 죽은
        #   것도 가감속을 바꿔가며 돌리다 허용전류를 넘긴 쪽이 의심된다.
        #   그건 이 감지가 아니라 전류 감시가 맡아야 한다 [미구현].
        self.declare_parameter('collide_axes', 'z')
        self.declare_parameter('collide_backoff_mm', 15.0)
        # 기동 직후에는 가속 전류가 뜬다 — 그 구간은 보지 않는다
        # ⚠⚠ [2026-11-06 실측] 0.7 → **0.4**. 기동 과도가 실제로 얼마나
        #   가는지 재보니 **0.28초**면 끝난다 (브레이크 해제 0.141s →
        #   피크 1.13A@0.148s → 0.8A 미만 0.275s). 0.7 은 근거 없는 값이었다.
        #   `_hit` 이 이제 **움직이기 시작한 시점**부터 세므로 눈 감는 창이
        #   1.70초 → **0.54초**(브레이크 0.14 + 0.4)가 된다.
        #   [2차 조정] 0.4 → **0.2**. 기동 피크(1.13~1.24A)는 어차피
        #   절대 문턱 2.5A 를 못 넘고, 상승 경로는 기준선이 첫 표본으로
        #   초기화되므로 기동 순간 `a-base ≈ 0` 이다 — 유예가 덜 필요하다.
        #   실측: 감지 1.22초/1.73A → **0.98초/0.96A**.
        #   창 0.54 → 0.34초, 60mm/s 에서 깊이 32 → 20mm
        #   (아침 설정 1.7초 × 40.8mm/s = 69mm 의 3.5분의 1).
        # ⚠⚠ [2026-11-06] **속도 결손 감지** — 전류보다 빠르다.
        #   사용자 제안: "z속도를 알고 있으니 엔코더 피드백하면서 속도 대비
        #   더디거나 정체되는 곳을 충격으로 인지하도록".
        #   전류는 힘이 **쌓여야** 보이지만 위치는 접촉하는 **순간** 어긋난다.
        #   실측: 전류 경로는 접촉 후 약 0.3초 걸렸고, 그 사이 60mm/s 로
        #   17mm 를 밀고 들어간 뒤 감속에 12mm 를 더 썼다 — 스테이지가 휘고
        #   장비가 들리는 게 눈에 보일 정도였다.
        #   위치 발행을 40Hz 로 올렸으므로(0x92 응답마다 발행) 2~3표본
        #   = 0.05~0.08초에 판정할 수 있다.
        self.declare_parameter('stall_detect', True)
        # 명령 속도 대비 이 비율 **아래**면 정체로 본다
        self.declare_parameter('stall_ratio', 0.35)
        # 연속 표본 수 (40Hz 기준 3 = 0.075초)
        self.declare_parameter('stall_samples', 3)
        # ⚠ 목표 근처에서는 **정상적으로 감속**하므로 판정하지 않는다.
        #   감속 거리 v²/(2a) 에 여유를 곱해 그 안쪽은 건너뛴다.
        self.declare_parameter('stall_decel_margin', 2.0)
        # ⚠⚠ [2026-11-06] **하이브리드 판정** (사용자 제안: "z 위치 피드백 +
        #   전류 같이 하이브리드로 보면 어때?").
        #   실측에서 **배근에 닿았는데 장비가 들리며 계속 내려간 경우**가 있었다.
        #   그때 둘 다 "조금씩" 이상해지는데 각자의 문턱은 못 넘는다:
        #       위치  장비가 들리면 스테이지는 장비 기준으로 **계속 내려간다**
        #             → 완전 정체가 아니라 **느려질 뿐**이라 정체 판정이 못 잡는다
        #       전류  무거운 장비를 들어올리느라 **천천히** 오른다
        #             → 급등 문턱(+0.45A)을 늦게야 넘는다 (실측 1.39초)
        #   둘을 **AND** 로 묶으면 각각을 더 민감하게 잡아도 헛걸리지 않는다.
        #   (1번 교차점 오탐도 전류만 튀고 위치는 정상이었다 — AND 면 안 걸린다.)
        self.declare_parameter('hybrid_speed_ratio', 0.70)   # 이 아래로 느려지고
        self.declare_parameter('hybrid_rise_a', 0.25)        # 전류가 이만큼 오르면
        self.declare_parameter('hybrid_samples', 2)          # 2표본 연속이면 충돌
        self.declare_parameter('collide_grace_sec', 0.2)
        # ⚠⚠ [2026-12-07 시연 테스트] **상승 경로 헛트립 3건 — 위치는 멀쩡했다.**
        #   z -40/-41/-60mm(결속 깊이 -87~-90, 배근 한참 위)에서 +0.46~0.55A 로
        #   걸렸는데, 그 순간 Z 는 **60~70mm/s 그대로** 내려가고 있었다 (속도 결손 0).
        #   기준선이 가속 끝 무렵 확정되고 0.15~0.3초 뒤 운전 전류가 오른 것이다.
        #   닿았으면 위치가 먼저 늦어진다(`_stalled` 설명). 그래서 직전 속도가 명령의
        #   이 비율 **이상**이면 상승 경로는 걸지 않는다. 0 = 끔(예전 동작).
        #   절대 문턱·정체·하이브리드 경로는 그대로다.
        self.declare_parameter('collide_rise_need_slow', 0.0)
        # 기준선을 '시간' 이 아니라 '전류가 평탄해질 때까지' 쌓는다 (아래 _hit 참고)
        self.declare_parameter('collide_settle_a', 0.15)
        # 위치 표본이 이 시간 안에 안 바뀐 것은 '정체' 가 아니라 '미도착' 이다.
        # ⚠ **크게 잡으면 진짜 접촉을 그만큼 눈감는다** (45mm/s 에서 0.35초 = 15mm).
        #   tick(20~50ms)이 만드는 허상만 걷어내면 되므로 한 표본 주기(7Hz ≒ 143ms)
        #   바로 아래로 둔다. 사용자 지적: 공구 끝단은 **앞부분이 더 길어서**
        #   2번 자세에서는 얕은 z 에서 먼저 닿는다 — 그 접촉은 헛감지가 아니다.
        self.declare_parameter('collide_pos_stale_sec', 0.12)
        self.declare_parameter('collide_settle_n', 3)
        self.declare_parameter('collide_grace_max_sec', 1.5)
        self.declare_parameter('tolerance_mm', 1.0)
        self.declare_parameter('move_timeout_sec', 30.0)
        # ⚠ **브레이크 해제 확인이 오면 바로 출발한다.** 이 값은 확인이 안 올 때의
        #   한계시간이다 (옛 동작은 늘 이만큼 기다렸다). 한 점에 구간이 셋이라
        #   (XY·Z하강·Z상승) 고정 1초면 점당 3초가 순수 대기였고, 동작이 뚝뚝
        #   끊겨 보이는 주된 원인이었다 (2026-10-04 사용자 지적).
        self.declare_parameter('arm_sec', 1.0)
        # 도착해도 **곧바로 잠그지 않는** 축. 다음 구간이 바로 오면 해제 대기가
        # 아예 없어진다. ⚠ Z 는 넣지 않는다 — 리프팅축이라 자중 낙하한다
        # (브레이크 해제 시 출력축 12.7° 낙하 실측). yaw 도 빼 둔다.
        # ⚠ 리스트가 아니라 **문자열**이다 — 이유는 `_axis_list` 주석 참조
        self.declare_parameter('brake_hold_axes', 'x,y')
        self.declare_parameter('brake_hold_sec', 2.5)
        # yaw 주차(0x80)를 미루는 시간. 0 이면 옛 동작(즉시 주차)으로 되돌린다.
        self.declare_parameter('yaw_park_sec', 20.0)
        # ── 축별 가감속 (모터축 dps/s, 0x43) ───────────────────────────────
        # ⚠⚠ **축마다 최적값이 다르다.** 2026-10-04 에 전 축에 12000 을 넣었더니
        #   X 가 망가졌다 — 감속 구간 전류가 10.66A 까지 뛰어 **충돌 감지가
        #   헛트립**했고, 결속점이 "이동만 하고 하강 없이 패스" 됐다. 실측(X 240mm):
        #       가속 12000 → 53.2mm/s, 전류 10.66A, 트립 발생
        #       가속  3000 → 56.3mm/s, 전류  4.57A, 정상  ← 더 빠르고 전류 절반
        #       가속  1000 → 36.7mm/s, 전류  4.38A, 정상
        #   Z 는 반대로 12000 에서 가장 빠르다 (18.4mm/s, 3000 은 16.0).
        #   ⚠ `0x43` 은 ROM 에 남지 않아 **기동마다** 다시 넣어야 한다.
        #   ⚠ 0 인 축은 건드리지 않는다 (모터 기본값을 그대로 둔다).
        # ⚠⚠ [2026-11-06 실측] 5000 → **12000**. X 감속비 36:1 탓에 5000 은
        #   출력축에서 **40.4 mm/s²** 뿐이라 184mm 이동의 86% 를 가감속에 썼다.
        #   그래서 **속도를 올려도 소용없었다** — 80 → 120mm/s 로 올려도 그
        #   속도에 닿지도 못한다 (실제 최고속 86mm/s, 시간 4.28초로 동일).
        #
        #   (200,120) ↔ (0,175) 왕복 실측, X=0x145 전류 감시:
        #       5000  (40 mm/s²)   4.76 / 4.56초   X피크 2.64 / 2.43A
        #       8000  (65 mm/s²)   3.95 / 4.06초   X피크 2.62 / 2.52A
        #       12000 (97 mm/s²)   3.61 / 3.81초   X피크 2.61 / 2.89A
        #
        #   **전류가 가속과 함께 오르지 않는다** (정지마찰 지배). 정격 6.1A
        #   대비 여유 2.1배. 이동시간은 4.66 → 3.71초로 **20% 단축**.
        #
        # ⚠ 옛 기록 "전 축 12000 은 X 를 헛트립시킨다" 는 이제 해당 없다:
        #   ① 그때 X 는 X4-10(감속비 12.5) — 지금 X4-36 은 출력축에서 2.88배 부드럽다
        #   ② 충돌감지는 `collide_axes='z'` 로 **Z 에서만** 켜져 있어 X·Y 가속
        #      전류로는 헛트립이 날 수 없다
        # ⚠⚠ **같은 숫자라도 축마다 출력축 가속이 다르다.** 모터축 기준이라
        #   감속비로 나뉜다. X 만 X4-36(36:1)이고 Y·Z·yaw 는 X4-10(12.5:1) 이다
        #   (사용자 확인 2026-11-06, axes.yaml 595줄 공통값):
        #       X  12000 ÷ 36   × 0.2906 =  96.9 mm/s²
        #       Y  12000 ÷ 12.5 × 0.2227 = 213.8 mm/s²   ← X 의 2.2배
        #       Z  12000 ÷ 12.5 × 0.0906 =  87.0 mm/s²
        #   Y 가 훨씬 공격적이지만 실측 피크 2.83A(정격 7.8A 대비 2.8배 여유)로
        #   문제없었다. 축별로 값을 다르게 줄 때 이 환산을 잊지 말 것.
        # ⚠ 상부축은 자동 전류 보호가 **없다**(로그만 한다). 더 올리려면 반드시
        #   전류를 보며 단계적으로 — `tools/` 의 가속 시험 방식대로.
        self.declare_parameter('accel_dpss_x', 12000.0)
        self.declare_parameter('accel_dpss_y', 12000.0)
        # [2026-11-06] 12000 → 20000. 출력축 87 → **145 mm/s²**
        #   (Z 는 X4-10 / 12.5:1). 전류 피크 1.08A, 정격 7.8A 대비 7배 여유.
        self.declare_parameter('accel_dpss_z', 20000.0)
        # [2026-11-18] 0(모터 기본, 사실상 무제한) → **1500**. 장비 yaw 정착 시험(1→2→3→4→1 ×2)에서
        #   tol 1.0·backoff 0.4 와 함께 최종 0.1° 이내 7/8, 반대 출렁임 없음. 회전당 +0.5~1s.
        self.declare_parameter('accel_dpss_yaw', 1500.0)
        # 중재기에서 권한을 받기까지 기다리는 시간. ⚠ 0 이면 **요청 직후 50ms 에**
        # "권한 없음" 으로 판단해 중단한다 — 리모콘을 쓴 뒤에는 모드가 manual 로
        # 돌아가 있어 항상 그렇게 된다 (2026-10-04 에 yaw 회전이 그래서 죽었다).
        self.declare_parameter('grant_wait_sec', 3.0)
        # ⚠ 끄면 프레임 충돌을 막을 것이 없다. 범위를 다시 재는 동안만 끈다.
        self.declare_parameter('enforce_envelope', True)
        self.declare_parameter('yaw_speed_dps', 60.0)     # 모터축. 실측 3.5s/208°
        # [2026-11-18] 3.0 → **1.0**. 3.0 은 목표 2~3° 앞에서 끊어 끝 위치가 매번 달랐다
        #   (장비 시험: 3.0 은 3→4 에서 재보정 3회로도 못 잡음, 1.0 은 7/8 이 0.1° 이내).
        self.declare_parameter('yaw_tol_deg', 1.0)        # 도달 판정 (모터축)
        # ⚠ 건 각도 기준 도달 판정. 자세 판별 허용(±1.50°)보다 **안쪽**이어야
        #   한다 — 아니면 '도달' 직후에 자세를 못 가려 다음 동작이 거부된다.
        self.declare_parameter('yaw_gun_tol_deg', 1.0)
        # 차단 뒤 스프링백이 정착할 때까지 기다리는 시간
        # ⚠⚠ [2026-11-06] 이 값은 **상한**이 됐다. 예전에는 차단 뒤 무조건
        #   이만큼 기다렸는데, 사용자가 "자세변경에서 1초쯤 멈춰 있다" 고
        #   본 멈춤의 정체가 이것이다 — 0.8초 동안 **아무것도 안 한다.**
        #   스프링백이 끝나기를 기다리는 것이므로 **각도가 실제로 멈추면**
        #   더 기다릴 이유가 없다. yaw 엔코더가 7.5Hz 라 2표본 ≈ 0.27초다.
        self.declare_parameter('yaw_settle_sec', 0.8)
        # 이 각도(건 기준) 안쪽으로 안 움직이면 '멈췄다'
        self.declare_parameter('yaw_settle_still_deg', 0.05)
        # 연속 몇 표본이 멈춰 있어야 하는가
        self.declare_parameter('yaw_settle_still_n', 2)
        # 정착 후 재보정 최대 횟수. 안 줄어들면 기구 문제다
        self.declare_parameter('yaw_settle_passes', 3)
        # ⚠⚠ **오버슈트 선보정** (건 도). 차단하면 축이 **가던 방향으로 더 흘러
        #   간다** — 실측 5건이 전부 진행 방향이었다 (1→2 -3.92 vs 목표 -6.33,
        #   2→3 +6.83 vs +4.60, 3→4 +17.71 vs +15.18, 4→3 +0.79 vs +4.60,
        #   2→1 -18.20 vs -16.77). 백래시가 반대로 미는 것이 아니다.
        #   그래서 **그만큼 덜 가게 조준**하면 흘러간 자리가 목표가 된다 —
        #   왕복(넘어갔다 되돌아옴)이 사라지고 한 번에 들어온다.
        #   정착 재보정은 **그대로 남긴다** — 선보정이 빗나가도 받쳐준다.
        # ⚠⚠ [2026-10-07 재측정] **2.3 → 0.0.** 2.2~2.5° 는 **400dps 때** 값이다.
        #   속도를 200dps 로 내리자 오버슈트가 **0.22°** 로 떨어졌다 (선보정 2.3°
        #   를 걸었더니 2.08° **모자라게** 끝난 것으로 역산). 즉 이것은 감속
        #   오버런이고 **속도에 의존**한다 — 속도를 늦춘 것이 해결의 본체였다.
        #   0.22° 는 허용(±1.0°) 안이라 선보정 없이도 첫 패스에서 끝난다.
        #   ⚠ 속도를 다시 올리면 이 값도 다시 재야 한다.
        self.declare_parameter('yaw_overshoot_gun_deg', 0.0)
        # ⚠⚠ [2026-10-08] **정착 재보정 회차는 판정과 속도를 따로 쓴다.**
        #   재보정이 `yaw_tol_deg`(3.0 모터축 = 건 0.240°)를 물려받으면 그 아래로
        #   못 내려가고 맴돈다. 속도도 낮춘다 — 오버슈트는 속도에 비례하고
        #   (400dps 2.2° / 200dps 0.22°) 보정 이동량은 모터축 몇 도뿐이다.
        #   실측 근거와 수치는 `teleop.launch.py` 의 `yaw_gun_tol_deg` 주석에.
        # 회차 도달 판정 (모터축). ⚠ **L1 의 `position_tolerance`(1.0°)보다
        #   촘촘하면 안 된다** — L1 이 먼저 '도달' 로 손을 떼므로 L4 가 영원히
        #   만족 못 하고 재전송하며 왕복한다 (2026-11-05 실측 2.5초/회차).
        self.declare_parameter('yaw_fine_tol_deg', 1.0)
        # ⚠ [2026-12-03] **같은 자세 안 건각 미세 조정은 그 자세의 작업영역만 본다.** 기본 꺼짐.
        #   `/stage/yaw_deg` 검사는 지금·목표 각도 앞뒤 **반 주기(±14.4°)** 안의 자세를 전부
        #   끌어들인다 (자세 사이에서 출발하는 경우를 위한 보수 규칙). 그래서 대각 결속의
        #   1° 미세 조정(2번 자세 −6.02° → −4.89°)도 12시·1번까지 지나가는 회전으로 보고
        #   2번∩12시∩(건 −2.7°) 교집합(Y 76.2~249.9)을 요구했다 — 직전 점이 Y 57mm 라 거부,
        #   그 점은 실패 (2026-12-03 실장비 두 번). `tying_sequence` 는 같은 자세 미세
        #   조정에 후퇴를 안 하도록 설계돼 있어(diag_max_dev_deg 1.4° < tol_gun) 둘이 어긋났다.
        #   켜면: 지금·목표가 **둘 다 같은 자세의 판별 허용(tol_gun) 안**일 때만 그 자세 하나로
        #   검사한다 — 실제로 이웃 자세를 지나지 않는다. 그 밖은 기존 규칙 그대로.
        #   호출마다 읽는다 (`ros2 param set` 즉시 반영).
        self.declare_parameter('fine_yaw_same_pose', False)
        self.declare_parameter('yaw_fine_speed_dps', 60.0)  # 회차 회전 속도
        # ⚠⚠ [2026-11-18] **재보정이 회전 방향을 뒤집으면 백래시만큼 반대로 넘친다.**
        #   장비 시험(가감속 1000~2000): 재보정이 난 회전은 전부 -0.32 → +0.37 처럼 반대쪽으로
        #   넘어갔다. 뒤집는 재보정이면 이만큼(건 °) **더 지나가게** 조준하고, 다음 회차가
        #   원래 회전 방향으로 들어오게 한다 (백래시를 늘 같은 쪽으로 몬다). 0 = 끔.
        self.declare_parameter('yaw_backoff_gun_deg', 0.4)

        g = self.get_parameter
        self.speed = float(g('move_speed_dps').value)
        self.speed_mm_s = float(g('move_speed_mm_s').value)
        self.speed_ax = {ax: float(g(f'move_speed_mm_s_{ax}').value)
                         for ax in ('x', 'y', 'z')}
        self.max_dps = float(g('max_speed_dps').value)
        self.hit_on = bool(g('collide_detect').value)
        self.hit_a = float(g('collide_current_a').value)
        self.hit_a_ax = {ax: float(g(f'collide_current_a_{ax}').value)
                         for ax in ('x', 'y', 'z')}
        self.hit_n = int(g('collide_samples').value)
        self.rise_a = float(g('collide_rise_a').value)
        self.rise_ax = {ax: float(g(f'collide_rise_a_{ax}').value)
                        for ax in ('x', 'y', 'z')}
        self.rise_n = int(g('collide_rise_samples').value)
        self.base_tau = float(g('collide_base_tau_sec').value)
        self.base_tau_up = float(g('collide_base_tau_up_sec').value)
        self.down_only = _axis_list(g('collide_down_only_axes').value)
        self.hit_axes = _axis_list(g('collide_axes').value)
        self.base_a = {}           # 축 → 전류 기준선(A). 이동 중에만 갱신한다
        self.rise_cnt = {}         # 축 → 상승분 초과 연속 횟수
        self._base_t = {}          # 축 → 기준선 갱신 시각
        self._base_ok = {}         # 축 → 기준선이 확정됐는가(무장)
        self._settle_cnt = {}      # 축 → 전류가 평탄한 연속 표본 수
        self.hit_back = float(g('collide_backoff_mm').value)
        self.stall_on = bool(g('stall_detect').value)
        self.pos_stale = float(g('collide_pos_stale_sec').value)
        self.stall_ratio = float(g('stall_ratio').value)
        self.stall_n = int(g('stall_samples').value)
        self.stall_margin = float(g('stall_decel_margin').value)
        self.hyb_ratio = float(g('hybrid_speed_ratio').value)
        self.hyb_rise = float(g('hybrid_rise_a').value)
        self.hyb_n = int(g('hybrid_samples').value)
        self._hyb_cnt = {}
        self._stall_cnt = {}
        self._v_ratio = {}       # 축 → (시각, 실제/명령 속도비)
        self._stall_last = {}      # 축 → (시각, mm)
        self._pos_chg = {}         # 축 → (위치값이 **바뀐** 시각, mm)
        self._stall_moved = {}     # 축 → 이번 이동에서 제대로 움직인 적 있나
        self.hit_grace = float(g('collide_grace_sec').value)
        self.settle_a = float(g('collide_settle_a').value)
        self.settle_n = int(g('collide_settle_n').value)
        self.grace_max = float(g('collide_grace_max_sec').value)
        self.cur_a = {}            # 축 → 최근 전류(A). 표본이 없으면 키가 없다
        self.hit_cnt = {}          # 축 → 문턱 초과 연속 횟수
        self.retreating = None     # 후퇴 중인 축 (그 동안 다시 판정하지 않는다)
        self.tol_mm = float(g('tolerance_mm').value)
        self.timeout = float(g('move_timeout_sec').value)
        self.arm_sec = float(g('arm_sec').value)
        self.hold_axes = _axis_list(g('brake_hold_axes').value)
        self.hold_sec = float(g('brake_hold_sec').value)
        self.yaw_park_sec = float(g('yaw_park_sec').value)
        self._yaw_park_at = None   # yaw 지연 주차 예약 시각 (None = 예약 없음)
        self.brake_rel = {}        # 축 → 브레이크 해제 확인 (None = 모름)
        self._brake_ok_t = {}      # 축 → **해제가 확인된 시각** (충돌 유예 기준)
        self._lock_at = {}         # 축 → 이 시각 뒤에 잠근다 (유예 중)
        self.t_grant_lost = 0.0    # 권한을 마지막으로 쥐고 있던 시각
        self._arm_t = {}           # 축 → 해제 요청 시각 (축별 대기용)
        self.grant_wait = float(g('grant_wait_sec').value)
        self.enforce = bool(g('enforce_envelope').value)
        self.yaw_speed = float(g('yaw_speed_dps').value)
        self.yaw_tol = float(g('yaw_tol_deg').value)
        self.yaw_gun_tol = float(g('yaw_gun_tol_deg').value)
        self.yaw_settle_sec = float(g('yaw_settle_sec').value)
        self.yaw_still_deg = float(g('yaw_settle_still_deg').value)
        self.yaw_still_n = int(g('yaw_settle_still_n').value)
        self._yaw_still = 0
        self._yaw_still_g = None
        self.yaw_max_pass = int(g('yaw_settle_passes').value)
        self.yaw_over = float(g('yaw_overshoot_gun_deg').value)
        self.yaw_fine_tol = float(g('yaw_fine_tol_deg').value)
        self.yaw_fine_speed = float(g('yaw_fine_speed_dps').value)
        self.yaw_backoff = float(g('yaw_backoff_gun_deg').value)
        self._yaw_dir = 0.0

        # yaw 도 같이 싣는다 — 관절 발행·브레이크·위치 구독 경로를 공유한다.
        # mm 환산이 없는 축이라 `mm_of`/`deg_of` 는 AXES 에만 쓴다.
        self.ax = load_stage_axes(AXES + ('yaw',))
        missing = [n for n, c in self.ax.items()
                   if n in AXES and c['mm_per_deg'] is None]
        if missing:
            self.get_logger().warning(
                f"mm_per_deg 미측정: {', '.join(missing)} — 그 축은 이동을 거부합니다. "
                f"tools/test/stage_scale_measure.py 로 재서 axes.yaml 에 적으세요")

        self.pos_pubs = {n: self.create_publisher(
            Float64MultiArray, f"/joint_{c['joint']}/position", 10)
            for n, c in self.ax.items() if c['joint']}
        self.spd_pubs = {n: self.create_publisher(
            Float32, f"/joint_{c['joint']}/speed", 10)
            for n, c in self.ax.items() if c['joint']}
        self.brake_pub = self.create_publisher(String, '/brake_cmd', 10)
        self.mode_pub = self.create_publisher(String, '/control_mode_request', 10)
        self.status_pub = self.create_publisher(String, '/stage/status', 10)

        self.deg = {n: None for n in self.ax}     # 현재 모터각(도). yaw 포함
        for n, c in self.ax.items():
            if c['motor']:
                self.create_subscription(
                    Float32, f"/motor_{c['motor']}_position",
                    (lambda k: (lambda m: self.deg.__setitem__(k, m.data)))(n), 10)

        self.refs = {}                            # 호밍 원점(도)
        self.create_subscription(String, '/homing_status', self._on_homing, 10)
        self.safety = None
        self.create_subscription(SafetyState, '/safety/state', self._on_safety, 1)
        self.mode = None
        self.create_subscription(String, '/control_mode', self._on_mode, 10)
        self.create_subscription(Point, '/stage/goal', self._on_goal, 10)
        # 각도 목표. 캘리브레이션이 카메라→**축 각도** 로 바로 맞춰지면 mm 환산이
        # 필요 없다 (변환이 환산까지 흡수한다). mm_per_deg 실측 전에도 쓸 수 있다.
        self.create_subscription(Point, '/stage/goal_deg', self._on_goal_deg, 10)
        self.create_subscription(Empty, '/stage/stop', lambda m: self._stop('정지 명령'), 10)

        # ── 자세별 가동 범위 ────────────────────────────────────────────
        self.env = load_envelope()
        self.sel = load_pose_select()
        self.pose_id = load_pose_id('yaw')
        self.yaw_single = None          # yaw 단회전값 (참고용 — 별칭이 있다)
        self.yaw_multi = None           # yaw 멀티턴 (기준점과의 차이로 각도를 낸다)
        self.yaw_anchor = None          # (멀티턴, 건각) — 각도를 아는 순간에 잡는다
        self.yaw_anchor_src = ''
        self._anchor_tried = False
        self._homing_state = None       # 전이 판정용 (None = 아직 못 봤다)
        self.ready_pose = load_ready_yaw_pose()
        self.yaw_brake = None           # 0x9A DATA[3] — 해제 확인 전엔 안 움직인다
        for _n, _c in self.ax.items():
            if _c.get('motor'):
                self.create_subscription(
                    Bool, f"/motor_{_c['motor']}/brake",
                    (lambda k: (lambda m: self._on_brake(k, bool(m.data))))(_n),
                    10)
        yaw_mid = load_axis_motor_ids(('yaw',)).get('yaw')
        if yaw_mid:
            self.create_subscription(
                Int32, f"/motor_{yaw_mid}/encoder_single",
                lambda m: setattr(self, 'yaw_single', m.data), 10)
            self.create_subscription(
                Int32, f"/motor_{yaw_mid}/encoder_multi",
                self._on_yaw_multi, 10)
            self.create_subscription(
                Bool, f"/motor_{yaw_mid}/brake",
                lambda m: setattr(self, 'yaw_brake', m.data), 10)
        for _n, _c in self.ax.items():
            if _c.get('motor') and _c.get('mm_per_deg'):
                self.create_subscription(
                    # ⚠ `motor` 는 이미 "0x147" 꼴의 **문자열**이다 (axis_config
                    #   가 그렇게 만든다) — hex() 를 씌우면 TypeError 로 노드가
                    #   아예 못 뜬다. 위 위치 토픽도 같은 형식을 쓴다.
                    Float32, f"/motor_{_c['motor']}/current",
                    (lambda nm: (lambda m: self.cur_a.__setitem__(nm, float(m.data))))(_n),
                    10)
        self.create_subscription(Int32, '/stage/yaw_pose', self._on_yaw_pose, 10)
        self.create_subscription(
            Float32, '/stage/yaw_deg', self._on_yaw_deg, 10)
        # 사람이 "지금 눈으로 보니 N번 자세다" 를 알려주는 경로. 재시작으로 기준점을
        # 잃었을 때 재호밍(64초) 없이 복구한다. ⚠ 사람이 틀리면 그대로 틀린다 —
        # 자동으로는 절대 보내지 않는다 (ros2 topic pub 전용).
        self.create_subscription(Int32, '/stage/yaw_declare', self._on_declare, 10)
        self.yaw_moving = False
        self.yaw_tgt = None
        self.yaw_want = None
        # 회전 중 XY 를 움직여도 되는 범위 (지나가는 자세들의 교집합).
        # 박스는 볼록하므로 이 안에서만 움직이면 모든 중간 자세에서 안전하다.
        self.yaw_win = None
        self._yaw_sent = 0.0
        self._yaw_best = None
        self._yaw_worse = 0
        self._yaw_settle = None   # (시작시각, 사유) — 차단 뒤 정착 확인
        self._yaw_pass = 0        # 정착 후 재보정 횟수
        if self.env is None:
            self.get_logger().warning(
                "자세별 가동 범위가 없다 (axes.yaml 의 stage.envelope) — "
                "범위 검사를 하지 않는다. 자세에 따라 프레임을 칠 수 있다")
        elif not self.enforce:
            self.get_logger().warning(
                "enforce_envelope=false — 범위 밖 목표를 막지 않는다")

        self.target = {}          # 축 → 목표값
        self.target_unit = 'mm'   # 'mm' 또는 'deg' — 목표가 어느 단위인가
        self.t_start = 0.0
        self.t_arm = 0.0
        self.moving = False
        self.rejects = 0          # 거부 횟수. 상위가 "내 명령이 거부됐나" 를 가린다
        self.detail = '대기'

        # 축별 가감속을 기동 때 한 번 넣는다. CAN 이 열린 뒤여야 하므로 늦게 부른다.
        self.accel_pub = self.create_publisher(String, '/motor_accel', 10)
        self._accel_timer = self.create_timer(4.0, self._apply_accel)
        self.create_timer(0.05, self.tick)
        # 유예가 끝난 축의 브레이크를 잠근다 (`brake_hold_axes`)
        self.create_timer(0.2, self._lock_tick)
        # ⚠⚠ **2Hz 는 느리다.** 상위가 이 상태로 겹침을 판단한다 —
        #   `Z_UP` 은 Z 가 -12mm 를 지나면 끝내고 다음 점의 XY 를 합치는데,
        #   Z 가 17mm/s 로 올라오면 0.5초 표본 사이에 8.5mm 가 지나간다.
        #   그래서 "-12 를 넘었다" 를 알아챌 때 실제 Z 는 이미 0 근처고,
        #   겹칠 구간(약 0.7초)이 **지연에 통째로 먹혔다** (2026-10-04:
        #   "z 끝나고 xy 움직이는 것 같다" 는 지적의 실제 원인).
        #   `xy_blend_mm`(목표 40mm 안에서 Z 하강 선행)도 XY 80mm/s 면 0.5초에
        #   지나가므로 2Hz 로는 그 창을 못 본다.
        #   tick 과 같은 20Hz 로 올린다 — JSON 한 줄이라 부하는 무시할 수 있다.
        self.create_timer(0.05, self._publish_status)
        self.get_logger().info(
            "스테이지 노드 시작 — /stage/goal (mm) 로 목표를 준다. "
            "mm 는 호밍 원점 기준이다")

    # ---- 입력 --------------------------------------------------------------
    def _on_homing(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        refs = d.get('refs') or {}
        for k, v in refs.items():
            if v is not None:
                self.refs[k] = float(v)
        # 호밍이 끝나면 yaw 는 준비자세에 서 있다 — **각도를 아는 순간**이다.
        # ⚠ `done` 은 그 뒤로도 계속 발행된다(상태이지 사건이 아니다). 보이는
        #   대로 잡으면, 호밍 뒤 yaw 가 움직인 다음 재시작한 노드가 "지금 준비
        #   자세" 로 **틀리게** 고정한다. 그래서 **전이에서만** 잡는다. 첫 관측은
        #   이전 상태를 모르므로 잡지 않는다 — 그때는 기준점 없음(= 모름)이 맞다.
        st = d.get('state')
        prev, self._homing_state = self._homing_state, st
        if (st == 'done' and prev not in (None, 'done') and 'yaw' in refs
                and self.ready_pose is not None and self.yaw_multi is not None):
            self._anchor(self.ready_pose, '호밍 완료',
                         gun=self._measured_gun(self.ready_pose))

    def _on_safety(self, msg):
        self.safety = msg

    def _on_mode(self, msg):
        try:
            self.mode = (json.loads(msg.data) or {}).get('mode')
        except ValueError:
            pass

    # ---- 자세 --------------------------------------------------------------
    def _anchor(self, pose, why, gun=None):
        """그 자세에 서 있다고 **아는** 순간에 기준점을 잡는다.

        ⚠ `gun` 이 있으면 **그 실측 각도**를 쓴다. 자세의 공칭 각도를 박으면
        허용오차(±1.5°)만큼 틀어진 채로 고정되고, 그 뒤 모든 각도가 그만큼
        틀린다 — 2026-10-03 에 12시에서 0.84° 어긋났다. 단회전이 유일하게
        갈리면 각도를 **정확히** 알 수 있으므로 그 값을 쓰는 것이 맞다.
        (`yaw_single` 과 `yaw_multi` 는 같은 0x61 응답에서 나와 서로 맞는다 —
         움직이는 중에 잡아도 어긋나지 않는다.)
        """
        g = gun if gun is not None else (
            ((self.pose_id or {}).get('poses') or {}).get(pose, {}).get('gun'))
        if g is None or self.yaw_multi is None:
            return
        same = (self.yaw_anchor is not None
                and abs(self.yaw_anchor[0] - self.yaw_multi) < 50
                and abs(self.yaw_anchor[1] - g) < 0.01)
        self.yaw_anchor = (self.yaw_multi, float(g))
        self.yaw_anchor_src = why
        self._save_yaw_anchor()
        if not same:
            self.get_logger().info(
                f"yaw 기준점 — {pose_label(pose)} (건 {g:+.2f}°, "
                f"멀티턴 {self.yaw_multi}) · {why}")

    def _on_declare(self, msg):
        """사람이 현재 자세를 선언한다 → 기준점으로 잡는다."""
        want = int(msg.data)
        if ((self.pose_id or {}).get('poses') or {}).get(want) is None:
            return self._reject(f'모르는 자세 {want}')
        if self.yaw_multi is None:
            return self._reject('yaw 멀티턴을 못 받고 있다')
        # ⚠ [2026-10-07] **실측 각도를 넘긴다.** 빠져 있어서 선언이 늘 자세의
        #   공칭 각도를 박았다 — 단회전이 유일하게 갈리면 정확한 각도를 아는데도
        #   버리고 있었다. 그날 2번 자세를 선언했더니 참값 -4.92° 대신 -6.33° 가
        #   들어가 **1.41° (건 끝 16mm) 틀어진 채** 고정됐다. `_yaw_done` 은
        #   원래 넘기고 있었는데 이 경로만 누락이었다 (`_anchor` 주석 참고).
        self._anchor(want, '사람이 선언', gun=self._measured_gun(want))
        self._publish_status()

    def _measured_gun(self, pose):
        """그 자세에 서 있다고 **아는** 상태에서 단회전으로 읽은 **실측 각도**.
        읽을 수 없으면 None.

        공칭 각도보다 정확하다 (위 `_anchor` 참고). 자세가 다르게 나오면 쓰지
        않는다 — 엉뚱한 각도를 기준점으로 박는 것이 더 나쁘다.

        ⚠⚠ [2026-10-08] **별칭 자세(1번·4번)도 각도는 읽을 수 있다.**
        `identify_pose` 가 거부하는 것은 "1번인가 4번인가" 뿐이고, 각도 후보는
        `candidates` 로 함께 돌려준다. **자세는 이 함수의 인자로 이미 주어졌으므로**
        후보 중 그 자세 공칭에 맞는 것을 고르면 된다. 별칭 간격이 28.8° 인데
        자세 허용오차는 1.5° 이므로 맞는 후보는 **항상 하나뿐**이다 — 엉뚱한
        가지를 고를 수 없다 (하나가 아니면 포기한다).

        왜 필요한가 — 공칭으로 덮는 동안 1번 자세는 보고 오차가 늘 0.00° 였지만
        멀티턴으로 복원한 실제 각도는 2026-10-08 하루에 **1.52°(건끝 16.7mm)**
        를 오갔고 회전마다 한 방향으로 쌓였다 (참값을 버리니 다음 회전 목표가
        틀린 값에서 계산된다). 실측되는 2번·3번은 0.65° / 0.04° 였다.
        """
        got, info = identify_pose(self.pose_id, self.yaw_single)
        if got == pose and isinstance(info, dict):
            return info.get('gun_now')
        if isinstance(info, dict) and info.get('ambiguous'):
            want = ((self.pose_id or {}).get('poses') or {}).get(pose, {}).get('gun')
            tol = (self.pose_id or {}).get('tol_gun')
            if want is None or tol is None:
                return None
            near = [g for g in (info.get('candidates') or [])
                    if abs(g - want) <= tol]
            if len(near) == 1:
                return near[0]
        return None

    def gun_now(self):
        """지금 건 각도 (기준점 기준). 기준점이 없으면 None."""
        return gun_from_anchor(self.pose_id, self.yaw_anchor, self.yaw_multi)

    def cur_pose(self):
        """지금 yaw 자세. (번호|None, 설명).

        **기준점이 없으면 모르는 것으로 둔다** — 단회전 추정은 별칭 때문에
        틀릴 수 있어 강제에 쓰지 않는다 (모듈 문서 참고).
        """
        g = self.gun_now()
        if g is None:
            # 기준점이 없어도 **단회전이 유일하게 갈리면** 그걸로 잡는다.
            # `identify_pose` 가 후보를 구동범위로 걸러 모호하면 거부하므로,
            # 성공한 결과는 별칭이 없다 (12시·2번·3번). 1번·4번은 거부된다.
            got, det = identify_pose(self.pose_id, self.yaw_single)
            if got is None:
                return None, f"yaw 자세를 모른다 — {pose_reason(det)}"
            # 공칭 각도가 아니라 **단회전에서 나온 실측 각도**로 잡는다
            self._anchor(got, '단회전 (별칭 없음)', gun=det.get('gun_now'))
            g = self.gun_now()
            if g is None:
                return None, 'yaw 멀티턴을 못 받고 있다'
            return got, f"{pose_label(got)} (건 {g:+.2f}°, 단회전으로 확정)"
        pose, detail = pose_from_gun(self.pose_id, g)
        if pose is None:
            return None, str(detail)
        return pose, f"{pose_label(pose)} (건 {g:+.2f}°, 오차 {detail['err_gun']:+.2f}°)"

    def _envelope_check(self, want_mm):
        """목표 mm 가 현재 자세의 가동 범위 안인가. 밖이면 사유, 안이면 None.

        자세를 못 가리면 교집합으로 본다 — 모르면 좁게 잡는 쪽이 안전하다.
        """
        if self.env is None or not self.enforce:
            return None
        pose, why = self.cur_pose()
        bad = envelope_violation(self.env, pose, want_mm)
        if bad is None:
            return None
        hint = ''
        if self.sel:
            w, _ = select_pose(self.sel, want_mm.get('x'), want_mm.get('y'), pose)
            if w is not None and w != pose:
                ok = envelope_violation(self.env, w, want_mm) is None
                hint = (f" → {pose_label(w)}로 돌리면 "
                        f"{'갈 수 있다' if ok else '역시 범위 밖이다'}")
        return f"{bad} [지금 {why}]{hint}"

    def _reload_yaw(self):
        """yaw 이동 파라미터를 **회전마다** 다시 읽는다 [2026-11-18].
        기동 때만 읽어서 값 하나 바꿀 때마다 재시작 → 기준점 소실 → 재호밍이었다."""
        g = self.get_parameter
        self.yaw_speed = float(g('yaw_speed_dps').value)
        self.yaw_tol = float(g('yaw_tol_deg').value)
        self.yaw_gun_tol = float(g('yaw_gun_tol_deg').value)
        self.yaw_settle_sec = float(g('yaw_settle_sec').value)
        self.yaw_still_deg = float(g('yaw_settle_still_deg').value)
        self.yaw_still_n = int(g('yaw_settle_still_n').value)
        self.yaw_max_pass = int(g('yaw_settle_passes').value)
        self.yaw_over = float(g('yaw_overshoot_gun_deg').value)
        self.yaw_fine_tol = float(g('yaw_fine_tol_deg').value)
        self.yaw_fine_speed = float(g('yaw_fine_speed_dps').value)
        self.yaw_backoff = float(g('yaw_backoff_gun_deg').value)

    def _on_yaw_pose(self, msg):
        """yaw 를 1~4번 자세(또는 0=12시)로 돌린다. 상대 이동이라 원점이 필요 없다."""
        want = int(msg.data)
        info = self.pose_id
        if self.moving or self.yaw_moving:
            return self._reject('이미 이동 중이다 — /stage/stop 후 다시')
        if not info or want not in info['poses']:
            return self._reject(f'모르는 자세 {want} '
                                f'(axes.yaml 의 pose_offset_from_noon_gun_deg)')
        c = self.ax.get('yaw') or {}
        if not c.get('joint') or self.deg.get('yaw') is None:
            return self._reject('yaw: 축 정의나 현재 위치가 없다')
        cur, why = self.cur_pose()
        if cur is None:
            # ⚠⚠ [2026-10-07] **자세 사이여도 회전한다.** 회전에 필요한 것은 자세
            #   번호가 아니라 **건 각도**다 (아래 목표 계산이 그것만 쓴다). 예전에는
            #   번호가 없으면 거부했는데, 자세 사이일 때가 바로 회전이 필요한
            #   때다 — 그날 리모콘 S23/S24 가 먹지 않고(요청은 나가는데 거부),
            #   미션도 자세 사이에 빠진 뒤 남은 점 전부가 거부됐다.
            # ⚠ 전환 안전 검사(`_transit_block`·`transit_window`)는 자세 번호로
            #   하므로, **실제로 지나갈 구간을 덮는 쪽**을 출발로 잡는다 — 목표에서
            #   먼 이웃이다. 스치는 자세 집합이 실제보다 넓어져 더 보수적이다.
            g0 = self.gun_now()
            if g0 is None:
                return self._reject(f'현재 yaw 자세를 못 가린다 — {why}')
            ps = info['poses']
            up = ps[want]['gun'] > g0
            side = [(k, v) for k, v in ps.items()
                    if (v['gun'] <= g0 if up else v['gun'] >= g0)]
            if not side:
                return self._reject(f'현재 yaw 자세를 못 가린다 — {why}')
            cur = (max(side, key=lambda kv: kv[1]['gun'])[0] if up
                   else min(side, key=lambda kv: kv[1]['gun'])[0])
            self.get_logger().warning(
                f'yaw 자세 사이 (건 {g0:+.2f}°) — 회전은 건 각도로 한다. '
                f'전환 검사는 {pose_label(cur)} 출발로 **넓게** 본다')
        if cur == want:
            # 한도 때문에 지웠다가 되돌림 (2026-10-03) — 상태에도 남아야 상위가 본다
            self.detail = f'{pose_label(want)} — 이미 그 자세다'
            self.get_logger().info(self.detail)
            return self._publish_status()
        stop = self._safety_stop()
        if stop:
            return self._reject(stop)

        bad = self._transit_block(cur, want)
        if bad:
            return self._reject(bad)
        # 회전 중 XY 를 어디까지 움직여도 되는지 기억한다 (아래 `_on_goal` 이 쓴다)
        self.yaw_win = (transit_window(self.env, self.pose_id, cur, want)[0]
                        if self.env is not None and self.enforce else None)

        g = info['poses']
        # 기동 때 한 번만 읽으면 런타임 변경이 안 먹는다 — 명령마다 다시 읽는다
        self._reload_yaw()
        self.yaw_want = want
        # ⚠ 현재 건 각도는 **기준점**에서 낸다. 위치 토픽(0x92)은 멈추면 묵고,
        #   단회전은 별칭이 있다 — 둘 다 여기서 쓰면 안 된다.
        # ⚠⚠ **부호는 `현재 − 목표` 가 맞다. 바꾸지 말 것.**
        #   [2026-10-07 오판 기록] 이것을 `목표 − 현재` 로 "고쳤다가" 실장비에서
        #   1번→2번이 반대로 돌았다 (`모터축 +130.1°` 명령 → 건 -16.77°→-17.32°).
        #   즉 **`+모터 → −건`** 이다. 오판의 근거는 호밍 로그의 "탐색 방향 +1 로
        #   건 각도가 증가했다" 였는데, 호밍은 **속도 명령**(`/joint_*/speed`)이고
        #   여기는 **위치 명령**(`/joint_*/position`)이라 부호 규약이 다르다.
        #   **한 경로의 부호를 다른 경로에 끌어다 쓰지 말 것.**
        # ⚠ **오버슈트만큼 덜 간다.** 진행 방향을 부호로 잡아 그 반대로 뺀다.
        d_gun = g[want]['gun'] - self.gun_now()          # 가야 할 건 각도(부호 포함)
        pre = math.copysign(min(self.yaw_over, abs(d_gun) / 2.0), d_gun) \
            if d_gun else 0.0
        self.yaw_tgt = (self.deg['yaw']
                        + (self.gun_now() - (g[want]['gun'] - pre)) * info['gear'])
        self._yaw_dir = math.copysign(1.0, self.yaw_tgt - self.deg['yaw'])
        self.yaw_moving = True
        self._yaw_best, self._yaw_worse = None, 0
        self._yaw_settle, self._yaw_pass = None, 0
        # ⚠ `t_grant_lost` 도 같이 초기화한다 — 안 하면 묵은 값이 남아
        #   회전 시작 즉시 "제어 권한 없음" 으로 멈춘다 (2026-10-04, 권한 판정을
        #   '잃은 지 얼마나 됐는가' 로 바꿀 때 이 경로를 빼먹었다).
        self.t_start = self.t_arm = self.t_grant_lost = time.time()
        self._yaw_park_at = None        # 다시 쓰므로 지연 주차 취소
        self._yaw_sent = 0.0
        self.detail = f'{pose_label(cur)} → {pose_label(want)} — 브레이크 해제 대기'
        self._brake('release', 'yaw')
        self._request_control('auto')
        self.get_logger().info(
            f"yaw 회전 — {pose_label(cur)} → {pose_label(want)} "
            f"(건 {g[cur]['gun']:+.2f}° → {g[want]['gun']:+.2f}°, "
            f"모터축 {self.yaw_tgt - self.deg['yaw']:+.1f}°)")

    def _on_yaw_deg(self, msg):
        """yaw 를 **건 각도(12시 기준, 도)** 로 돌린다. 자세 사이 임의 각도용.

        왜 필요한가 (2026-10-07): `/stage/yaw_pose` 는 자세 1~4 만 받아서 **자세
        사이로는 갈 수 없다.** 리모콘(S23/S24)도 자세 단위다. 그래서 "1번에서
        4번까지 조금씩 돌리며 각도-영상 데이터를 모으는" 일을 할 수 없었다.

        ⚠⚠ **yaw 는 끝 리미트가 없다.** 각도를 그대로 받으면 구동범위 밖으로
          밀어붙일 수 있고, 그러면 기구부에 박는다 — 2026-10-07 에 탐색 방향이
          틀려 실제로 박았고 커플링이 미끄러졌다. 그래서 두 겹으로 막는다:
            ① 목표가 **가동범위(gun_lo~gun_hi) 안**인가
            ② 목표를 감싸는 **양쪽 자세 모두**에 대해 전환 검사를 통과하는가
          ②가 핵심이다. 전환 검사는 자세 번호 기준이라 임의 각도를 직접 못 보는데,
          **감싸는 두 자세가 모두 안전하면 그 사이도 안전하다** — 가동범위 박스는
          볼록하기 때문이다 (`_transit_block` 과 같은 근거).
        """
        info = self.pose_id
        if self.moving or self.yaw_moving:
            return self._reject('이미 이동 중이다 — /stage/stop 후 다시')
        if not info:
            return self._reject('자세 판별 정보가 없다 (axes.yaml 확인)')
        c = self.ax.get('yaw') or {}
        if not c.get('joint') or self.deg.get('yaw') is None:
            return self._reject('yaw: 축 정의나 현재 위치가 없다')
        want_gun = float(msg.data)
        lo, hi = info.get('gun_lo'), info.get('gun_hi')
        if lo is not None and hi is not None and not (lo <= want_gun <= hi):
            return self._reject(
                f'건 {want_gun:+.2f}° 는 가동범위 {lo:+.1f}~{hi:+.1f}° 밖이다')
        # ⚠⚠ **`cur_pose()` 를 쓰면 안 된다.** 각도 이동은 **자세 사이에서 출발**할
        #   수 있는데 `cur_pose()` 는 자세 번호를 못 내면 None 이다. 2026-10-07 에
        #   그걸 요구했다가, 첫 이동으로 자세 사이에 간 뒤 **나머지가 전부 거부**돼
        #   16점 중 2점만 수집됐다. `_on_yaw_pose` 의 검사를 그대로 가져오면서
        #   그것이 "자세에서 자세로" 를 전제한다는 것을 놓쳤다.
        #   기준점만 있으면 **현재 건 각도**는 알 수 있고, 검사에 필요한 것은
        #   그것이다 — 지금 각도와 목표 각도를 **둘 다 감싸는 자세들**을 보면 된다.
        now_gun = self.gun_now()
        if now_gun is None:
            return self._reject('yaw 기준점이 없다 — 호밍하거나 /stage/yaw_declare')

        # 지금 각도와 목표 각도를 **둘 다 감싸는** 자세들. 그 전부에 대해
        # 전환 검사를 통과해야 한다 (박스가 볼록하므로 양 끝이 안전하면 사이도 안전).
        poses = info['poses']
        lo_g, hi_g = min(now_gun, want_gun), max(now_gun, want_gun)
        span = [k for k, v in poses.items()
                if lo_g - info['period'] / 2 <= v['gun'] <= hi_g + info['period'] / 2]
        if not span:                      # 아주 짧은 이동 — 가장 가까운 자세로
            span = [min(poses, key=lambda k: abs(poses[k]['gun'] - want_gun))]
        base = min(poses, key=lambda k: abs(poses[k]['gun'] - now_gun))
        if bool(self.get_parameter('fine_yaw_same_pose').value):
            tol = float(info.get('tol_gun') or 1.5)
            near_w = min(poses, key=lambda k: abs(poses[k]['gun'] - want_gun))
            if (near_w == base and abs(poses[base]['gun'] - now_gun) <= tol
                    and abs(poses[base]['gun'] - want_gun) <= tol):
                span = [base]             # 같은 자세 안 — 그 자세 작업영역만 (transit_window(a, a))
                self.get_logger().info(
                    f'건 {now_gun:+.2f}° → {want_gun:+.2f}° — {pose_label(base)} 안 미세 조정 '
                    f'(허용 ±{tol:.1f}°), 그 자세 작업영역만 검사')
        for p in span:
            bad = self._transit_block(base, p)
            if bad:
                return self._reject(
                    f'건 {now_gun:+.2f}° → {want_gun:+.2f}° 는 {pose_label(p)} '
                    f'부근을 지나는데 — {bad}')
        around = span
        cur = base
        # 회전 창도 **가장 좁은 쪽**으로 잡는다 (보수적)
        wins = [transit_window(self.env, self.pose_id, cur, p)[0]
                for p in around] if (self.env is not None and self.enforce) else []
        wins = [w for w in wins if w]
        if wins:
            self.yaw_win = {ax: (max(w[ax][0] for w in wins),
                                 min(w[ax][1] for w in wins))
                            for ax in wins[0]}
        else:
            self.yaw_win = None

        self._reload_yaw()
        self.yaw_want = None            # 자세 번호가 아니라 각도 목표다
        # ⚠ 위 자세 경로와 **같은 규약**이다 — `현재 − 목표`. 바꾸지 말 것.
        self.yaw_tgt = (self.deg['yaw']
                        + (now_gun - want_gun) * info['gear'])
        self._yaw_dir = math.copysign(1.0, self.yaw_tgt - self.deg['yaw'])
        self.yaw_moving = True
        self.t_start = self.t_arm = self.t_grant_lost = time.time()
        self._yaw_park_at = None        # 다시 쓰므로 지연 주차 취소
        self._yaw_sent = 0.0
        self.detail = f'건 {now_gun:+.2f}° → {want_gun:+.2f}° — 브레이크 해제 대기'
        self._brake('release', 'yaw')
        self._request_control('auto')
        self.get_logger().info(
            f"yaw 각도 이동 — 건 {now_gun:+.2f}° → {want_gun:+.2f}° "
            f"(모터축 {self.yaw_tgt - self.deg['yaw']:+.1f}°)")

    def _transit_block(self, cur, want):
        """회전 중 지나가는 자세들의 교집합 밖이면 사유, 안이면 None.

        회전은 **중간 자세를 지나간다.** 양 끝만 보면 12시처럼 사이에 있는
        최악값을 놓친다 (2026-10-03: X 상한 22mm 과했다).
        """
        if self.env is None or not self.enforce:
            return None
        win, passed = transit_window(self.env, self.pose_id, cur, want)
        if not win:
            return None
        names = ', '.join(passed)        # transit_window 가 라벨로 돌려준다
        for ax in ('x', 'y'):
            v = self.mm_of(ax)
            if v is None:
                return (f'{ax}: 현재 mm 를 몰라 회전 안전을 확인할 수 없다 '
                        f'(호밍 원점과 mm_per_deg 가 있어야 한다)')
            if not (win[ax][0] <= v <= win[ax][1]):
                return (f'{pose_label(cur)}→{pose_label(want)} 회전은 [{names}] 를 '
                        f'지난다 — 지금 {ax}={v:.1f}mm 가 그 교집합 '
                        f'{win[ax][0]:.1f}~{win[ax][1]:.1f}mm 밖이다. '
                        f'XY 를 먼저 그 안으로 옮기세요')
        return None

    def _yaw_tick(self):
        # ⚠⚠ [2026-10-07] **차단 뒤 정착을 확인하고 다시 맞춘다.**
        #   `0x80` 으로 여자를 끊는 순간 커플링·백래시 변형이 풀려 축이 되돌아간다
        #   (실측 1→2번 +2.2° · 2→3번 +4.35°). 폐루프가 0.00° 까지 수렴해도
        #   **멈추면 밀리니** 구조적으로 못 맞췄다. 그러면 자세 판별이 '미확인'
        #   으로 떨어지고 `stage_node` 가 **그 뒤 모든 동작을 거부**한다 —
        #   그날 결속 9점이 0점이 된 경로가 정확히 이것이다.
        #   사람이 `yaw_declare` 로 구제할 수 있지만 **미션 중에는 못 한다.**
        #   그래서 수렴·차단 **뒤에** 한 겹 더 둔다: 정착을 기다려 다시 재고,
        #   벗어나 있으면 재회전한다. 스프링백은 이동량의 일부라 매회 줄어든다.
        if self._yaw_settle is not None:
            return self._yaw_settle_tick()
        stop = self._safety_stop()
        if stop:
            return self._yaw_done(f'안전 — {stop}')
        if not self._granted():
            if self._wait_grant():
                return                        # 승인 대기 — 요청은 계속 보낸다
            return self._yaw_done(f'제어 권한 없음 (모드 {self.mode})')
        if time.time() - self.t_start > self.timeout:
            return self._yaw_done(f'타임아웃 {self.timeout:.0f}s')
        # 해제가 명령보다 **먼저 도착해야** 한다. DATA[3] 로 확인한다 —
        # 안 풀린 채로 명령하면 전류만 오른다 (0.4초로는 부족한 적이 있다)
        # ⚠⚠ [2026-11-06 실측] **확인이 오면 즉시 통과한다.** 예전에는 `yaw_brake`
        #   가 이미 True 여도 `arm_sec`(1.0초)를 **무조건** 기다렸다. 선형축의
        #   `_axis_armed` 는 이미 "확인이 오면 즉시, 안 오면 arm_sec 뒤" 로
        #   고쳐져 있는데 yaw 만 옛 방식으로 남아 있었다.
        #   자세변경 한 번에 yaw 이동이 두 번(회전 + 정착 재보정)이라 **최대 2초**가
        #   여기서 갔다. yaw CAN 실측: 전체 6.33초 중 **5.10초가 정지 상태**였고,
        #   실제 회전은 0.82초 + 재보정 0.56초뿐이다.
        if not (self.yaw_brake or time.time() - self.t_arm >= self.arm_sec):
            self._brake('release', 'yaw')
            return
        self._request_control('auto')
        # ⚠⚠ [2026-10-07] **건 각도로 폐루프 제어한다.** 예전에는 시작할 때 모터
        #   목표를 한 번 계산하고 그 목표에 닿으면 끝냈다(개루프). 그래서 결과가
        #   어긋나면 돌아올 길이 없었고, 자세를 못 맞춘 채 "도달" 로 넘어가
        #   **미션 9점이 0점**이 됐다 (yaw 가 자세 사이에 남자 그 뒤 모든 동작이
        #   거부됐다). 오차가 있으면 **실패로 넘기지 않고 수렴할 때까지 제어한다.**
        # ⚠⚠ [2026-10-07 정정] **움직이는 중에 목표를 다시 계산하지 않는다.**
        #   폐루프를 매 틱 돌렸더니 **오버슈트**가 났다 — 피드백이 10Hz 인데 속도가
        #   400dps(건 32°/s)라 **0.1초 지연이 건 3.2°** 다. 묵은 값으로 상대 목표를
        #   고쳐 쓰니 지나친다. 실측 3→2 전환에서 3.04° 넘어가 발산 감지가 걸렸다.
        #   목표는 `_on_yaw_pose` 가 시작할 때 한 번 정하고 **위치 제어에 맡긴다**
        #   (0xA4 가 스스로 감속해 들어간다). 보정은 **멈춘 뒤에만** 한다
        #   (`_yaw_settle_tick`) — 그게 원래 더해야 했던 전부다.
        # 정착 재보정 회차(`_yaw_pass > 0`)는 이동량이 작아 촘촘히·느리게 간다
        fine = self._yaw_pass > 0
        tol = self.yaw_fine_tol if fine else self.yaw_tol
        spd = self.yaw_fine_speed if fine else self.yaw_speed
        err = self.yaw_tgt - self.deg['yaw']
        if abs(err) <= tol:
            return self._yaw_park(f'도달 (남은 모터축 {err:+.2f}°'
                                  + (f', {self._yaw_pass}회차' if fine else '') + ')')
        if time.time() - self._yaw_sent > 0.4:
            self._yaw_sent = time.time()
            self.pos_pubs['yaw'].publish(
                Float64MultiArray(data=[self.yaw_tgt, spd]))
            g = self.gun_now()
            self.detail = (f"{pose_label(self.yaw_want)}로 회전 중"
                           + (f" (건 {g:+.2f}°, 남은 모터축 {err:+.1f}°)"
                              if g is not None else ''))

    def _yaw_park(self, reason):
        """멈추고 잠그고 차단한 뒤 **정착 확인 단계로 넘긴다** (끝내지 않는다)."""
        # ⚠⚠ [2026-11-06 실측] **여기서 잠그거나 0x80 을 보내지 않는다.**
        #   0x80 차단이 바로 그 "스프링백"(진행 방향으로 2~4°)을 만든다 — 아래
        #   정착 재보정은 **자기가 만든 오차를 자기가 고치는 중**이었다. 게다가
        #   0.3초 뒤에 재보정하려고 다시 풀고 여자하느라 2초가 더 갔다.
        #   실측(yaw CAN): 자세변경 전체 4.3~4.8초 중 움직임은 1.1~1.2초뿐.
        #   서보를 켠 채 두면 위치 루프가 잡는다 (유지 전류 실측 0.65A, 최대 1.26A).
        #   최종 주차는 `_yaw_done` 이 `yaw_park_sec` 만큼 **미뤄서** 한다.
        self.spd_pubs['yaw'].publish(Float32(data=0.0))
        self._yaw_settle = (time.time(), reason)
        self.detail = f'{pose_label(self.yaw_want)} 정착 대기'

    def _on_yaw_multi(self, msg):
        """yaw 멀티턴 수신. 처음 받을 때 **저장된 기준점 복원**을 한 번 시도한다."""
        self.yaw_multi = msg.data
        if not self._anchor_tried:
            self._try_restore_yaw_anchor()

    # ---- yaw 기준점 보존 --------------------------------------------------
    #
    # ⚠⚠ [2026-11-06] **노드만 재시작해도 기준점이 날아가 매번 호밍했다.**
    #   하루에 네 번 반복됐다 — 파라미터 하나 고치려 `stage_node` 를 바꾸면
    #   yaw 자세를 못 가려(1·4번은 단회전 별칭) 결속이 시작도 못 한다.
    #
    #   멀티턴은 **전원**이 끊길 때 날아가지, 노드 재시작으로 날아가지 않는다.
    #   그 둘을 구분하면 재시작은 복원할 수 있다. 0xB1(전원 재투입 감지) 대신
    #   **더 단순하고 보수적인 판정**을 쓴다 — 저장 시점의 멀티턴을 같이 적어
    #   두고, 기동 때 그 값이 **그대로면** 복원한다:
    #       노드만 재시작   모터는 계속 돌았고 yaw 는 안 움직였다 → 값 동일 → 복원
    #       전원 재투입     멀티턴이 리셋된다 → 값이 크게 다르다 → 복원 안 함
    #       yaw 가 움직였다 → 값이 다르다 → **복원 안 함** (의심스러우면 포기)
    #   틀리면 엉뚱하게 돌아 프레임을 치므로, 애매하면 버리는 쪽이다.
    ANCHOR_PATH = os.path.expanduser('~/.ros/rebar_yaw_anchor.json')

    def _save_yaw_anchor(self):
        if self.yaw_anchor is None or self.yaw_multi is None:
            return
        try:
            with open(self.ANCHOR_PATH, 'w') as f:
                json.dump({'anchor_multi': int(self.yaw_anchor[0]),
                           'anchor_gun': float(self.yaw_anchor[1]),
                           'multi_at_save': int(self.yaw_multi),
                           'src': self.yaw_anchor_src,
                           't': time.time()}, f)
        except OSError:
            pass          # 보존 실패가 동작을 막지는 않는다

    def _try_restore_yaw_anchor(self):
        """기동 뒤 멀티턴을 처음 받았을 때 한 번 시도한다."""
        if self._anchor_tried or self.yaw_anchor is not None or self.yaw_multi is None:
            return
        self._anchor_tried = True
        try:
            with open(self.ANCHOR_PATH) as f:
                d = json.load(f)
        except (OSError, ValueError):
            return
        cpg = float((self.pose_id or {}).get('cpg') or 0.0)
        if cpg <= 0:
            return
        tol = cpg * 0.5                      # 건 0.5° 어치. 그 이상 움직였으면 포기
        moved = abs(int(d.get('multi_at_save', 0)) - self.yaw_multi)
        if moved > tol:
            self.get_logger().warning(
                f"yaw 기준점 복원 안 함 — 저장 뒤 멀티턴이 {moved} "
                f"움직였다 (허용 {tol:.0f}). 전원이 끊겼거나 yaw 가 돌았다 → 호밍 필요")
            return
        self.yaw_anchor = (int(d['anchor_multi']), float(d['anchor_gun']))
        self.yaw_anchor_src = f"복원({d.get('src', '')})"
        self.get_logger().info(
            f"yaw 기준점 **복원** — 건 {self.yaw_anchor[1]:+.2f}° "
            f"(멀티턴 {self.yaw_anchor[0]}, 저장 뒤 이동 {moved} ≤ {tol:.0f})")

    def _yaw_settle_tick(self):
        """차단 뒤 정착을 기다려 재측정하고, 벗어나 있으면 재회전한다.

        ⚠ 횟수를 제한한다. 안 줄어들면 기구 문제이므로 사람이 봐야 한다 —
          무한 재시도는 그걸 덮고 전류만 올린다.
        """
        t0, reason = self._yaw_settle
        # **각도가 멈추면 기다리지 않는다.** `yaw_settle_sec` 은 상한일 뿐이다.
        g_now = self.gun_now()
        if g_now is not None:
            if (self._yaw_still_g is not None
                    and abs(g_now - self._yaw_still_g) <= self.yaw_still_deg):
                self._yaw_still += 1
            else:
                self._yaw_still = 0
            self._yaw_still_g = g_now
        if (self._yaw_still < self.yaw_still_n
                and time.time() - t0 < self.yaw_settle_sec):
            return
        self._yaw_still, self._yaw_still_g = 0, None
        self._yaw_settle = None
        info = self.pose_id or {}
        gun = self.gun_now()
        want_gun = ((info.get('poses') or {}).get(self.yaw_want) or {}).get('gun')
        if gun is None or want_gun is None:
            return self._yaw_done(reason)
        gerr = want_gun - gun
        if abs(gerr) <= self.yaw_gun_tol:
            return self._yaw_done(f'{reason} · 정착 후 건 {gerr:+.2f}°')
        # ⚠⚠ **회차마다 줄어드는지 본다.** 안 줄면 부호가 틀렸거나 기구 문제다 —
        #   yaw 는 끝 리미트가 없어서 계속 밀면 기구부에 박는다. 틱 단위로 보면
        #   움직이는 중 지연 때문에 헛걸린다 (그래서 여기로 옮겼다).
        if self._yaw_best is not None and abs(gerr) > self._yaw_best + 0.5:
            return self._yaw_done(
                f'{reason} ⚠ 재보정이 오차를 키운다 (건 {gerr:+.2f}°, 최선 '
                f'{self._yaw_best:.2f}°) — 부호·기준점·기구 확인')
        if self._yaw_best is None or abs(gerr) < self._yaw_best:
            self._yaw_best = abs(gerr)
        if self._yaw_pass >= self.yaw_max_pass:
            return self._yaw_done(
                f'{reason} ⚠ 정착 후 건 {gerr:+.2f}° — 재보정 '
                f'{self._yaw_pass}회로 못 잡았다 (기구·백래시 확인)')
        self._yaw_pass += 1
        self.get_logger().warning(
            f'yaw 정착 후 건 {gerr:+.2f}° 벗어났다 (스프링백) — '
            f'{self._yaw_pass}/{self.yaw_max_pass}회차 재보정')
        # ⚠ 부호 규약: `+모터 → −건` 이므로 −gerr 를 더한다
        aim = gerr
        corr_dir = math.copysign(1.0, -gerr)             # 이번 보정의 모터축 방향
        if self.yaw_backoff > 0 and self._yaw_dir and corr_dir != self._yaw_dir:
            aim = gerr + math.copysign(self.yaw_backoff, gerr)   # 지나쳐 두고 다음 회차에 원래 방향으로
            self.get_logger().info(
                f'yaw 재보정이 방향을 뒤집는다 — 건 {self.yaw_backoff:.2f}° 더 지나가게 조준')
        self.yaw_tgt = self.deg['yaw'] - aim * float(info['gear'])
        self.t_start = self.t_arm = self.t_grant_lost = time.time()
        self._yaw_park_at = None        # 다시 쓰므로 지연 주차 취소
        self._yaw_sent = 0.0
        self.detail = (f'{pose_label(self.yaw_want)} 재보정 '
                       f'{self._yaw_pass}/{self.yaw_max_pass}회차')
        self._brake('release', 'yaw')
        self._request_control('auto')

    def _yaw_done(self, reason):
        """멈추고 **잠그고 0x80 까지** 보낸다 — 0x78 만으로는 전류가 계속 흐른다."""
        self.spd_pubs['yaw'].publish(Float32(data=0.0))
        # ⚠⚠ [2026-11-06] **주차(잠금+0x80)를 미룬다.** 여기서 바로 끊으면
        #   자세를 "도달" 로 선언한 **직후에** 스프링백이 일어나 결속 내내 어긋난
        #   자세로 간다. `yaw_park_sec` 뒤에도 yaw 를 안 쓰면 그때 주차한다
        #   (`_lock_tick`). 새 yaw 이동이 시작되면 예약은 취소된다.
        #   0 으로 두면 옛 동작(즉시 주차)으로 되돌아간다.
        self.yaw_park_sec = float(self.get_parameter('yaw_park_sec').value)
        if self.yaw_park_sec <= 0:
            self._brake('lock', 'yaw')
            self._brake('shutdown', 'yaw')
            self._yaw_park_at = None
        else:
            self._yaw_park_at = time.time() + self.yaw_park_sec
        # 도달했으면 거기가 곧 기준점이다 — 누적 오차를 끊는다
        if self.yaw_tgt is not None and self.deg.get('yaw') is not None \
                and abs(self.yaw_tgt - self.deg['yaw']) <= self.yaw_tol:
            self._anchor(self.yaw_want, '자세 회전 성공',
                         gun=self._measured_gun(self.yaw_want))
        got, why = self.cur_pose()
        ok = got is not None and got == self.yaw_want
        self.detail = (f'yaw {pose_label(self.yaw_want)} — {reason}'
                       + ('' if ok else f' ⚠ 도착 자세 {why}'))
        # ⚠ `(logger.info if ok else logger.warning)(msg)` 로 쓰면 안 된다 —
        #   rclpy 는 **호출 지점별로** 로깅 상태를 캐시해서, 한 줄에서 심각도를
        #   바꿔 부르면 `ValueError: Logger severity cannot be changed between
        #   calls.` 로 죽는다. 2026-10-03 에 회전이 끝날 때마다 노드가 죽었다.
        if ok:
            self.get_logger().info(self.detail)
        else:
            self.get_logger().warning(self.detail)
        self.yaw_moving = False
        self.yaw_tgt = None
        self.yaw_win = None
        # ⚠ [2026-11-18] **회전이 끝날 때마다 저장한다.** 기준점을 잡은 순간에만 저장하면
        #   그 뒤 미세 조정·회전으로 멀티턴이 바뀌어 재시작 때 복원이 거부됐다 (이날 2회 재호밍).
        self._save_yaw_anchor()
        # ⚠ XY 가 아직 가고 있으면 권한을 반납하지 않는다 — 반납하면 중재기가
        #   manual 로 돌아가 남은 이동이 끊긴다
        if not self.target:
            self._request_control('release')
        self._publish_status()

    # ---- 환산 --------------------------------------------------------------
    def mm_of(self, name):
        """현재 위치를 원점 기준 mm 로."""
        c = self.ax[name]
        d, ref, k = self.deg[name], self.refs.get(name), c['mm_per_deg']
        if d is None or ref is None or not k:
            return None
        return (d - ref) * float(k)

    def deg_of(self, name, mm):
        c = self.ax[name]
        return self.refs[name] + float(mm) / float(c['mm_per_deg'])

    # ---- 명령 --------------------------------------------------------------
    def _reject(self, why):
        """거부하고 **카운터를 올린다.**

        ⚠ `detail` 은 다음 일이 생길 때까지 남는다(끈적하다). 상위가 그 문자열만
        보고 "내 명령이 거부됐다" 고 판단하면 **한참 전의 거부**에 걸린다 —
        2026-10-03 실장비에서 시퀀스가 시작 즉시 중단됐다. 그래서 상위는 이
        카운터가 **늘었는지**로 본다.
        """
        self.rejects += 1
        self.get_logger().error(f"이동 거부 — {why}")
        self.detail = f"거부: {why}"
        self._publish_status()

    def _unpack(self, msg):
        want = {}
        for name, v in zip(AXES, (msg.x, msg.y, msg.z)):
            if v is None or math.isnan(v):
                continue
            want[name] = float(v)
        return want

    def _on_goal_deg(self, msg):
        """목표를 **모터 각도(절대)** 로 받는다.

        mm 과 달리 원점 레퍼런스도 mm_per_deg 도 필요 없다 — 모터의 절대 각도이기
        때문이다. 캘리브레이션이 카메라→축 각도로 바로 맞춰진 경우에 쓴다.
        ⚠ 다만 "지금 어디까지 갈 수 있는가" 는 리미트 센서와 안전계층이 본다.
        """
        want = self._unpack(msg)
        if not want:
            return self._reject("목표가 비어 있다 (움직일 축은 NaN 이 아니어야 한다)")
        for name in want:
            c = self.ax[name]
            if not c['joint'] or not c['motor']:
                return self._reject(f"{name}: axes.yaml 에 축 정의가 없다")
            if self.deg[name] is None:
                return self._reject(f"{name}: 현재 위치를 못 받고 있다")
        # 각도 목표도 mm 로 환산되면 같이 검사한다. 원점·환산값이 없으면 못 한다 —
        # 캘리브레이션 도구용 경로라 그때는 통과시킨다 (사람이 보며 쓰는 경로다).
        mm = {n: (want[n] - self.refs[n]) * self.ax[n]['mm_per_deg']
              for n in ('x', 'y')
              if n in want and n in self.refs and self.ax[n]['mm_per_deg']}
        bad = self._envelope_check(mm) if mm else None
        if bad:
            return self._reject(bad)
        self._begin(want, 'deg')

    def _on_goal(self, msg):
        want = self._unpack(msg)
        if not want:
            self._reject("목표가 비어 있다 (움직일 축은 NaN 이 아니어야 한다)")
            return

        for name in want:
            c = self.ax[name]
            if not c['joint'] or not c['motor']:
                return self._reject(f"{name}: axes.yaml 에 축 정의가 없다")
            # 원점을 먼저 본다 — 둘 다 없을 때 "환산값이 없다" 고만 알리면
            # 정작 호밍을 안 했다는 사실이 가려진다 (진단이 어려워진다)
            if name not in self.refs:
                return self._reject(
                    f"{name}: 호밍 원점이 없다 — 먼저 호밍하세요 (/homing_cmd)")
            if not c['mm_per_deg']:
                return self._reject(
                    f"{name}: mm_per_deg 가 미측정이다 — 환산값 없이는 움직일 수 없다. "
                    f"각도로 주려면 /stage/goal_deg 를 쓰세요")
            if self.deg[name] is None:
                return self._reject(f"{name}: 현재 위치를 못 받고 있다")

        # 자세별 가동 범위. X·Y 만 재어 두었다 (Z 는 [미측정])
        bad = self._envelope_check({k: v for k, v in want.items() if k in ('x', 'y')})
        if bad:
            return self._reject(bad)

        # ⚠ **이동 중이면 합친다** (거부하지 않는다). 상위가 구간 완료를 매번
        #   기다리면 동작이 뚝뚝 끊긴다 — Z 가 철근에서 빠져나오자마자 다음 XY 를
        #   시작하거나, XY 가 거의 닿았을 때 Z 하강을 시작하는 식으로 겹치려면
        #   이동 중에 축을 더 붙일 수 있어야 한다 (2026-10-04 사용자 요청).
        #   yaw 회전 중에는 합치지 않는다 — 회전은 지나가는 자세들의 교집합을
        #   미리 검사했고, 도중에 XY 가 움직이면 그 검사가 무효가 된다.
        if self.moving and not self.yaw_moving and self.target_unit == 'mm':
            return self._merge(want)

        # ⚠⚠ **회전 중에도 XY 를 움직일 수 있다 — 단 회전 안전창 안에서만.**
        #   안전 검사는 "지나가는 자세 전부의 작업영역 **교집합**(축별 min/max
        #   박스) 안인가" 다. 박스는 **볼록**하므로 박스 안의 두 점을 잇는 직선은
        #   전부 박스 안이다 — 즉 창 안에서만 움직이면 모든 중간 자세에서 안전이
        #   유지된다. 전에는 "한 점이 창 안인가" 만 보고 XY 를 고정시켜서,
        #   회전이 끝나기를 기다렸다가 XY 를 옮겼다 (동작이 끊겼다).
        #   Z 는 받지 않는다 — 회전은 건이 원을 그리므로 올라가 있어야 한다.
        if self.yaw_moving:
            if 'z' in want:
                return self._reject('회전 중에는 Z 를 받지 않는다 (건이 원을 그린다)')
            # ⚠ [2026-10-07] **거부하지 않고 창 안으로 끼운다.** 전에는 거부했는데,
            #   거부를 상위(`tying_sequence`)가 중단으로 받아 **결속점 하나가 통째로
            #   죽었다** — 실제로 x=373.8mm 가 창 상한 373.2mm 를 **0.6mm** 넘겨
            #   4번 자세 점이 하강도 못 하고 실패했다. 0.6mm 로 점을 버리는 것은
            #   과한 처벌이다.
            #   클램프가 안전한 근거: 창은 지나가는 자세들의 교집합이고 **박스는
            #   볼록**하므로, 창 안의 어느 점이든 모든 중간 자세에서 안전하다.
            #   남은 거리는 회전이 끝난 뒤 `MOVE_XY` 가 간다 (시퀀스가 그렇게 짜여 있다).
            win = self.yaw_win
            if win:
                cut = []
                for ax in ('x', 'y'):
                    if ax not in want:
                        continue
                    lo, hi = win[ax]
                    v = min(max(want[ax], lo), hi)
                    if abs(v - want[ax]) > 1e-6:
                        cut.append(f'{ax} {want[ax]:.1f}→{v:.1f}mm')
                        want[ax] = v
                if cut:
                    self.get_logger().info(
                        f"회전 안전창으로 끼움: {', '.join(cut)} "
                        f"(나머지는 회전 후에 간다)")
            return self._merge(want)

        self._begin(want, 'mm')

    def _merge(self, want):
        """이동 중에 목표를 합친다. 가던 축은 계속 가고, 새 축만 해제를 기다린다.

        같은 축이 오면 목표를 **바꾼다** (되돌아가도 상위의 뜻이다). 타임아웃은
        새로 시작한다 — 붙인 축의 행정만큼 시간이 더 걸린다.
        """
        now = time.time()
        added = [k for k in want if k not in self.target]
        self.target.update(want)
        # 회전 중에 붙인 경우 `moving` 이 아직 False 다 — 켜지 않으면 도착 판정과
        # 정지 처리가 돌지 않는다
        self.moving = True
        self.target_unit = 'mm'
        self.t_start = now
        for name in added:
            self._lock_at.pop(name, None)
            self._arm_t[name] = now
            self._brake('release', name)
            # 붙인 축은 **충돌 판정 유예를 새로** 받는다 (기동 전류가 뜬다)
            #   ⚠ 기준선 확정 상태도 같이 비운다 — 안 비우면 같은 축이 다시 붙을 때
            #     `_base_ok` 만 True 로 남아 기준선을 **그 순간 전류로** 덮어쓴다.
            self.base_a.pop(name, None)
            self._base_ok.pop(name, None)
            self._settle_cnt.pop(name, None)
            self.hit_cnt[name] = 0
            self.rise_cnt[name] = 0
        self.detail = ('합침 ' + ', '.join(f'{k}={v:+.1f}mm'
                                          for k, v in sorted(want.items())))
        self.get_logger().info(
            "이동 중 목표 합침 — "
            + ", ".join(f"{k}={v:+.1f}mm" for k, v in sorted(want.items()))
            + (f" (새 축 {', '.join(added)})" if added else " (목표 변경)"))

    def _begin(self, want, unit):
        stop = self._safety_stop()
        if stop:
            return self._reject(stop)
        # 기동 때 한 번만 읽으면 런타임·런치 변경이 안 먹는다 (respawn 은 기동 당시
        # 인자를 다시 쓴다). 이동마다 다시 읽어 `ros2 param set` 으로 조정 가능하게.
        g = self.get_parameter
        self.speed = float(g('move_speed_dps').value)
        self.speed_mm_s = float(g('move_speed_mm_s').value)
        self.speed_ax = {ax: float(g(f'move_speed_mm_s_{ax}').value)
                         for ax in ('x', 'y', 'z')}
        self.max_dps = float(g('max_speed_dps').value)
        self.timeout = float(g('move_timeout_sec').value)
        # ⚠⚠ [2026-11-06] 브레이크 유예도 **이동마다 다시 읽는다.** 기동 때 한 번만
        #   읽으면 `ros2 param set` 이 안 먹어 조절할 때마다 재기동(=재호밍)이었다.
        self.hold_axes = _axis_list(g('brake_hold_axes').value)
        self.hold_sec = float(g('brake_hold_sec').value)
        self.hit_on = bool(g('collide_detect').value)
        self.hit_a = float(g('collide_current_a').value)
        self.hit_a_ax = {ax: float(g(f'collide_current_a_{ax}').value)
                         for ax in ('x', 'y', 'z')}
        self.rise_a = float(g('collide_rise_a').value)
        self.rise_ax = {ax: float(g(f'collide_rise_a_{ax}').value)
                        for ax in ('x', 'y', 'z')}

        self.target = want
        self.target_unit = unit
        self.t_start = time.time()
        self.t_arm = time.time()
        self.t_grant_lost = time.time()
        now = time.time()
        for name in want:
            self._lock_at.pop(name, None)      # 유예 중이면 취소 — 계속 쓴다
            self._arm_t[name] = now
        self.moving = True
        self.detail = '브레이크 해제 대기'
        for name in want:
            self._brake('release', name)
        self._request_control('auto')
        self.get_logger().info(
            "이동 시작 — " + ", ".join(f"{k}={v:+.1f}{unit}" for k, v in want.items()))

    def _safety_stop(self):
        s = self.safety
        if s is None:
            return None
        if s.estop:
            return '비상정지'
        if s.stop_switch:
            return 'STOP 스위치'
        if s.inputs_stale:
            return '안전 입력 두절'
        return None

    def _hit(self, name, err=None):
        """그 축이 **무언가에 닿았는가.** 전류가 문턱을 연속으로 넘으면 참.

        ⚠ 전류 표본은 `0xA4` 응답으로만 온다 — 명령을 보내는 동안만 갱신된다.
          표본이 아예 없으면 **판정하지 않는다** (없는 것을 0 으로 보면 보호가
          조용히 꺼진 것과 같다).
        ⚠ 기동 직후 `collide_grace_sec` 은 보지 않는다 — 가속 전류가 뜬다.
        """
        if not self.hit_on or self.retreating is not None:
            return False
        if name not in self.hit_axes:   # 감지를 켜지 않은 축 — 판정하지 않는다
            return False
        # 내려갈 때만 보는 축 — 올라가는 중이면 판정하지 않는다. 기준선도
        # 쌓지 않는다 (상승 전류가 섞이면 다음 하강 판정이 틀어진다).
        if name in self.down_only and err is not None and err > 0:
            self.rise_cnt[name] = 0
            self.hit_cnt[name] = 0
            return False
        # ⚠ 축별 유예다 — 이동 중에 붙인 축도 기동 전류 구간을 건너뛰어야 한다
        # ⚠⚠ [2026-11-06] **"명령 시점" 이 아니라 "움직이기 시작한 시점" 부터 센다.**
        #   예전에는 `arm_sec(1.0) + hit_grace(0.7) = 1.7초` 를 명령 시점부터
        #   무조건 기다렸다. 그런데 `arm_sec` 은 브레이크 해제의 **최악값**이고,
        #   `_axis_armed` 는 확인이 오면 **즉시** 통과시킨다. 실측하면:
        #       브레이크 해제 0.141s · 전류 피크 1.13A@0.148s · 0.8A 미만 0.275s
        #   즉 과도는 **0.28초**에 끝나는데 1.7초를 눈 감고 있었다 —
        #   30mm/s 로 **42mm 를 무방비로** 내려간다.
        #   이제 기준은 max(이동 요청, 브레이크 확인) 이고, 브레이크가 아직
        #   안 풀렸으면 예전처럼 최악값 `arm_sec` 을 쓴다.
        t_mv = self._arm_t.get(name, 0.0)
        if self.brake_rel.get(name):
            t_start = max(t_mv, self._brake_ok_t.get(name, 0.0))
        else:
            t_start = t_mv + self.arm_sec
        a = self.cur_a.get(name)
        if a is None:
            return False
        a = abs(a)
        # ⚠⚠ [2026-11-06 실측 사고] **기준선은 유예 중에 만든다.**
        #   예전에는 유예가 끝난 **첫 표본**으로 기준선을 잡았는데, 그 표본이
        #   0.00A 로 들어와 기준선이 0 이 됐다. 그러자 **정상 운전 전류 0.53A가
        #   "+0.53A 급등"** 으로 읽혀, 배근에 닿기도 전에 충돌로 멈췄다
        #   (사용자 관찰: "하강 도중에 부딪히기도 전에 멈추고 되돌아감").
        #   유예 동안 기준선을 쌓아 두면 그 시점에는 이미 실제 운전 전류다.
        if time.time() - t_start < self.hit_grace:
            base0 = self.base_a.get(name)
            # 0 근처 표본은 기준선으로 쓰지 않는다 (응답 전/무부하)
            if a > 0.02:
                self.base_a[name] = a if base0 is None else (base0 + a) * 0.5
                self._base_t[name] = time.time()
            self.rise_cnt[name] = 0
            self.hit_cnt[name] = 0
            return False
        # ⚠⚠ [2026-11-06 실측] **기준선은 '시간' 이 아니라 '전류가 평탄해질 때'
        #   확정한다.** 고정 유예(0.2초)는 아직 **가속 중**이라 기준선이 0.30~0.39A
        #   로 잡히는데 실제 하강 운전 전류는 1.16~1.42A 다. 차이가 임계(+0.45A)를
        #   그냥 넘어 **배근에 닿기도 전에 매번 충돌로 멈췄다**(실측: z=-25.0mm,
        #   -37.5mm 에서 오검출). 유예를 0.7초로 되돌리면 오검출은 줄지만 그만큼
        #   무방비로 내려간다 — 둘 다 피하려면 가속이 끝난 것을 **관측**해야 한다.
        #   전류가 `settle_a` 안에서 `settle_n` 번 연속 평탄하면 그때가 정상
        #   운전이다. 그 전까지는 판정하지 않고 기준선만 쌓는다.
        if not self._base_ok.get(name):
            base0 = self.base_a.get(name)
            if a > 0.02:
                if base0 is not None and abs(a - base0) <= self.settle_a:
                    self._settle_cnt[name] = self._settle_cnt.get(name, 0) + 1
                else:
                    self._settle_cnt[name] = 0
                self.base_a[name] = a if base0 is None else (base0 + a) * 0.5
                self._base_t[name] = time.time()
            waited = time.time() - t_start
            if (self._settle_cnt.get(name, 0) >= self.settle_n
                    or waited >= self.grace_max):
                self._base_ok[name] = True
                self.get_logger().info(
                    f"{name}: 충돌 기준선 확정 {self.base_a.get(name, 0.0):.2f}A "
                    f"({waited:.2f}초, 평탄 {self._settle_cnt.get(name, 0)}회)")
            else:
                self.rise_cnt[name] = 0
                self.hit_cnt[name] = 0
                return False
        rise = self._rise_limit(name)
        base = self.base_a.get(name)
        # 기준선은 **튀지 않는 동안만** 갱신한다 — 접촉을 따라가면 감지가 죽는다
        now = time.time()
        dt = now - self._base_t.get(name, now)
        self._base_t[name] = now
        if base is None:
            self.base_a[name] = a
        elif a < base + rise * 0.5:
            # ⚠⚠ [2026-11-06] **올라갈 때와 내려갈 때 시정수를 다르게 쓴다.**
            #   대칭이면 기준선이 **접촉을 끝까지 따라 올라가** 상승 경로가
            #   눈이 먼다. 실측: 2번 자세에서 절대 경로(4.39A)로 걸렸는데,
            #   상승 경로를 먼저 보므로 그 순간 `a - base < 0.45` 였다는 뜻이고
            #   → **기준선이 3.94A 이상**까지 올라가 있었다 (무접촉 0.40A).
            #   같은 충돌을 1번 자세에서는 상승 경로가 1.15A 에 잡았다 —
            #   접촉 속도에 따라 멈추는 힘이 **4배** 갈렸다.
            #   느린 접촉(0.3A/s)은 아예 검출되지 않는다 (시뮬 확인).
            #   내려가는 쪽은 빠르게 둬야 한다 — 부하가 줄었는데 기준선이
            #   높게 남으면 다음 접촉을 놓친다.
            tau = self.base_tau_up if a > base else self.base_tau
            k = min(1.0, dt / max(tau, 1e-3))
            self.base_a[name] = base + (a - base) * k
        # 1) 상승분 — 접촉은 급히 오른다
        if base is not None and a - base >= rise and self._rise_fast(name):
            # 전류는 올랐지만 위치가 제 속도로 가고 있다 — 접촉이 아니다
            if self.rise_cnt.get(name, 0) == 0:
                self.get_logger().info(
                    f"{name}: 전류 상승 {a - base:+.2f}A 무시 — 속도 정상 "
                    f"({self._v_ratio[name][1] * 100:.0f}%)", throttle_duration_sec=1.0)
            self.rise_cnt[name] = 0
        elif base is not None and a - base >= rise:
            self.rise_cnt[name] = self.rise_cnt.get(name, 0) + 1
            if self.rise_cnt[name] >= self.rise_n:
                self.hit_why = (f'상승 {a - base:+.2f}A '
                                f'(기준선 {base:.2f} → {a:.2f}A)')
                return True
        else:
            self.rise_cnt[name] = 0
        # 2) 절대 문턱 — 느린 접촉용 백스톱
        if a < self._hit_limit(name):
            self.hit_cnt[name] = 0
            return False
        self.hit_cnt[name] = self.hit_cnt.get(name, 0) + 1
        if self.hit_cnt[name] >= self.hit_n:
            # ⚠ 기준선을 같이 남긴다. 절대 경로로 걸렸다는 것은 그 순간
            #   `a - base < rise` 였다는 뜻이라, 기준선이 얼마나 끌려 올라갔는지가
            #   **원인 그 자체**다. 안 적으면 다음에도 못 가린다.
            self.hit_why = (f'절대 {a:.2f}A (문턱 {self._hit_limit(name):.1f}A, '
                            f'기준선 {self.base_a.get(name, float("nan")):.2f}A)')
            return True
        return False

    def _rise_fast(self, name):
        """collide_rise_need_slow: 직전 속도비가 문턱 이상이고 신선하면 참."""
        try:
            need = float(self.get_parameter('collide_rise_need_slow').value)
        except Exception:
            return False
        if need <= 0:
            return False
        vr = self._v_ratio.get(name)
        if vr is None or time.time() - vr[0] > 0.2:
            return False          # 속도를 모르면 예전처럼 전류로 판정한다
        return vr[1] >= need

    def _stalled_armed(self, name, err):
        """`_stalled` 를 **유예를 지난 뒤에만** 부른다 (가속 구간은 원래 느리다)."""
        t_mv = self._arm_t.get(name, 0.0)
        if self.brake_rel.get(name):
            t_start = max(t_mv, self._brake_ok_t.get(name, 0.0))
        else:
            t_start = t_mv + self.arm_sec
        if time.time() - t_start < self.hit_grace:
            self._stall_cnt[name] = 0
            self._hyb_cnt[name] = 0
            self._stall_last.pop(name, None)
            self._pos_chg.pop(name, None)
            self._stall_moved[name] = False
            self._v_ratio.pop(name, None)
            return False
        return self._stalled(name, err)

    def _stalled(self, name, err):
        """명령 속도 대비 **실제로 못 가고 있는가.** 전류보다 먼저 안다.

        전류는 접촉 힘이 **쌓여야** 문턱을 넘지만, 위치는 접촉하는 **순간**부터
        명령과 어긋난다. 그래서 하강 중 배근 충돌을 훨씬 빨리 잡는다
        (실측: 전류 경로 약 0.3초 → 여기 0.05~0.08초).

        ⚠ 목표 근처에서는 **정상적으로 감속**한다. 그걸 정체로 보면 매 이동이
          충돌로 끝난다. 감속 거리 `v²/(2a)` 에 여유를 곱한 안쪽은 건너뛴다.
        ⚠ 가속 구간도 느리다 — `_hit` 과 같은 유예(움직이기 시작한 시점부터)를
          쓴다. 호출부에서 유예를 통과한 뒤에만 부른다.
        ⚠ 표본이 비거나 시간 간격이 이상하면 **판정하지 않는다** (없는 것을
          0 으로 보면 보호가 조용히 꺼지는 것과 같다).
        """
        if not self.stall_on or self.retreating is not None:
            return False
        if name not in self.hit_axes:
            return False
        if name in self.down_only and err is not None and err > 0:
            self._stall_cnt[name] = 0
            self._hyb_cnt[name] = 0
            self._stall_last.pop(name, None)
            self._pos_chg.pop(name, None)
            self._stall_moved[name] = False
            return False
        cur = self.mm_of(name)
        if cur is None:
            return False
        now = time.time()
        # ⚠⚠ [2026-11-06 실측] **"값이 같다" 를 "안 움직인다" 로 읽으면 안 된다.**
        #   `tick` 은 20~50ms 마다 도는데 Z 위치 토픽은 **약 7Hz(140ms)** 로만
        #   갱신된다. 그 사이 `mm_of` 는 직전과 **완전히 같은 값**을 돌려주므로
        #   v_act 가 0 으로 계산되고, 하이브리드가 "속도 0%" 로 발동했다.
        #   실측: 배근 근처도 아닌 z=-20.6mm / -25.0mm / -37.5mm 에서 오검출.
        #   값이 마지막으로 **바뀐** 시각을 따로 들고, 아직 한 표본 주기도 안
        #   지났으면 판정하지 않는다. 그보다 오래 안 바뀌었다면 그건 진짜 정체다.
        chg = self._pos_chg.get(name)
        if chg is None or abs(cur - chg[1]) > 1e-9:
            self._pos_chg[name] = (now, cur)
        elif now - chg[0] < self.pos_stale:
            return False
        prev = self._stall_last.get(name)
        self._stall_last[name] = (now, cur)
        if prev is None:
            return False
        dt = now - prev[0]
        if dt <= 1e-3 or dt > 0.5:        # 표본이 너무 붙거나 끊겼다
            self._stall_cnt[name] = 0
            return False

        v_cmd = self._speed_for(name) * abs(self.ax[name]['mm_per_deg'] or 0.0)
        if v_cmd <= 1e-3:
            return False
        # 목표까지 남은 거리가 감속 구간 안이면 느린 것이 정상이다
        a = self._accel_mm_s2(name)
        if a > 0 and err is not None:
            if abs(err) <= self.stall_margin * v_cmd * v_cmd / (2.0 * a):
                self._stall_cnt[name] = 0
                return False
        v_act = abs(cur - prev[1]) / dt
        self._v_ratio[name] = (now, v_act / v_cmd)   # collide_rise_need_slow 용
        # ⚠⚠ [2026-11-06 실측 사고] **한 번이라도 제대로 움직인 뒤에만 판정한다.**
        #   `[move_xy]` 중 Z 를 미리 보내는 블렌드 구간에서 Z 가 **아직 출발하지
        #   않은 것**을 "0mm/s = 정체" 로 보고 헛걸렸다. 그 결과 z -0.6mm 에서
        #   충돌로 판정해 **+14.4mm 로 후퇴** — 행정 위쪽(원점)을 넘겼다.
        #   유예(시간)만으로는 못 막는다. 브레이크가 이미 풀려 있으면 유예가
        #   이동 요청 시각부터 세어져, 명령이 모터에 먹기 전에 창이 끝난다.
        #   "움직인 적이 있다" 를 본다 — 진짜 충돌은 **움직인 뒤**에 일어난다.
        if not self._stall_moved.get(name):
            if v_act >= 0.5 * v_cmd:
                self._stall_moved[name] = True
            self._stall_cnt[name] = 0
            return False
        if v_act < self.stall_ratio * v_cmd:
            self._stall_cnt[name] = self._stall_cnt.get(name, 0) + 1
            if self._stall_cnt[name] >= self.stall_n:
                self.hit_why = (f'정체 {v_act:.0f}/{v_cmd:.0f}mm/s '
                                f'({v_act / v_cmd * 100:.0f}%, {self.stall_n}표본)')
                return True
        else:
            self._stall_cnt[name] = 0

        # ── 하이브리드: 느려짐 **그리고** 전류 상승 ─────────────────────
        #   어느 한쪽만으로는 문턱을 못 넘는 "장비가 들리는" 경우를 잡는다.
        a = self.cur_a.get(name)
        base = self.base_a.get(name)
        if a is not None and base is not None:
            slow = v_act < self.hyb_ratio * v_cmd
            heavy = abs(a) - base >= self.hyb_rise
            if slow and heavy:
                self._hyb_cnt[name] = self._hyb_cnt.get(name, 0) + 1
                if self._hyb_cnt[name] >= self.hyb_n:
                    self.hit_why = (
                        f'하이브리드 속도 {v_act / v_cmd * 100:.0f}% '
                        f'+ 전류 {abs(a) - base:+.2f}A (기준선 {base:.2f})')
                    return True
            else:
                self._hyb_cnt[name] = 0
        return False

    def _accel_mm_s2(self, name):
        """그 축의 **출력축** 가속 [mm/s²]. 설정은 모터축이라 감속비로 나눈다."""
        try:
            v = float(self.get_parameter(f'accel_dpss_{name}').value)
        except Exception:
            return 0.0
        gear = float((self.ax.get(name) or {}).get('gear') or 0.0)
        mmpd = abs(float((self.ax.get(name) or {}).get('mm_per_deg') or 0.0))
        if v <= 0 or gear <= 0 or mmpd <= 0:
            return 0.0
        return v / gear * mmpd

    def _rise_limit(self, name):
        """그 축의 상승분 문턱(A). 축별 값이 0 이면 공통값을 쓴다."""
        return self.rise_ax.get(name) or self.rise_a

    def _hit_limit(self, name):
        """그 축의 충돌 문턱(A). 축별 값이 0 이면 공통값을 쓴다."""
        return self.hit_a_ax.get(name) or self.hit_a

    def _retreat(self, name, err):
        """충돌 — 이동을 **전부 취소하고** 그 축만 반대 방향으로 물러난다.

        err = 목표 − 현재 이므로 가던 방향은 sign(err) 다. 반대로 `backoff` 만큼
        간다. 작업영역 밖으로 나가지 않게 자른다 (Z 는 작업영역 표가 없다).
        """
        a = self.cur_a.get(name)
        cur = self.mm_of(name)
        self.rejects += 1
        for n2 in list(self.target):
            self.spd_pubs[n2].publish(Float32(data=0.0))
        self.target.clear()
        if cur is None:
            self._brake('lock', name)
            self.detail = f'충돌: {name} 전류 {a:.2f}A — 현재 위치를 몰라 후퇴 못 함'
            self.get_logger().error(self.detail)
            return self._stop(self.detail)
        back = cur - math.copysign(self.hit_back, err)
        # ⚠⚠ [2026-11-06 실측 사고] **후퇴가 호밍 원점을 넘지 않게 자른다.**
        #   z -0.6mm(거의 맨 위)에서 충돌 판정이 나자 15mm 후퇴가 **+14.4mm** 로
        #   행정 밖(원점 위)으로 나갔다. 작업영역 표(`envelope`)에는 Z 가 없어서
        #   아래 clamp 가 Z 를 못 막는다.
        #   mm 는 **호밍 원점 기준**이라 모든 축에서 원점이 0 이고 행정은 한쪽
        #   방향뿐이다 (X·Y 는 0..+, Z 는 0..−). 그러니 "지금 있는 쪽" 을 넘어
        #   0 을 통과하는 후퇴는 언제나 틀렸다.
        #   [2차 수정] "0 을 통과할 때만" 막으면 **이미 밖에 있을 때** 못 막는다 —
        #   실측에서 z=+0.4mm(원점 위)에서 시작해 +15.4mm 로 나갔다.
        #   `HOME_MM_DIR` 은 원점이 mm 의 어느 끝인지를 적은 표다
        #   ('+' = 원점이 최대단 → 행정은 0 이하. Z 가 그렇다).
        side = HOME_MM_DIR.get(name)
        if side == '+':
            back = min(back, 0.0)
        elif side == '-':
            back = max(back, 0.0)
        r, _why = envelope_for(self.env, self.cur_pose()[0])
        if r and name in r:
            lo, hi = r[name]
            back = min(max(back, lo), hi)
        # ⚠⚠ [2026-11-06 실측] **후퇴 전에 축을 먼저 세운다.**
        #   후퇴는 `_begin()` 을 거치는데 `_begin` 은 목표만 세우고 브레이크 해제
        #   확인(`_axis_armed`)을 기다린 뒤에야 명령을 내보낸다. 그동안 모터는
        #   **직전 목표(결속 깊이 -96mm)를 계속 수행한다** — 충돌을 감지해도
        #   정지가 모터까지 한 번도 가지 않는다.
        #   실측(2L 캡쳐 + Z 궤적): 하이브리드 감지 z=-37.5mm → 실제 정지
        #   z=-84.74mm = **47mm / 1.7초 더 들어갔다.** 같은 날 전류 규칙이 걸린
        #   회차는 -45.5 → -52.47mm 로 **7mm**(v²/2a 로 계산한 정상 감속)에서
        #   끝났다. 즉 사용자가 말한 "장비가 들린다" 의 주원인은 **감지 지연이
        #   아니라 정지 지연**이다. 감지를 빠르게 해도 정지가 47mm 면 무의미하다.
        #   속도 0 은 어떤 상황에서도 안전한 방향이라 조건 없이 먼저 보낸다.
        self.spd_pubs[name].publish(Float32(data=0.0))
        self.hit_cnt[name] = 0
        self.rise_cnt[name] = 0
        self.retreating = name
        self.get_logger().error(
            f"충돌 감지 — {name} {getattr(self, 'hit_why', f'{a:.2f}A')}. "
            f"즉시 정지 + {cur:.1f} → {back:.1f}mm 로 후퇴")
        self._begin({name: back}, 'mm')
        self.detail = f'충돌 후퇴 — {name} {back:.1f}mm (전류 {a:.2f}A)'

    def _apply_accel(self):
        """축별 가감속을 `/motor_accel` 로 보낸다 (모터 ID 는 axes.yaml 에서 온다)."""
        self._accel_timer.cancel()
        g = self.get_parameter
        for name in AXES + ('yaw',):
            try:
                v = float(g(f'accel_dpss_{name}').value)
            except Exception:
                continue
            mid = (self.ax.get(name) or {}).get('motor')
            if v <= 0 or not mid:
                continue
            self.accel_pub.publish(String(data=f'{mid} {int(v)}'))
            self.get_logger().info(f"{name} 가감속 {int(v)} dps/s 요청 ({mid})")

    def _on_brake(self, name, ok):
        """브레이크 상태 수신. **해제된 시각을 같이 남긴다.**

        충돌 유예를 "명령 시점" 이 아니라 "실제로 움직이기 시작한 시점" 부터
        세기 위해서다. 그 둘이 1.5초 넘게 벌어져 있었다 (아래 `_hit` 참고).
        """
        if ok and not self.brake_rel.get(name):
            self._brake_ok_t[name] = time.time()
        self.brake_rel[name] = ok

    def _axis_armed(self, name):
        """그 축의 브레이크 해제가 확인됐는가. **축별로 본다.**

        확인이 오면 즉시 참이다. 확인이 안 오면 `arm_sec` 뒤에 통과시킨다
        (옛 동작과 같은 최악값).

        ⚠ 전체를 한 번에 보면 **이동 중에 축을 더 붙일 수 없다** — 새 축이
          풀리기를 기다리는 동안 이미 가던 축의 명령이 끊겨 멈춰 버린다.
          그래서 축마다 따로 본다 (2026-10-04, 동작을 겹치게 만들면서).
        """
        if self.brake_rel.get(name):
            return True
        return time.time() - self._arm_t.get(name, 0.0) >= self.arm_sec

    def _lock_later(self, name):
        """도착한 축의 브레이크를 잠근다. `brake_hold_axes` 는 유예를 둔다.

        유예를 두는 이유: 다음 구간이 바로 오면 해제 대기가 아예 없어져 동작이
        이어진다. ⚠ Z 는 유예를 주면 그 사이 자중으로 내려간다.
        """
        if name in self.hold_axes and self.hold_sec > 0:
            self._lock_at[name] = time.time() + self.hold_sec
        else:
            self._lock_at.pop(name, None)
            self._brake('lock', name)

    def _lock_tick(self):
        """유예가 끝난 축을 잠근다. 움직이는 축은 건드리지 않는다."""
        now = time.time()
        for name, t in list(self._lock_at.items()):
            if name in self.target:
                self._lock_at.pop(name, None)      # 다시 쓰고 있다
                continue
            if now >= t:
                self._lock_at.pop(name, None)
                self._brake('lock', name)
        # yaw 지연 주차 — 회전 중이 아니고 예약 시각이 지났으면 잠그고 끊는다
        if (self._yaw_park_at is not None and not self.yaw_moving
                and now >= self._yaw_park_at):
            self._yaw_park_at = None
            self._brake('lock', 'yaw')
            self._brake('shutdown', 'yaw')
            self.get_logger().info('yaw 주차 (지연) — 잠금 + 0x80')

    def _speed_for(self, name):
        """그 축에 보낼 최대속도(모터축 dps).

        `move_speed_mm_s` 가 0 보다 크면 **선속도 기준**으로 환산한다 — 축마다
        mm/도가 달라서 같은 dps 로는 Z 가 X 의 1/3 속도가 된다. 환산값은
        `max_speed_dps` 로 자른다.
        """
        mm_s = self.speed_ax.get(name) or self.speed_mm_s
        if mm_s <= 0:
            return self.speed
        mmpd = (self.ax.get(name) or {}).get('mm_per_deg')
        if not mmpd:
            return self.speed            # 환산값이 없는 축(yaw)은 그대로
        return min(mm_s / mmpd, self.max_dps)

    def _blocked(self, name, direction):
        s = self.safety
        if s is None:
            return False
        return f"{name}{'+' if direction > 0 else '-'}" in s.blocked_axes

    def _brake(self, action, name):
        arg = f"{action} {name}" + (' force' if action == 'release'
                                    and self.ax[name]['gravity'] else '')
        self.brake_pub.publish(String(data=arg))

    def _request_control(self, what):
        self.mode_pub.publish(String(data=f"stage_node {what}"))

    def _granted(self):
        ok = self.mode is None or self.mode == 'auto'
        if ok:
            self.t_grant_lost = time.time()    # 쥐고 있는 동안 계속 갱신
        return ok

    def _wait_grant(self):
        """권한이 없을 때 **기다릴 것인가**. 기다릴 동안 요청을 계속 보낸다.

        중재기는 "아무도 안 잡고 있을 때만" 넘겨주고, 리모콘을 쓴 뒤에는 모드가
        `manual` 이다. 요청과 승인 사이에 왕복이 있으므로 그 틈을 기다려야 한다 —
        안 기다리면 명령이 **항상** 권한 없음으로 죽는다.
        """
        if self._granted():
            return False
        self._request_control('auto')
        # ⚠⚠ **잃은 지 얼마나 됐는가로 본다** (이동 시작 시점이 아니다).
        #   `drive_node` 와 같은 중재기 토큰을 쓰므로, 그쪽이 반납하면 잠깐
        #   manual 로 떨어진다 — 재요청으로 곧 되찾는데 시작 시점 기준이면
        #   이동이 그대로 죽는다 (2026-10-04 겹침에서 드러났다).
        return (time.time() - self.t_grant_lost) < self.grant_wait

    def _stop(self, reason):
        # ⚠⚠ [2026-11-06 실측] **충돌 후퇴 중이면 브레이크를 잠그지 않는다.**
        #   잠그면 바로 뒤따르는 후퇴가 0x77 을 다시 보내고 **확인까지 1.3~1.5초**를
        #   기다린다 (465행 주석: "0x77 이 먹기까지 1.50초"). 실측으로 충돌 뒤
        #   제자리에 **1.10~1.70초** 멈춰 있다가 되돌아갔고, 그 대부분이 이것이다.
        #   그동안 모터는 제자리 유지(0xA4) + 속도 0 으로 **여자 상태**라(0x80 을
        #   보내지 않는다) Z 자중 낙하도 받지 않는다 — 브레이크가 필요 없다.
        #   비상정지·STOP 스위치일 때는 그대로 잠근다 (안전한 방향이 우선).
        skip_lock = (self.retreating is not None and self._safety_stop() is None)
        self.retreating = None
        self.hit_cnt.clear()
        self.rise_cnt.clear()
        # 기준선은 이동마다 새로 잡는다 — 축마다·방향마다 정상 전류가 다르다
        self.base_a.clear()
        self._base_t.clear()
        self._base_ok.clear()
        self._settle_cnt.clear()
        if self.yaw_moving:
            return self._yaw_done(reason)
        # ⚠⚠ [2026-11-06 실측] **정지는 "지금 위치를 새 목표로 주는 것" 이다.**
        #   이동은 매 tick `pos_pubs`(0xA4)로 목표를 다시 보내는 방식이고, 아래에서
        #   `self.target` 을 비우면 tick 이 **아무 명령도 안 보낸다**. 그러면 모터는
        #   마지막 0xA4(결속 깊이 -96mm)를 끝까지 수행한다 — 속도 0(0xA2)으로는
        #   이미 걸린 0xA4 가 안 끊긴다 (이 파일 225행: "send_motor_stop 이
        #   0xA2 speed=0 이라 모터가 꺼지지 않는다", 실측).
        #   실측: 충돌을 z=-25.0mm 에서 감지했는데 **-68.6mm 까지 내려가서
        #   배근이 세웠다**(43.6mm). 같은 회차에 z=-63.3mm 에서 감지한 건
        #   5.3mm 만에 섰는데, 그건 정지가 들어서가 아니라 **배근이 5.3mm 앞에
        #   있었기 때문**이다. 두 번 다 최저점이 -68.6mm 로 같은 것이 증거다.
        #   그래서 목표를 비우기 전에 **현재 위치를 목표로 한 번 쏜다.** 모터가
        #   감속·정지하고 그 자리를 유지한다.
        for name in list(self.target):
            d = self.deg.get(name)
            if d is not None:
                try:
                    self.pos_pubs[name].publish(
                        Float64MultiArray(data=[float(d), self._speed_for(name)]))
                except Exception as e:
                    self.get_logger().warning(f"{name}: 제자리 정지 명령 실패 — {e}")
            self.spd_pubs[name].publish(Float32(data=0.0))
        for name in list(self.target):
            if skip_lock:
                self.get_logger().info(
                    f"{name}: 충돌 후퇴 중 — 브레이크 잠금 생략 (재해제 대기 1.3초 절약)")
                continue
            self._lock_later(name)
        if self.moving:
            self.get_logger().info(f"이동 종료 — {reason}")
        self.moving = False
        self.target = {}
        self.detail = reason
        self._request_control('release')
        self._publish_status()

    # ---- 진행 --------------------------------------------------------------
    def tick(self):
        if self.yaw_moving:
            self._yaw_tick()
            # ⚠⚠ **여기서 반환하면 회전 중 XY 가 멈춰 있다.** 합쳐 둔 mm 목표가
            #   있으면 아래 루프까지 내려가 명령을 계속 보낸다 — 그게 "회전하면서
            #   XY 도 움직인다" 의 실제 구현이다. 2026-10-04 에 합치기만 넣고 이
            #   반환을 그대로 둬서, 명령은 접수됐는데 축이 안 움직였다
            #   (시뮬레이터는 회전·이동을 한 루프에서 처리해 못 잡았다).
            if not self.yaw_moving or not self.target:
                return
        elif not self.moving:
            return
        stop = self._safety_stop()
        if stop:
            return self._stop(f"안전 — {stop}")
        if not self._granted():
            if self._wait_grant():
                return                        # 승인 대기 — 요청은 계속 보낸다
            return self._stop(f"제어 권한 없음 (모드 {self.mode})")
        if time.time() - self.t_start > self.timeout:
            return self._stop(f"타임아웃 {self.timeout:.0f}s")

        self._request_control('auto')          # 하트비트

        done = []
        for name, goal in self.target.items():
            if self.target_unit == 'deg':
                cur, goal_deg = self.deg[name], goal
                tol = self.tol_mm / (self.ax[name]['mm_per_deg'] or 0.05)
            else:
                cur, goal_deg = self.mm_of(name), self.deg_of(name, goal)
                tol = self.tol_mm
            if cur is None:
                continue
            # 브레이크 해제가 명령보다 먼저 도착해야 한다 (homing_node 와 같은
            # 이유). **축별로** 본다 — 다른 축은 그동안 계속 간다.
            if not self._axis_armed(name):
                self._brake('release', name)
                continue
            err = goal - cur
            if abs(err) <= tol:
                done.append(name)
                continue
            if self._blocked(name, err):
                self.get_logger().warning(f"{name}: 안전 차단으로 그 방향 이동 불가")
                done.append(name)
                continue
            # ⚠ 전류와 **정체** 둘 중 먼저 걸리는 쪽으로 멈춘다. 성격이 달라
            #   서로를 받쳐 준다 — 전류는 느린 접촉에 둔감하고, 정체는 힘이
            #   약해도 "못 간다"를 즉시 본다.
            if self._hit(name, err) or self._stalled_armed(name, err):
                return self._retreat(name, err)
            self.pos_pubs[name].publish(
                Float64MultiArray(data=[goal_deg, self._speed_for(name)]))

        for name in done:
            self.spd_pubs[name].publish(Float32(data=0.0))
            self._lock_later(name)
            self.target.pop(name, None)
        if not self.target:
            # ⚠⚠ [2026-11-18] **회전 중에 합친 XY 만 끝났으면 회전은 계속한다.**
            #   전에는 여기서 `_stop` → (yaw_moving 이므로) `_yaw_done` 으로 가서
            #   **yaw 를 자세 사이에서 '도달' 로 끝냈다.** 장비 실측: 1번→4번 회전이
            #   건 -2.04° 와 +4.91° 에서 두 번 끊겨 상위가 회전을 세 번 다시 보냈고
            #   (+1.5초, 눈으로 '뚝뚝'), 고정 자세 회차도 같은 이유로 첫 회전이 바로
            #   끝났다. 로컬 시뮬(scripts/robot/stage_sim)로 재현·확인.
            if self.yaw_moving:
                self.moving = False
                self.target_unit = 'mm'
                self.get_logger().info('회전 중 합친 XY 도착 — 회전은 계속')
                return
            self._stop('목표 도달')

    def _publish_status(self):
        cur = {n: (round(v, 2) if v is not None else None)
               for n, v in ((k, self.mm_of(k)) for k in AXES)}
        pose, pose_detail = self.cur_pose()
        # 지금 위치에서 결속한다면 어느 자세여야 하는가. 상위가 이걸 보고 yaw 를 돌린다
        want, want_why = (select_pose(self.sel, cur['x'], cur['y'], pose)
                          if self.sel else (None, '선택 규칙 없음'))
        # ⚠ 강제(`envelope_violation`)와 **같은 함수**로 구한다. 따로 계산했다가
        # 12시에서 표시만 빈 값이 나왔다 (2026-10-03)
        r, lim_why = envelope_for(self.env, pose)
        # inf 는 JSON 으로 못 내보낸다(표준이 아니다) → 제약 없음은 null 로
        lim = ({k: [None if v[0] == float('-inf') else round(v[0], 1),
                    None if v[1] == float('inf') else round(v[1], 1)]
                for k, v in r.items()} if r else None)
        self.status_pub.publish(String(data=json.dumps({
            'moving': self.moving or self.yaw_moving,
            'yaw_moving': self.yaw_moving,
            'yaw_pose_target': self.yaw_want if self.yaw_moving else None,
            'current_mm': cur,
            'target': {k: round(v, 2) for k, v in self.target.items()},
            'target_unit': self.target_unit,
            'current_deg': {k: (round(v, 2) if v is not None else None)
                            for k, v in self.deg.items()},
            'homed': sorted(self.refs),
            'pose': pose,                 # 지금 yaw 자세 (None = 모름/자세 사이)
            'pose_detail': pose_detail,
            'gun_deg': (round(self.gun_now(), 2)
                        if self.gun_now() is not None else None),
            'yaw_anchor': self.yaw_anchor_src or None,
            'pose_want': want,            # 지금 위치에서 결속할 자세
            'pose_want_why': want_why,
            # ⚠ [2026-10-07] 회전 안전창을 **발행한다.** 전에는 상위가 같은 창을
            #   `transit_window()` 로 **따로 계산**했는데, 회전이 시작된 뒤에
            #   현재 자세를 읽어서 다른 값이 나왔다(못 읽으면 목표자세 단독 창으로
            #   폴백 — 교집합보다 넓다). 그 넓은 창에 맞춘 목표를 여기서 거부해
            #   결속점이 죽었다. **강제하는 쪽이 값을 내보내고 상위가 그것을 쓴다.**
            'yaw_win': ({k: [round(v[0], 1), round(v[1], 1)]
                         for k, v in self.yaw_win.items()}
                        if (self.yaw_moving and self.yaw_win) else None),
            'limit_mm': lim,              # 지금 자세에서 갈 수 있는 X·Y 범위
            'limit_why': lim_why,         # 그 범위가 어디서 왔는가
            'enforce_envelope': self.enforce,
            'rejects': self.rejects,      # 늘었으면 **방금** 거부된 것이다
            'detail': self.detail,
        }, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = StageNode()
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
