#!/usr/bin/env python3
"""L5 — 검출된 교차점 전부를 순회하며 결속한다.

    /rebar/crossings (카메라 mm)  →  캘리브레이션 모델  →  자세별 스테이지 mm
      →  도달 가능한 것만 고르고 순서를 정해  →  한 점씩 tying_sequence 에

`tying_sequence` 는 **한 점**을 끝까지 수행한다. 이 노드는 그 위에서 **어느 점을
어느 자세로 어떤 순서로** 할지를 정한다. 축도 CAN 도 직접 건드리지 않는다.

## 왜 자세를 이 노드가 정하는가

캘리브레이션 모델은 자세별로 b 가 다르다 — 같은 교차점이 1번 자세에서 X 278mm
인데 3번 자세에서는 398mm 다 (오프셋 최대 122mm). 그러니 **모델을 가진 쪽만**
어느 자세의 좌표인지 안다. 사분면 규칙(`pose_select`)은 "스테이지 좌표가 주어졌을
때" 의 규칙이라 이 단계에서는 쓸 수 없다 — 좌표가 자세에 따라 달라지기 때문이다.
대신 **자세마다 좌표를 다 계산해 보고 도달 가능한 것 중에서 고른다.**

## 순서는 자세 변경을 최소화한다

자세 변경은 Z 올림 + XY 후퇴 + yaw 회전으로 20초가 넘고, 같은 자세 안의 XY
이동은 몇 초다. 그래서 **지금 자세로 갈 수 있는 점이 남아 있으면 계속 그 자세로**
하고, 하나도 못 가게 되면 그때 자세를 바꾼다 (사용자 지정 규칙, 2026-10-04).
자세 안에서는 가까운 점부터 간다 (최근접, 최적해가 아니라 단순함을 택했다).

⚠ 사분면 규칙(`axes.yaml` 의 `pose_select`)은 **쓰지 않는다.** 그것은 점마다
독립으로 자세를 정하므로 1→4→1 같은 왕복 회전이 생긴다.

## 한 점이 실패하면

**그 점만 건너뛰고 다음으로 간다.** 거부 사유를 남긴다. 단 안전 정지나
`/stage/status` 단절처럼 전체가 못 돌아가는 사유면 계획 전체를 멈춘다 —
하나씩 실패하며 끝까지 돌면 사유가 묻힌다.

## 토픽

  구독  /rebar/crossings  RebarGrid     검출 결과 (카메라 좌표 mm)
        /tying/status     String(JSON)  한 점 시퀀스의 단계
        /safety/state     SafetyState   비상정지·STOP
        /plan/start       std_msgs/Empty  검출 → 계획 → 실행
        /plan/abort       std_msgs/Empty  즉시 중단
  발행  /rebar/detect     std_msgs/Empty  검출 트리거
        /tying/goal_pose  std_msgs/Int32  다음 점의 자세
        /tying/goal       Point           다음 점 (스테이지 mm, z=결속깊이)
        /tying/abort      std_msgs/Empty  중단 전파
        /plan/status      String(JSON)    계획·진행·사유

## 흐름

    ready → detect → (plan) → run(점마다) → park → done

**시작과 끝이 모두 검출 자세다** (`park_pose` = 1번, X 뺀 상태, Z 올림). 주행과
이어지기 위한 것이다 — 다음 웨이포인트에 도착하면 곧바로 검출·결속으로 들어갈 수
있게 끝 상태를 늘 같게 만든다 (사용자 지정, 2026-10-04).

⚠ 검출은 **X 를 뺀 상태**에서 해야 한다. X 가 380mm 를 넘으면 건이 카메라를
가린다 (2026-10-04 실측: X 395mm 에서 검출 2개, 389mm 에서 0개). 문서에만 적어
두었더니 X 273mm·Z -77mm 에서 검출해 6점이 3점으로 줄었다 — 이제 코드가 지킨다.

⚠ 검출 자세로 가는 것도 **`tying_sequence` 를 쓴다.** 축에 직접 명령하지 않는다 —
회전 안전창 검사(지나가는 자세들의 교집합)가 거기에 들어 있다.
"""

import collections
import json
import math
import os
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Float32, Int32, String
from rebar_base_interfaces.msg import SafetyState
from rebar_base_interfaces.msg import RebarGrid

from .axis_config import envelope_violation, load_envelope, load_pose_id, pose_label

NAN = float('nan')

MODEL = os.path.expanduser(
    '~/ros2_ws/src/rebar_control/data/calibration/stage_camera.yaml')


class Plan:
    """계획된 한 점. 자세와 스테이지 좌표가 짝지어져 있어야 의미가 있다."""

    __slots__ = ('idx', 'pose', 'xyz', 'cam', 'why', 'state', 'gun')

    def __init__(self, idx, pose, xyz, cam, why):
        self.idx, self.pose, self.xyz, self.cam, self.why = idx, pose, xyz, cam, why
        self.state = '대기'
        self.gun = None              # diag_mode: 이 점의 건각 (None = 자세 각도 그대로)

    def as_dict(self):
        return {'idx': self.idx, 'pose': self.pose,
                'stage_mm': [round(v, 1) for v in self.xyz],
                'cam_mm': [round(float(v), 1) for v in self.cam],
                'why': self.why, 'state': self.state,
                'gun': None if self.gun is None else round(self.gun, 3)}


class TyingPlanner(Node):
    def __init__(self):
        super().__init__('tying_planner')

        self.declare_parameter('model_yaml', MODEL)
        self.declare_parameter('detect_wait_sec', 15.0)
        self.declare_parameter('point_timeout_sec', 180.0)
        # 검출을 받고 바로 계획하지 않는다 — 검출은 여러 프레임을 합치므로
        # 발행까지 시간이 걸린다. 이 시간 안에 안 오면 실패로 본다.
        self.declare_parameter('min_confidence', 0.5)
        # ⚠⚠ [2026-10-15] **모델이 다룰 수 있는 깊이 범위.** 밖이면 계획에서 뺀다.
        #   왜: 모델은 깊이를 **안 쓴다** (`USE_DEPTH=False` — A 의 셋째 열이 전부 0).
        #   교차점이 한 평면에 있다고 보고 cx·cy 만으로 환산하므로, 그 평면에서
        #   벗어난 검출은 **엉뚱한 스테이지 좌표로 환산된다.**
        #   실측 2026-10-15: 깊이 744mm 검출([6], 자세2)이 (0.5, 76.9)mm 로 환산돼
        #   **교차점이 하나도 없는 자리로 장비가 갔다.** 짝의 깊이 범위는
        #   자세1 363~548 · 자세2 425~585 · 자세3 451~639 · 자세4 374~541mm 라
        #   744mm 는 어느 자세로도 외삽이다.
        #   ⚠ 신뢰도 임계가 이것들을 **우연히** 걸러 주고 있었다 (먼 점일수록
        #     신뢰도가 낮아서). 우연에 기대면 안 되고, 깊이로 직접 걸러야 한다.
        #     이 필터가 있으면 `min_confidence` 를 낮춰 점 수를 늘려도 안전하다.
        self.declare_parameter('depth_min_mm', 330.0)
        self.declare_parameter('depth_max_mm', 660.0)
        # 교차점이 같은 자리에 두 번 잡히면 두 번 결속하게 된다. 스테이지
        # 좌표로 이만큼 안쪽이면 같은 점으로 본다.
        self.declare_parameter('dedup_mm', 25.0)
        # ⚠⚠ [2026-12-07 시연 테스트] **주행 전 자리에서 결속한 점을 다시 결속했다.**
        #   ㅁ경로 400 → 600(전진 200 = 배근 한 칸)에서 400 자리 결속점(카메라
        #   (-70,-116,517))이 600 자리에서 (-70,-288,613)으로 다시 잡혀 또 결속했다.
        #   `dedup_mm` 은 **한 프레임 안**만 본다. 그래서 결속 성공점을 카메라 좌표로
        #   기억하고, 미션 주행 단계가 끝날 때마다 그만큼 옮겨 둔 뒤 다음 자리
        #   계획에서 반경 안의 점을 뺀다. 실패한 점은 기억하지 않는다 (다음 자리 재시도).
        #   횡이동은 실제 이동량이 명령과 달라(12/07 +8회전) 기억을 **비운다.**
        #   새 미션·새 바퀴(완료 단계가 하나도 없을 때)에도 비운다.
        self.declare_parameter('carry_tied', False)
        self.declare_parameter('carry_radius_mm', 50.0)
        # 전진 +1mm 당 고정점이 카메라 좌표에서 움직이는 방향 (12/07 실측 +200mm →
        #   (+0.8, -172.4, +96.1), 197mm). 부호까지 실측값이다.
        self.declare_parameter('carry_drive_cam', [0.004, -0.874, 0.487])
        # [2026-12-18 ㄹ 경로] 횡이동 뒤에도 기억을 옮겨서 유지한다 (기본 꺼짐 = 전처럼 비움).
        #   ㄹ 은 줄이 겹쳐서, 비우면 횡이동 직후 자리가 옆 줄 결속점을 다시 묶는다
        #   (9자리 29회 결속 중 7회가 중복으로 보였다). 횡이동량은 사용자가 1회전 = 50mm 로 실측.
        #   방향: 카메라 x+ = 로봇 왼쪽(ui_bridge._crossings 주석, 12/03 확인)이므로 왼쪽(+)으로
        #   1mm 가면 고정점은 카메라 x 로 -1mm. ⚠ 이 벡터는 **실측이 아니다** — 배근 간격(약 200)
        #   과 이동량(200)이 같아 기록으로는 부호·크기를 못 가렸다. 틀리면 안 묶은 점을 건너뛴다.
        self.declare_parameter('carry_lateral', False)
        self.declare_parameter('carry_lateral_cam', [-1.0, 0.0, 0.0])
        self.declare_parameter('carry_lateral_mm_per_turn', 50.0)
        # 계획만 세우고 멈춘다. **실장비에서 먼저 이것으로 본다** — 모델이
        # 어디로 보내려 하는지, 몇 점이 도달 가능한지, 순서가 맞는지를
        # 움직이기 전에 확인해야 한다. 시연에서도 계획을 보여준 뒤
        # `/plan/execute` 로 이어 실행하는 흐름에 쓴다.
        self.declare_parameter('plan_only', False)
        self.plan_only = bool(self.get_parameter('plan_only').value)
        # ⚠ [2026-12-03] 태블릿 UI 의 **검출 확인** 용. 기본 꺼짐.
        #   `/plan/exclude` (String JSON {"idx":[3,5]}) `planned` 에서 그 점만 뺀다
        #   `/plan/skip`    (Empty)  `planned` 에서 이 자리 결속을 통째로 건너뛰고
        #                            검출 자세로 복귀 → `done` (미션은 다음 단계로)
        #   확인 모드 켜고 끄기는 따로 만들지 않는다 — `plan_only` 를 `_start` 마다
        #   다시 읽으므로 파라미터를 바꾸면 다음 `tie` 부터 먹는다.
        self.declare_parameter('ui_ext', False)
        # Z 를 목표에 싣지 않는다 — 시퀀스가 Z 단계를 건너뛰고 XY·자세만 한다.
        # **처음 돌릴 때 이것으로 본다.** 모델 Y 에 +8.3mm 상수 치우침이 남아
        # 있어서(2026-10-04 종단시험 3회), Z 를 내리면 건 끝이 교차점이 아니라
        # 철근 위를 누를 수 있다. 위치가 멀쩡한 것을 먼저 확인해야 한다.
        self.declare_parameter('send_z', True)
        self.send_z = bool(self.get_parameter('send_z').value)
        # ⚠⚠ **검출 자세를 코드가 지킨다.** 건이 내려가 있거나 X 가 앞으로
        #   나와 있으면 건이 카메라를 가려 먼 교차점이 안 잡힌다. 2026-10-04 에
        #   X 273mm·Z -77mm 에서 검출해 8점 중 3점만 계획됐다 — 문서에만 적어
        #   두었더니 그대로 당했다. 그래서 검출 전에 반드시 검출 자세로 간다.
        #   Z 올림은 `tying_sequence` 의 `z_safe_mm` 이 맡는다 — 회전·이동 전에
        #   Z 를 올리는 것이 거기 들어 있다.
        self.declare_parameter('detect_x_mm', 0.0)
        # 검출 자세의 Y. **네 자세 모두에서 닿는 값**이어야 한다 — 교집합이
        # 64.2~275.1mm 라 175 는 중앙 쯤이다. 호밍이 Y 174.4 로 끝나는 것과도 맞다.
        self.declare_parameter('detect_y_mm', 175.0)
        # 검출·종료 자세. **주행과 이어지려면 끝 상태가 늘 같아야 한다** —
        # 다음 웨이포인트에 도착하면 곧바로 검출·결속으로 들어갈 수 있게
        # 1번 자세·X 뺀 상태로 끝낸다 (사용자 지정, 2026-10-04).
        self.declare_parameter('park_pose', 1)
        # ── 배근 대각 결속 (2026-11-18) ─────────────────────────────────────────
        #   켜면 계획한 각 점의 건각을 **집게가 배근 대각**이 되도록 자세 각도에서 조금 옮기고
        #   (`/rebar/grid_info` 의 배근 방향, crossing_detector `local_refine`), 그 건각에서 같은 공구 끝을
        #   묶는 스테이지 좌표를 기구학(`tool_kinematics`)으로 다시 낸다. 자세는 그대로라 작업영역·회전
        #   안전창도 그대로다. 보정이 `diag_max_dev_deg` 를 넘거나 범위 밖이면 그 점은 자세 각도 그대로.
        self.declare_parameter('diag_mode', True)  # [2026-11-18 RB441T 기본값] 장비 예행연습 검증
        self.declare_parameter('diag_max_dev_deg', 1.4)
        self.declare_parameter('grid_info_max_age_sec', 20.0)
        # ---- 평면 roll → Y 보정 (2026-12-02). 상세는 `_roll_fix_y` 주석 ----
        #   ⚠ stage_camera.yaml 의 b 와 한 쌍이다. 끄면 b 도 되돌릴 것.
        # [2026-12-02 5차] **True → False.** 후보정 v2 를 켜면서 껐다.
        #   자리별 Y 편향의 주범은 평면 기울기가 아니라 트러스 가닥 선택이었고,
        #   v2 가 그것을 없앤다. 롤 항을 남기면 leave-one-SCENE-out Y 가
        #   3.88 → 6.58mm 로 **나빠진다**. v2 를 끄면 다시 켤 것 (b 와 한 쌍).
        self.declare_parameter('roll_fix_on', False)
        # [2026-12-02 4차] **-10.73 → -8.60, 기준 1.578 → 1.139.**
        #   앞 값은 A 모드 롤(프레임 레일 기준, 1회 측정, 시드 잡음 sigma
        #   0.19~0.27도)로 맞춘 것이고, 장면 하나가 0.45도 어긋난 이상치였다.
        #   D 모드(다각형 ROI + 인라이어 SVD + 띠 자동, sigma 0.013도) 롤로
        #   다시 맞추니 -8.60 이 나왔고 **기하 예측 -8.7 mm/도** 와 일치한다.
        #   ⚠⚠ crossing_detector 의 refine_roi_poly/refine_roi_gun/
        #     refine_plane_svd/refine_band_auto 가 켜져 있어야 맞는 값이다.
        #     끄면 stage_camera.yaml 의 b 와 함께 3차 값으로 되돌릴 것.
        self.declare_parameter('roll_coef_mm_per_deg', -8.60)
        self.declare_parameter('roll_ref_deg', 1.139)
        self.declare_parameter('roll_fix_max_mm', 25.0)
        # ⚠⚠ **평면 roll 은 한 프레임으로 믿으면 안 된다.** 2026-12-02 실측:
        #   장비·갠트리를 고정한 채 검출을 6번 걸었더니 roll 이 0.576~1.125°
        #   (σ 0.188°) 로 흔들렸다 — Y 보정으로 **2.0mm 요동**이다. 보정하려는
        #   효과(자리당 5~11mm)의 1/3 이라 그대로 두면 보정이 잡음을 들여온다.
        #   같은 자리에서 N 번 검출해 **중앙값**을 쓴다 (σ ≈ 1.253·0.188/√N).
        #   N=5 면 0.105° = 1.1mm. 검출 한 번이 ~2.5초라 계획마다 ~10초 든다.
        self.declare_parameter('roll_samples', 5)
        # 선이 적게 잡힌 프레임은 평면 적합을 믿을 수 없다. 실측 정상 범위는
        #   67~170 개였고, 20 개짜리 장면도 겪었다.
        self.declare_parameter('roll_min_lines', 40)
        self.declare_parameter('tool', '')               # '' = tool_kinematics.yaml 의 active
        self.detect_x = float(self.get_parameter('detect_x_mm').value)
        self.detect_y = float(self.get_parameter('detect_y_mm').value)
        self.park_pose = int(self.get_parameter('park_pose').value)
        self.wait_sec = float(self.get_parameter('detect_wait_sec').value)
        self.pt_timeout = float(self.get_parameter('point_timeout_sec').value)
        self.min_conf = float(self.get_parameter('min_confidence').value)
        self.depth_lo = float(self.get_parameter('depth_min_mm').value)
        self.depth_hi = float(self.get_parameter('depth_max_mm').value)
        self.dedup = float(self.get_parameter('dedup_mm').value)

        self.env = load_envelope()
        self.model = self._load_model(str(self.get_parameter('model_yaml').value))

        self.detect_pub = self.create_publisher(Empty, '/rebar/detect', 10)
        self.pose_pub = self.create_publisher(Int32, '/tying/goal_pose', 10)
        self.goal_pub = self.create_publisher(Point, '/tying/goal', 10)
        self.gun_pub = self.create_publisher(Float32, '/tying/goal_gun', 10)
        # [2026-12-03] 자리의 마지막 점이면 시퀀스에 "Z 를 z_safe 까지 한 번에 올려라" 를 알린다
        #   (`tying_sequence.lift_safe_hint`). 기본 꺼짐.
        self.declare_parameter('lift_safe_last', False)
        self.lift_pub = self.create_publisher(Bool, '/tying/goal_lift_safe', 10)
        self.abort_pub = self.create_publisher(Empty, '/tying/abort', 10)
        self.status_pub = self.create_publisher(String, '/plan/status', 10)

        self.grid = None
        self.grid_t = 0.0
        self.stage = None             # /stage/status — 지금 자세와 위치
        self.seq = None               # /tying/status 최신 JSON
        self.safety = None
        self.create_subscription(RebarGrid, '/rebar/crossings', self._on_grid, 10)
        self.grid_info, self.grid_info_t = None, 0.0
        self._roll_said = False      # roll 보정 로그는 한 번만
        self._rolls = collections.deque(maxlen=21)   # (시각, roll°, n_lines)
        self._det_n = 0              # 이번 검출 단계에서 건 트리거 수
        self.create_subscription(String, '/rebar/grid_info', self._on_grid_info, 10)
        self.create_subscription(String, '/tying/status', self._on_seq, 10)
        self.create_subscription(SafetyState, '/safety/state', self._on_safety, 1)
        self.create_subscription(String, '/stage/status', self._on_stage, 10)
        self.create_subscription(Empty, '/plan/start', lambda m: self._start(), 10)
        self.create_subscription(Empty, '/plan/execute',
                                 lambda m: self._execute(), 10)
        self.create_subscription(Empty, '/plan/abort',
                                 lambda m: self._stop('중단 명령'), 10)
        self.rejected = []            # 계획에서 빠진 검출과 이유 (UI 표시용)
        self._tied_cam = []           # carry_tied: 앞 자리들에서 결속한 점 (지금 카메라 좌표)
        self._mis_done = set()        # /mission/status 에서 이미 반영한 완료 단계
        self.create_subscription(String, '/mission/status', self._on_mission, 10)
        if bool(self.get_parameter('ui_ext').value):
            self.create_subscription(String, '/plan/exclude', self._on_exclude, 10)
            self.create_subscription(Empty, '/plan/skip', lambda m: self._skip(), 10)

        self.phase = 'idle'           # idle / detect / run / done / failed
        self.plans = []
        self.cur = -1
        self.detail = '대기'
        self.t_phase = 0.0
        self.t_point = 0.0
        self._sent = 0.0
        self._seq_seen = None         # 이 점에 대해 시퀀스가 움직이기 시작했는가

        self.create_timer(0.3, self.tick)
        self.create_timer(1.0, self._publish)
        if self.model is None:
            self.get_logger().error(
                f"캘리브레이션 모델을 못 읽었다 — {self.get_parameter('model_yaml').value}. "
                f"교차점을 스테이지 좌표로 바꿀 수 없다. /plan/start 를 거부한다")
        else:
            self.get_logger().info(
                f"결속 플래너 시작 — 자세 {sorted(self.model)} 모델 적재, "
                f"/plan/start 로 검출→계획"
                + ('→실행' if not self.plan_only else ' (실행은 /plan/execute)')
                + f", Z {'포함' if self.send_z else '제외'}")

    # ---- 모델 --------------------------------------------------------------
    def _load_model(self, path):
        """`stage_camera.yaml` 의 자세별 A·b. 자세 오프셋은 b 에 녹아 있다."""
        try:
            d = yaml.safe_load(open(path, encoding='utf-8')) or {}
            out = {}
            for p, v in (d.get('poses') or {}).items():
                out[int(p)] = (np.array(v['A'], float).reshape(3, 3),
                               np.array(v['b'], float).reshape(3))
            return out or None
        except Exception as e:
            self.get_logger().error(f"모델 읽기 실패 ({path}): {e}")
            return None

    def _roll_fix_y(self):
        """평면 roll 에 따른 **Y 보정량(mm)**. 쓸 수 없으면 (0.0, 사유).

        ⚠⚠ **이 보정은 stage_camera.yaml 의 b 와 한 쌍이다.** 끄려면 b 도 함께
          2026-12-02 2차 값으로 되돌려야 한다 (yaml 머리 주석 참고).

        왜 필요한가 — 장비가 자리를 옮기면 차체와 철근 평면 사이 각이 미세하게
        달라진다. 카메라는 차체에 붙어 있으니 카메라↔스테이지 관계는 그대로지만,
        **평면이 카메라에 대해 돌아간 만큼** 같은 교차점이 다른 자리로 읽힌다.
        2026-12-02 실측: 자리 세 곳에서 roll 이 2.283 → 1.592 → 1.076° 로
        단조로 돌았고 ΔY 평균이 −1.2 → +5.7 → +10.0mm 로 따라갔다.
        적합 계수 −10.73mm/° 는 기하 예측(깊이 500mm 에서 500·π/180 = 8.7mm/°)과
        맞는다. Y RMS 6.10 → 3.04, LOO 7.28 → 3.87.

        X·Z 에는 **넣지 않는다.** X 가 민감한 성분(pitch)은 같은 구간에서
        0.15° 밖에 안 움직였고 LOO 도 7.41 → 7.21 로 사실상 그대로, Z 는 오히려
        나빠졌다. 세 축에 다 거는 것은 잡음을 적합하는 것이다.

        ⚠ roll 표본이 **자리당 하나씩 3개뿐**이다. 근거는 통계가 아니라 계수가
          기하와 맞는다는 것. 자리를 더 받으면 재확인할 것.
        """
        if not bool(self.get_parameter('roll_fix_on').value):
            return 0.0, '꺼짐'
        max_age = float(self.get_parameter('grid_info_max_age_sec').value)
        need = max(1, int(self.get_parameter('roll_samples').value))
        minln = int(self.get_parameter('roll_min_lines').value)
        now = time.time()
        fresh = [(t, r, L) for t, r, L in self._rolls if now - t <= max_age]
        good = [r for _, r, L in fresh if L >= minln]
        thin = len(fresh) - len(good)
        if not good:
            return 0.0, (f'쓸 roll 표본이 없다 (신선 {len(fresh)}개, '
                         f'그중 선 {minln}개 미만 {thin}개)')
        use = good[-need:]
        roll = float(np.median(use))
        if len(use) < need:
            # ⚠ 조용히 적은 표본으로 가지 않는다 — 한 프레임이면 2.0mm 요동이다.
            self.get_logger().warning(
                f'[roll] 표본이 {len(use)}/{need} 개뿐이다 — 보정이 '
                f'{2.0 * (need / max(1, len(use))) ** 0.5:.1f}mm 수준으로 흔들릴 수 있다')
        ref = float(self.get_parameter('roll_ref_deg').value)
        lim = float(self.get_parameter('roll_fix_max_mm').value)
        fix = float(self.get_parameter('roll_coef_mm_per_deg').value) * (roll - ref)
        if abs(fix) > lim:
            # ⚠ 평면 적합이 튀면(배근이 적게 잡힌 프레임 등) 보정이 폭주한다.
            #   잘라내고 **반드시 알린다** — 조용히 자르면 왜 안 맞는지 못 찾는다.
            self.get_logger().warning(
                f'[roll] 보정 {fix:+.1f}mm 가 상한 {lim:.0f}mm 를 넘었다 '
                f'(roll {roll:.2f}° vs 기준 {ref:.2f}°) — 잘라서 쓴다. '
                f'평면 적합이 튀지 않았나 확인할 것')
            fix = math.copysign(lim, fix)
        return fix, (f'roll 중앙값 {roll:.2f}° (표본 {len(use)}개, '
                     f'기준 {ref:.2f}°) → Y {fix:+.1f}mm')

    def _to_stage(self, pose, cam):
        A, b = self.model[pose]
        s = A @ np.asarray(cam, float) + b
        fix, why = self._roll_fix_y()
        if fix:
            s = s.copy()
            s[1] += fix
        if why and why != '꺼짐' and not self._roll_said:
            self._roll_said = True
            self.get_logger().info(f'[roll] Y 보정 — {why}')
        return s

    # ---- 입력 --------------------------------------------------------------
    def _on_grid(self, msg):
        self.grid, self.grid_t = msg, time.time()

    def _on_stage(self, msg):
        try:
            self.stage = json.loads(msg.data)
        except ValueError:
            pass

    def _on_seq(self, msg):
        try:
            self.seq = json.loads(msg.data)
        except ValueError:
            pass

    def _on_safety(self, msg):
        self.safety = msg

    # ---- 진행 --------------------------------------------------------------
    def _on_mission(self, msg):
        """carry_tied: 미션 주행 단계가 끝나면 기억한 결속점을 그만큼 옮긴다."""
        try:
            m = json.loads(msg.data)
            steps = m.get('steps') or []
        except Exception:
            return
        done = {i for i, st in enumerate(steps) if st.get('state') == '완료'}
        phase = m.get('phase')
        if not done:
            # ⚠ [2026-12-18] **바뀌는 순간에만** 비운다. 전에는 완료 단계가 없는 동안 내내
            #   비워서, 첫 자리에서 묶은 점이 미션 상태가 올 때마다 지워졌다 — 5점을 묶고
            #   1점만 넘어갔다 (mission_20261218_151046). 새 바퀴 = 완료가 있다가 없어짐,
            #   새 미션 = phase 가 run 으로 들어옴.
            fresh = bool(self._mis_done) or (phase == 'run' and getattr(self, '_mis_phase', None) != 'run')
            self._mis_phase = phase
            if fresh:
                if self._tied_cam:
                    self.get_logger().info(f'결속 기억 {len(self._tied_cam)}점 비움 (새 미션·새 바퀴)')
                self._tied_cam, self._mis_done = [], set()
            return
        self._mis_phase = phase
        for i in sorted(done - self._mis_done):
            txt = str(steps[i].get('step', '')).split()
            if not txt or not self._tied_cam:
                continue
            if txt[0] == 'drive' and len(txt) > 1:
                try:
                    d = float(txt[1])
                except ValueError:
                    continue
                u = np.asarray(self.get_parameter('carry_drive_cam').value, dtype=float)
                u = u / max(np.linalg.norm(u), 1e-9)
                self._tied_cam = [q + d * u for q in self._tied_cam]
                self.get_logger().info(f'결속 기억 {len(self._tied_cam)}점을 주행 {d:+.0f}mm 만큼 옮김')
            elif txt[0] == 'lateral':
                turns = None
                if bool(self.get_parameter('carry_lateral').value) and len(txt) > 1:
                    try:
                        turns = float(txt[1])
                    except ValueError:
                        turns = None
                if turns is None:
                    self.get_logger().info(f'횡이동 — 결속 기억 {len(self._tied_cam)}점 비움')
                    self._tied_cam = []
                else:
                    u = np.asarray(self.get_parameter('carry_lateral_cam').value, dtype=float)
                    u = u / max(np.linalg.norm(u), 1e-9)
                    d = turns * float(self.get_parameter('carry_lateral_mm_per_turn').value)
                    self._tied_cam = [q + d * u for q in self._tied_cam]
                    self.get_logger().info(f'결속 기억 {len(self._tied_cam)}점을 횡이동 {d:+.0f}mm 만큼 옮김')
        self._mis_done = done

    def _start(self):
        if self.phase in ('detect', 'run'):
            return self.get_logger().warning(f'이미 진행 중이다 ({self.phase})')
        if self.model is None or self.env is None:
            return self._fail('모델이나 작업영역 표가 없다')
        # ⚠ **기동 때 한 번만 읽으면 `ros2 param set` 이 안 먹는다.** 2026-10-04 에
        #   `plan_only` 를 런타임으로 껐는데 캐시된 True 가 남아, 미션이 매
        #   `tie` 마다 계획만 세우고 멈췄다 (사람이 "결속은 안 하나" 로 알아챘다).
        #   속도·충돌 파라미터는 이동마다 다시 읽게 해 두었는데 이것만 빠졌다.
        g = self.get_parameter
        self.plan_only = bool(g('plan_only').value)
        self.send_z = bool(g('send_z').value)
        self.min_conf = float(g('min_confidence').value)
        self.depth_lo = float(g('depth_min_mm').value)
        self.depth_hi = float(g('depth_max_mm').value)
        self.dedup = float(g('dedup_mm').value)
        self.park_pose = int(g('park_pose').value)
        self.detect_x = float(g('detect_x_mm').value)
        self.detect_y = float(g('detect_y_mm').value)
        # ⚠⚠ [2026-10-08] **모델(yaml)도 미션마다 다시 읽는다.** 파라미터는 위에서
        #   다시 읽는데 이것만 `__init__` 에 남아 있었다. 캘리브레이션은 하루에도
        #   여러 번 갱신되는데(오늘 짝이 9→31개로 늘고 결속 깊이를 -58→-62 로
        #   바꿨다) 기동 때 읽은 값이 그대로 남아 **고친 모델로 안 돌았다.**
        #   실패가 조용하다는 점이 같다 — 2026-10-04 `plan_only` 와 같은 함정이다.
        #   읽기에 실패하면 **쓰던 모델을 유지한다** (중간에 파일을 저장하는 순간과
        #   겹칠 수 있으므로 비우면 미션이 통째로 죽는다).
        fresh = self._load_model(str(g('model_yaml').value))
        if fresh is not None:
            self.model = fresh
        elif self.model is None:
            self.get_logger().error('캘리브레이션 모델을 읽을 수 없다')
        else:
            self.get_logger().warning('모델 재적재 실패 — 쓰던 모델을 유지한다')

        self.plans, self.cur = [], -1
        self.grid = None
        self._sent = 0.0
        self.phase, self.t_phase = 'ready', time.time()
        self.detail = '검출 자세로'
        self._publish()

    def _fail(self, why):
        self.phase, self.detail = 'failed', f'실패: {why}'
        self.get_logger().error(self.detail)
        self._publish()

    def _stop(self, why):
        if self.phase == 'run':
            self.abort_pub.publish(Empty())
        self.phase, self.detail = 'failed', f'중단: {why}'
        self.get_logger().warning(self.detail)
        self._publish()

    def tick(self):
        if self.phase in ('idle', 'planned', 'done', 'failed'):
            return
        s = self.safety
        if s is not None and (s.estop or s.stop_switch or s.inputs_stale):
            return self._stop('안전 정지')
        if self.phase == 'ready':
            return self._do_ready()
        if self.phase == 'park':
            return self._do_park()
        if self.phase == 'detect':
            return self._do_detect()
        self._do_run()

    def _on_grid_info(self, msg):
        try:
            self.grid_info, self.grid_info_t = json.loads(msg.data), time.time()
        except ValueError:
            return
        gi = self.grid_info
        if not gi or not gi.get('ok') or 'normal_cam' not in gi:
            return
        n = np.asarray(gi['normal_cam'], float)
        nn = float(np.linalg.norm(n))
        if nn < 1e-6:
            return
        n = n / nn
        self._rolls.append((self.grid_info_t,
                            math.degrees(math.atan2(n[0], -n[2])),
                            int(gi.get('n_lines') or 0)))

    def _bar_angle_stage(self):
        """최근 `/rebar/grid_info` 의 배근 방향 → 스테이지 X 기준 각 (−45~45°). 없거나 묵었으면 None."""
        gi = self.grid_info
        age = time.time() - self.grid_info_t
        if not gi or not gi.get('ok') or 'dir1_cam' not in gi \
                or age > float(self.get_parameter('grid_info_max_age_sec').value):
            return None, f'grid_info 없음/묵음 ({age:.0f}s)'
        A = self.model.get(1, (None,))[0] if self.model else None
        if A is None:
            return None, '1번 자세 모델 없음'
        v = np.asarray(A)[:2, :] @ np.asarray(gi['dir1_cam'], float)
        ang = math.degrees(math.atan2(v[1], v[0]))
        return ((ang + 45.0) % 90.0) - 45.0, ''

    def _apply_diag(self):
        """계획한 점마다 건각을 배근 대각으로 옮기고 스테이지 좌표를 다시 낸다 (diag_mode)."""
        if not bool(self.get_parameter('diag_mode').value) or not self.plans:
            return
        bar, why = self._bar_angle_stage()
        if bar is None:
            self.get_logger().warning(f'[diag] 배근 방향을 모른다 — 자세 각도 그대로 ({why})')
            return
        try:
            from .tool_kinematics import ToolKinematics
            kin = ToolKinematics.load(str(self.get_parameter('tool').value) or None)
        except Exception as e:
            self.get_logger().error(f'[diag] 공구 기구학을 못 읽었다 — 자세 각도 그대로 ({e})')
            return
        poses = (load_pose_id('yaw') or {}).get('poses') or {}
        lim = float(self.get_parameter('diag_max_dev_deg').value)
        n = 0
        for p in self.plans:
            gp = (poses.get(p.pose) or {}).get('gun')
            if gp is None:
                continue
            g = kin.diag_gun(bar, gp)
            if abs(g - gp) > lim:
                p.why += f' · 대각 건각 {g:+.2f}° 는 자세에서 {g - gp:+.2f}° (한도 밖 — 자세 각도)'
                continue
            X2, Y2 = kin.stage_for_gun(p.xyz[0], p.xyz[1], gp, g)
            bad = envelope_violation(self.env, p.pose, {'x': X2, 'y': Y2})
            if bad:
                p.why += f' · 대각 좌표가 범위 밖 — 자세 각도 ({bad})'
                continue
            dxy = math.hypot(X2 - p.xyz[0], Y2 - p.xyz[1])
            p.xyz = (float(X2), float(Y2), p.xyz[2])
            p.gun = float(g)
            p.why += f' · 대각 건각 {g:+.2f}° ({g - gp:+.2f}°, 이탈 {kin.diag_dev_deg(gp, bar):+.1f}°→0, XY {dxy:.1f}mm)'
            n += 1
        self.get_logger().info(f'[diag] 배근 {bar:+.2f}° (스테이지 X 기준), 공구 {kin.name} — {n}/{len(self.plans)}점 대각 건각 적용')

    def _send_seq(self, x, y, pose, z=None, gun=None):
        """`tying_sequence` 에 목표를 보낸다. 자세(·건각)가 **먼저** 가야 한다."""
        self._sent = time.time()
        self._seq_seen = False
        self._goal0 = (self.seq or {}).get('goals')
        if gun is not None:
            self.gun_pub.publish(Float32(data=float(gun)))
        self.pose_pub.publish(Int32(data=int(pose)))
        self.goal_pub.publish(Point(
            x=float(x), y=float(y),
            z=float('nan') if z is None else float(z)))

    def _seq_state(self):
        """시퀀스 결과 — 'done' / 'failed' / None(진행 중) / 'stuck'.

        ⚠ **`step` 만 보면 안 된다.** 직전 명령의 묵은 'done' 에 걸려 도착한 줄로
          안다. 그래서 **목표 접수 카운터**(`goals`)가 늘었는지로 가린다.
        ⚠ "움직이기 시작하는 것을 본다" 로 하면 **이미 목표에 서 있을 때** 거꾸로
          걸린다 — precheck→done 이 한 tick 안에 끝나 상위가 'done' 밖에 못 보고
          "시작하지 않았다" 가 된다 (2026-10-04 에 검출 자세에 이미 서 있어서 미션이
          첫 단계에서 죽었다).
        """
        g = (self.seq or {}).get('goals')
        if g is None:
            # 옛 시퀀스(카운터 없음) — 움직임으로 가린다 (정확하지 않다)
            step = (self.seq or {}).get('step')
            if not self._seq_seen:
                if step not in (None, 'idle', 'done', 'failed'):
                    self._seq_seen = True
                elif time.time() - self._sent > 5.0:
                    return 'stuck'
                return None
            return step if step in ('done', 'failed') else None
        if self._goal0 is not None and g == self._goal0:
            return 'stuck' if time.time() - self._sent > 5.0 else None
        step = (self.seq or {}).get('step')
        return step if step in ('done', 'failed') else None

    def _do_ready(self):
        """검출 자세로 — `park_pose`, X 뺀 상태, Z 올림.

        `tying_sequence` 를 그대로 쓴다 (Z 올림 → XY 후퇴 → 회전 → 이동). 축에
        직접 명령하지 않는다 — 회전 안전창 검사가 거기에 들어 있다.
        """
        if self._sent == 0.0:
            if self.seq is None:
                self.detail = '/tying/status 를 기다린다'
                return
            self.get_logger().info(
                f'[ready] 검출 자세로 — {pose_label(self.park_pose)}, '
                f'X {self.detect_x:.0f} Y {self.detect_y:.0f}mm, '
                f'Z 는 시퀀스가 올린다 (건이 카메라를 가리면 먼 교차점이 안 잡힌다)')
            return self._send_seq(self.detect_x, self.detect_y, self.park_pose)
        r = self._seq_state()
        if r is None:
            self.detail = f"검출 자세로 — {(self.seq or {}).get('detail', '')}"
            return
        if r != 'done':
            return self._fail(
                f"검출 자세로 못 갔다 ({r}) — {(self.seq or {}).get('detail', '')}")
        self.phase, self.t_phase = 'detect', time.time()
        self._det_n = 1
        # ⚠ 이전 자리에서 모은 roll 표본은 버린다 — 자리가 바뀌면 다른 값이다.
        self._rolls.clear()
        # ⚠ 재트리거는 roll 보정이 **켜져 있을 때만** 돈다 (_do_detect 참고).
        #   꺼져 있는데 "5회 반복" 이라고 찍으면 로그가 거짓말을 한다 —
        #   2026-12-02 에 grid_info 가 코너당 1건인 것을 보고 기록기 버그로
        #   오진했다. 실제 도는 횟수를 적는다.
        need = (max(1, int(self.get_parameter('roll_samples').value))
                if bool(self.get_parameter('roll_fix_on').value) else 1)
        self.detail = f'검출 요청 ({need}회)'
        self.get_logger().info(
            '[detect] 검출 자세 확보 — 교차점 검출 요청'
            + (f' (평면 roll 중앙값용으로 {need}회 반복)' if need > 1
               else ' (roll 보정 꺼짐 — 1회)'))
        self.detect_pub.publish(Empty())
        self._publish()

    def _do_park(self):
        """결속을 다 끝내고 **검출 자세로 복귀**한다.

        주행과 이어지기 위한 것이다 — 다음 웨이포인트에 도착하면 곧바로
        검출·결속으로 들어갈 수 있게 끝 상태를 늘 같게 만든다. 실패해도
        결속 결과는 그대로 보고한다 (복귀 실패가 결속을 무효로 만들지 않는다).
        """
        if self._sent == 0.0:
            self.get_logger().info(
                f'[park] 검출 자세로 복귀 — {pose_label(self.park_pose)}, '
                f'X {self.detect_x:.0f} Y {self.detect_y:.0f}mm')
            return self._send_seq(self.detect_x, self.detect_y, self.park_pose)
        r = self._seq_state()
        if r is None:
            self.detail = f"복귀 중 — {(self.seq or {}).get('detail', '')}"
            return
        ok = sum(1 for p in self.plans if p.state == '완료')
        # 복귀 성공 여부를 상위가 볼 수 있게 남긴다 — 실패하면 끝 상태가 검출
        # 자세가 아니므로 다음 주행·결속의 전제가 깨진다 (2026-10-04 에 복귀가
        # 실패했는데 미션은 "완료" 로 보고해, 3번 자세로 끝난 것을 사람이 눈으로
        # 알아챘다).
        self.park_ok = (r == 'done')
        self.phase = 'done'
        self.detail = (f'{ok}/{len(self.plans)}점 완료, 검출 자세 복귀'
                       + ('' if r == 'done' else f' 실패({r})'))
        # ⚠⚠ `(logger.info if ok else logger.warning)(msg)` 로 쓰면 **안 된다** —
        #   rclpy 는 **호출 지점별로** 로깅 심각도를 캐시해서, 같은 줄에서 심각도가
        #   바뀌면 ValueError 로 노드가 죽는다. 2026-10-04 에 여기서 플래너가
        #   죽었고(점 하나가 실패해 warning 분기를 탄 순간), 그 바람에
        #   `tying_sequence` 가 Z 가 내려간 채로 복귀 후퇴를 시작했다.
        #   같은 함정을 `stage_node` 에서 먼저 당하고 적어 두었는데 반복했다.
        if r == 'done':
            self.get_logger().info(f'[done] {self.detail}')
        else:
            self.get_logger().warning(f'[done] {self.detail}')
        self._publish()

    def _do_detect(self):
        if self.grid is None or self.grid_t < self.t_phase:
            if time.time() - self.t_phase > self.wait_sec:
                return self._fail(
                    f'{self.wait_sec:.0f}s 안에 /rebar/crossings 가 오지 않았다 — '
                    f'crossing_detector 와 카메라를 확인하라')
            return
        # ⚠⚠ **평면 roll 표본을 채울 때까지 검출을 더 건다.** 한 프레임의 roll
        #   은 σ 0.188° (= Y 2.0mm) 로 흔들린다 — 2026-12-02 에 장비를 세워 둔
        #   채 6회 측정해 확인했다. 계획은 **마지막** 검출로 세우고, roll 만
        #   표본 전체의 중앙값을 쓴다. 검출 한 번이 ~2.5초다.
        need = max(1, int(self.get_parameter('roll_samples').value))
        if bool(self.get_parameter('roll_fix_on').value) and self._det_n < need:
            self._det_n += 1
            self.t_phase = time.time()
            self.detail = f'검출 {self._det_n}/{need} (roll 표본)'
            self.detect_pub.publish(Empty())
            return self._publish()
        if not self.grid.valid:
            return self._fail(f'유효 검출 없음 — {self.grid.error_message}')
        if 'frame=camera' not in self.grid.error_message:
            return self._fail(
                f'검출이 카메라 좌표가 아니다 ({self.grid.error_message}) — '
                f'검출 노드의 transform_yaml 을 비워라. 변환은 이 노드가 한다')
        self.plans = self._build(self.grid.detections)
        self._apply_diag()
        if not self.plans:
            # [2026-12-18] **묶을 점이 없는 자리는 실패가 아니다 — 다음 웨이포인트로 넘어간다.**
            #   (사용자 결정) 전에는 여기서 실패를 내서 미션이 통째로 중단됐다. carry_lateral 로
            #   횡이동 뒤에도 기억이 남자 ㄹ 둘째 줄에서 닿는 2점이 모두 '이미 결속' 으로 빠져
            #   계획이 0점이 됐다 (mission_20261218_154057). 닿는 점이 아예 없는 자리도 같다.
            #   작업자 건너뛰기(`_skip`)와 같은 길로 끝낸다 — 복귀(park) → done.
            #   ⚠ 검출 자체가 무효인 경우(위의 두 `_fail`)는 그대로 실패다.
            n_dup = sum(1 for r in self.rejected
                        if str(r.get('why', '')).startswith('이미 결속'))
            self.get_logger().warning(
                f'[plan] 이 자리는 묶을 점이 없다 — 검출 {len(self.grid.detections)}개 중 '
                f'이미 결속 {n_dup}, 나머지는 도달 불가·제외. 건너뛴다')
            self.phase, self.cur = 'run', -1
            return self._next()                # → park → done
        self.cur = -1
        self.detail = f'{len(self.plans)}점 계획'
        turns = sum(1 for a, b in zip(self.plans, self.plans[1:])
                    if a.pose != b.pose)
        self.get_logger().info(
            f"[plan] 검출 {len(self.grid.detections)}개 → 결속 {len(self.plans)}점, "
            f"자세 변경 {turns}회")
        for p in self.plans:
            self.get_logger().info(
                f"    {p.idx:2d}번  {pose_label(p.pose)}  "
                f"X {p.xyz[0]:6.1f}  Y {p.xyz[1]:6.1f}  Z {p.xyz[2]:6.1f}mm")
        if self.plan_only:
            self.phase = 'planned'
            self.detail = (f'{len(self.plans)}점 계획 (자세 변경 {turns}회) — '
                           f'실행하려면 /plan/execute')
            self.get_logger().info(f"[planned] {self.detail}")
            return self._publish()
        self.phase = 'run'
        self._next()

    def _execute(self):
        """`plan_only` 로 세워 둔 계획을 실행한다."""
        if self.phase != 'planned':
            return self.get_logger().warning(
                f'실행할 계획이 없다 (지금 {self.phase}) — /plan/start 를 먼저')
        self.phase, self.cur = 'run', -1
        self.get_logger().info(f'[run] 계획 {len(self.plans)}점 실행')
        self._next()

    def _on_exclude(self, msg):
        """`planned` 에서 사람이 고른 점을 뺀다. 검출 번호(idx) 기준."""
        if self.phase != 'planned':
            return self.get_logger().warning(f'제외 거부 — 계획 확인 단계가 아니다 ({self.phase})')
        try:
            want = {int(i) for i in (json.loads(msg.data or '{}').get('idx') or [])}
        except (ValueError, TypeError, AttributeError):
            return self.get_logger().warning(f'제외 목록을 못 읽었다: {msg.data!r}')
        n = 0
        for p in self.plans:
            if p.idx in want:
                p.state, n = '제외(작업자)', n + 1
            elif p.state == '제외(작업자)':
                p.state = '대기'              # 목록은 매번 통째로 온다 — 빠진 것은 되살린다
        self.detail = (f'{len(self.plans) - n}점 실행 예정 (작업자 제외 {n}) — '
                       f'실행하려면 /plan/execute')
        self.get_logger().info(f'[planned] {self.detail}')
        self._publish()

    def _skip(self):
        """`planned` 에서 이 자리를 통째로 건너뛴다. 복귀해서 `done` 으로 끝낸다."""
        if self.phase != 'planned':
            return self.get_logger().warning(f'건너뛰기 거부 — 계획 확인 단계가 아니다 ({self.phase})')
        for p in self.plans:
            p.state = '건너뜀(작업자)'
        self.get_logger().warning(f'[skip] 작업자가 이 자리 {len(self.plans)}점을 건너뜀')
        self.phase, self.cur = 'run', len(self.plans) - 1
        self._next()                       # → park → done

    # ---- 계획 --------------------------------------------------------------
    def _build(self, dets):
        """도달 가능한 (교차점, 자세) 를 골라 **자세 변경을 최소화**하는 순서로.

        사용자 지정 규칙이다 (2026-10-04): **지금 자세로 갈 수 있는 점이 남아
        있으면 계속 그 자세로 한다.** 하나도 못 가게 되면 그때 비로소 자세를
        바꾼다. 사분면 규칙(`pose_select`)은 쓰지 않는다 — 그건 점마다 자세를
        정하므로 왕복 회전이 생긴다.

        회전이 비싸기 때문이다. 실측으로 자세 변경은 Z 올림 + XY 후퇴 + yaw
        회전으로 20초가 넘고, 같은 자세 안의 XY 이동은 몇 초다.

        ⚠ **지금 자세에서 출발해야 한다.** "점이 많은 자세부터" 로 하면 1번
        자세에 서 있는데 4번에 점이 더 많을 때 불필요하게 먼저 돈다.
        """
        reach = []                 # [(검출번호, 카메라좌표, {자세: 스테이지좌표})]
        skipped_depth = []
        self.rejected = []
        for i, d in enumerate(dets):
            if d.confidence < self.min_conf:
                self.rejected.append({'idx': i, 'why': f'신뢰도 {d.confidence:.2f}',
                                      'cam_mm': [round(float(d.x), 1), round(float(d.y), 1), round(float(d.z), 1)]})
                continue
            # 모델이 외삽하게 두지 않는다 (위 `depth_min_mm` 주석 참고)
            if not (self.depth_lo <= d.depth_mm <= self.depth_hi):
                skipped_depth.append((i, d.depth_mm))
                self.rejected.append({'idx': i, 'why': f'깊이 {d.depth_mm:.0f}mm 범위 밖',
                                      'cam_mm': [round(float(d.x), 1), round(float(d.y), 1), round(float(d.z), 1)]})
                continue
            cam = (d.x, d.y, d.z)
            ok = {}
            for pose in sorted(self.model):
                xyz = self._to_stage(pose, cam)
                if envelope_violation(self.env, pose,
                                      {'x': float(xyz[0]),
                                       'y': float(xyz[1])}) is None:
                    ok[pose] = xyz
            if ok:
                reach.append((i, cam, ok))
            else:
                self.rejected.append({'idx': i, 'why': '어느 자세로도 도달 불가',
                                      'cam_mm': [round(float(v), 1) for v in cam]})

        # ⚠ **조용히 버리지 않는다.** 왜 점이 줄었는지 로그에 남아야 사람이 안다
        #   (이 저장소는 조용한 필터로 여러 번 시간을 잃었다).
        if skipped_depth:
            self.get_logger().warning(
                f"깊이 범위 밖 {len(skipped_depth)}개 제외 "
                f"(허용 {self.depth_lo:.0f}~{self.depth_hi:.0f}mm): "
                + ", ".join(f"{i}번 {z:.0f}mm" for i, z in skipped_depth))

        left = list(reach)
        pose = (self.stage or {}).get('pose')
        if pose not in self.model:
            # 자세를 모르면(자세 사이) 점이 남은 **가장 작은** 자세로 시작한다
            pose = self._next_pose(left, 0)

        # ── 1단계: 자세를 순서대로 쓸며 점을 자세에 배정한다 ──────────────
        groups, taken = [], set()
        while left:
            here = [t for t in left if pose in t[2] and t[0] not in taken]
            if here:
                groups.append((pose, here))
                taken |= {t[0] for t in here}
                left = [t for t in left if t[0] not in taken]
            if not left:
                break
            nxt = self._next_pose(left, pose)
            if nxt is None:
                break               # 남은 점은 어떤 자세로도 못 간다
            pose = nxt

        # ── 2단계: 각 자세 안의 방문 순서를 **다음 자세 첫 점까지 포함해** 정한다 ──
        order = self._order_groups(groups, self._here(groups[0][0]) if groups
                                   else np.zeros(2))
        out = []
        carry_r = (float(self.get_parameter('carry_radius_mm').value)
                   if bool(self.get_parameter('carry_tied').value) else 0.0)
        for pose, ts in order:
            for idx, cam, ok in ts:
                # ⚠ `ts` 원소의 셋째는 **자세별 좌표 사전**이다 (좌표가 아니다)
                xyz = ok[pose]
                if any(q.pose == pose
                       and np.hypot(*(np.asarray(q.xyz[:2]) - xyz[:2])) < self.dedup
                       for q in out):
                    self.rejected.append({'idx': idx, 'why': '중복',
                                          'cam_mm': [round(float(v), 1) for v in cam]})
                    continue        # 같은 자리에 두 번 결속하지 않는다
                if carry_r > 0 and any(
                        np.linalg.norm(np.asarray(cam, dtype=float)[:3] - q) < carry_r
                        for q in self._tied_cam):
                    self.rejected.append({'idx': idx, 'why': '이미 결속 (앞 자리)',
                                          'cam_mm': [round(float(v), 1) for v in cam]})
                    continue
                out.append(Plan(idx, pose, [float(v) for v in xyz], cam,
                                f'{pose_label(pose)} 유지'
                                if out and out[-1].pose == pose
                                else f'{pose_label(pose)}로 변경'))
        return out

    def _order_groups(self, groups, start):
        """자세 묶음들의 방문 순서를 **총 이동거리 최소**로 정한다.

        자세 안에서만 가까운 순으로 가면 틀린다 — 그 자세의 **마지막 점이 다음
        자세의 첫 점에서 멀면** 거기서 다 잃는다 (사용자 지적, 2026-10-04).
        그래서 "이 묶음을 어디서 끝낼지" 까지 같이 고른다.

        묶음 뒤에서부터 계산한다 (`_best_order`):

            F(묶음 i, 들어온 위치 e) = min   [ e 에서 시작해 묶음 i 를 전부 돌고
                                     끝점 j     j 에서 끝나는 최단거리
                                              + F(묶음 i+1, j) ]

        자세 변경 자체의 비용(회전·Z 올림)은 자세 순서가 이미 정해져 있으므로
        어느 순서를 골라도 같다 — 그래서 거리만 비교하면 된다.

        ⚠ 묶음이 8점을 넘으면 최근접으로 내려간다. 완전탐색은 점 수에 대해
        지수로 커지고, 8점이면 이미 20만 가지다 (실측 8검출 중 도달 6점이라
        넘을 일이 드물다).
        """
        if not groups:
            return []
        memo = {}

        def F(i, e):
            if i >= len(groups):
                return 0.0, []
            key = (i, round(float(e[0]), 1), round(float(e[1]), 1))
            if key in memo:
                return memo[key]
            pose, ts = groups[i]
            best = None
            for seq in self._candidates(ts, e, pose):
                d = 0.0
                cur = e
                for t in seq:
                    d += float(np.hypot(*(t[2][pose][:2] - cur)))
                    cur = t[2][pose][:2]
                rest, tail = F(i + 1, cur)
                if best is None or d + rest < best[0]:
                    best = (d + rest, [(pose, list(seq))] + tail)
            memo[key] = best
            return best

        return F(0, np.asarray(start, float))[1]

    def _candidates(self, ts, e, pose):
        """방문 순서 후보. 8점 이하면 전부, 넘으면 최근접 하나만."""
        import itertools
        if len(ts) <= 8:
            return itertools.permutations(ts)
        seq, left, cur = [], list(ts), np.asarray(e, float)
        while left:
            k = min(range(len(left)),
                    key=lambda m: float(np.hypot(*(left[m][2][pose][:2] - cur))))
            t = left.pop(k)
            cur = t[2][pose][:2]
            seq.append(t)
        return [tuple(seq)]

    def _next_pose(self, left, cur):
        """다음 자세. **번호가 커지는 방향으로만** 간다 (1→2→3→4).

        사용자 지정 순서다 (2026-10-04). "남은 점을 가장 많이 덮는 자세" 로 하면
        1→4→2 처럼 건너뛰어 총 회전량이 늘고, 시연에서 다음 동작을 예측할 수
        없다. 번호 순으로 쓸면 yaw 가 한 방향으로만 돌아 왕복이 없다.

        큰 쪽에 남은 점이 없으면 작은 쪽으로 되돌아간다 — 시작 자세가 1번이
        아니었을 때(호밍 직후가 아닌 경우)를 위한 것이고, 그때는 되돌아가는
        회전이 한 번 생긴다.
        """
        poses = sorted(self.model)
        has = lambda q: any(q in ok for _, _, ok in left)
        for q in poses:
            if q > cur and has(q):
                return q
        for q in poses:
            if q < cur and has(q):
                return q
        return None

    def _here(self, pose):
        """그 자세에서의 현재 XY. 모르면 원점 쪽에서 출발한다."""
        m = (self.stage or {}).get('current_mm') or {}
        if (self.stage or {}).get('pose') == pose \
                and m.get('x') is not None and m.get('y') is not None:
            return np.array([float(m['x']), float(m['y'])])
        return np.array([0.0, 0.0])

    # ---- 실행 --------------------------------------------------------------
    def _next(self):
        self.cur += 1
        while (self.cur < len(self.plans)
               and self.plans[self.cur].state.startswith('제외')):
            self.cur += 1                  # 작업자가 뺀 점
        if self.cur >= len(self.plans):
            # 끝났으면 **검출 자세로 돌아간다** — 주행과 이어지기 위해서다
            ok = sum(1 for p in self.plans if p.state == '완료')
            self.phase, self.t_phase = 'park', time.time()
            self.park_ok = None
            self._sent = 0.0
            self.detail = f'{ok}/{len(self.plans)}점 완료 — 검출 자세로 복귀'
            return self._publish()
        p = self.plans[self.cur]
        p.state = '진행'
        self.t_point = time.time()
        self._sent = 0.0
        self.detail = (f'{self.cur + 1}/{len(self.plans)} — {p.idx}번 교차점 '
                       f'{pose_label(p.pose)} ({p.xyz[0]:.1f}, {p.xyz[1]:.1f}, '
                       f'{p.xyz[2]:.1f})')
        self.get_logger().info(f"[run] {self.detail}")
        self._publish()

    def _do_run(self):
        p = self.plans[self.cur]
        if time.time() - self.t_point > self.pt_timeout:
            p.state = f'타임아웃 {self.pt_timeout:.0f}s'
            self.get_logger().warning(f"{p.idx}번 {p.state} — 건너뛴다")
            self.abort_pub.publish(Empty())
            return self._next()
        # 자세를 **먼저** 보내고 목표를 보낸다 (시퀀스가 그 순서를 요구한다)
        if self._sent == 0.0:
            if self.seq is None:
                self.detail = '/tying/status 를 기다린다 — tying_sequence 가 떠 있는가'
                return
            if bool(self.get_parameter('lift_safe_last').value):
                last = not any(not q.state.startswith('제외')
                               for q in self.plans[self.cur + 1:])
                self.lift_pub.publish(Bool(data=bool(last)))
            return self._send_seq(p.xyz[0], p.xyz[1], p.pose,
                                  p.xyz[2] if self.send_z else None, gun=p.gun)
        r = self._seq_state()
        if r == 'stuck':
            p.state = '시퀀스가 시작하지 않았다'
            self.get_logger().warning(f"{p.idx}번 {p.state} — 건너뛴다")
            return self._next()
        if r == 'done':
            p.state = '완료'
            if bool(self.get_parameter('carry_tied').value):
                self._tied_cam.append(np.asarray(p.cam, dtype=float)[:3].copy())
            return self._next()
        if r == 'failed':
            p.state = f"실패: {(self.seq or {}).get('detail', '')}"
            self.get_logger().warning(f"{p.idx}번 {p.state} — 건너뛴다")
            return self._next()
        self.detail = (f"{self.cur + 1}/{len(self.plans)} — {p.idx}번 "
                       f"[{(self.seq or {}).get('step')}] "
                       f"{(self.seq or {}).get('detail', '')}")

    # ---- 발행 --------------------------------------------------------------
    def _publish(self):
        self.status_pub.publish(String(data=json.dumps({
            'phase': self.phase,
            'total': len(self.plans),
            'current': self.cur if 0 <= self.cur < len(self.plans) else None,
            'points': [p.as_dict() for p in self.plans],
            # 상위(미션)가 **복귀 중 주행을 먼저 시작**할지 판단하는 근거다.
            # Z 가 올라와 있으면 XY 후퇴·yaw 회전은 주행과 겹쳐도 안전하다.
            'z_mm': ((self.seq or {}).get('current_mm') or {}).get('z'),
            'park_ok': getattr(self, 'park_ok', None),
            'rejected': self.rejected,
            'plan_only': self.plan_only,
            'detail': self.detail,
        }, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TyingPlanner()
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
