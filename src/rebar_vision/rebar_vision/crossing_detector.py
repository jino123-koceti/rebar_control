#!/usr/bin/env python3
"""L5 — Orbbec 교차점 검출. 컬러+depth 에서 결속 지점을 찾아 3D 좌표로 낸다.

## 무엇을 내는가

    /rebar/crossings (RebarGrid)  검출 지점들. 각 점은 RebarDetection:
        pixel_u, pixel_v   박스 **중심** (2차년도 좌표변환이 쓰는 기준)
        depth_mm           그 점의 깊이 (작은 창의 중앙값 — 한 픽셀은 튄다)
        x, y, z            3D 좌표 (mm)
        confidence         신뢰도

⚠ **`error_message` 에 좌표계가 적혀 있다.** 캘리브레이션 전에는 `frame=camera`
  (카메라 광학 좌표계) 이고, `stage_transform.yaml` 이 있으면 `frame=stage` 다.
  `RebarDetection.msg` 주석은 "로봇 프레임" 이라고 적혀 있지만, 변환을 못 뜬 상태에서
  로봇 좌표인 척하면 그게 사고로 이어진다. 그래서 명시한다.

## 모델

RF-DETR Medium (`cameras.yaml` 의 `model:`). **YOLO 가 아니다.**
클래스 이름과 **순서**는 `cameras.yaml` 의 `model.class_names` 가 유일한 출처다.
⚠ 체크포인트가 이름을 안 들고 있으므로 코드/설정이 순서를 줘야 한다. 모델을
  바꾸면 **반드시 같이 바꾼다** — 순서가 틀리면 라벨이 조용히 뒤바뀐다.
  2026-09-30 모델: `['_', 'crossing', 'tie', 'untie']` (클래스 머리 4)
  2026-11-11 모델: `['crossing', 'tie', 'untie', '_']` (클래스 머리 5)

**tie/untie 를 가리지 않는다.** 운용 방침이 "이중결속이더라도 결속하는 게 맞다" 이므로,
검출된 지점은 클래스와 무관하게 전부 결속 대상으로 본다. 같은 점에 tie·untie 가
동시에 떠도 `merge_px` 안이면 한 점으로 합치고 신뢰도가 높은 쪽 라벨을 남긴다.

## 왜 여러 프레임을 모으나

검출이 프레임마다 흔들린다. 2차년도도 3프레임을 합쳤다. 같은 지점이 여러 프레임에서
나오면 좌표를 평균 내어 안정시킨다.

## 깊이가 없으면 버린다

depth 가 0 인 픽셀이 40% 가량 된다(실측 유효율 57%). 깊이 없는 검출은 3D 로 못 바꾸니
결과에서 뺀다. 몇 개가 빠졌는지는 `total_detected` 와 개수 차이로 알 수 있다.
"""

import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Empty, String
from rebar_base_interfaces.msg import RebarDetection, RebarGrid


def load_model_cfg():
    """cameras.yaml 의 model 항목. 없으면 기본값."""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    default = dict(path='src/rebar_control/model/new_weights_260930.pt',
                   class_names=['_', 'crossing', 'tie', 'untie'],
                   threshold=0.3, fp16=True, merge_px=25)
    try:
        p = os.path.join(get_package_share_directory('rebar_base_control'),
                         'config', 'cameras.yaml')
        m = (yaml.safe_load(open(p, encoding='utf-8')) or {}).get('model') or {}
        default.update({k: v for k, v in m.items() if v is not None})
    except Exception:
        pass
    return default


class CrossingDetector(Node):
    def __init__(self):
        super().__init__('crossing_detector')
        cfg = load_model_cfg()

        self.declare_parameter('weights', str(cfg['path']))
        self.declare_parameter('threshold', float(cfg['threshold']))
        self.declare_parameter('fp16', bool(cfg['fp16']))
        self.declare_parameter('merge_px', float(cfg['merge_px']))
        # ⚠⚠ [사용자 지시 2026-10-15] **배근 간격 기반 중복 제거.**
        #   `merge_px`(화소)·`dedup_mm`(25mm)로는 **51~59mm 떨어진 중복 오검출**이
        #   그대로 통과했다 (2026-10-15 실측, 사용자가 오검출로 확인).
        #   배근 간격이 양방향 200mm 로 일정하므로, **그 절반보다 가까운 두 검출은
        #   같은 교차점**일 수밖에 없다 — 진짜 교차점 둘을 합칠 위험이 원리적으로 없다.
        #   화소가 아니라 **mm 로 판정**한다: 화소 기준은 깊이에 따라 거리가 달라져
        #   먼 줄에서 진짜 점을 합칠 수 있다.
        #   0 이면 끈다.
        # ⚠⚠ [2026-10-20] 200 → **0 (끔)**. 상·하부근 2단 배근에서는 "200mm 간격"
        #   가정이 깨진다 — 상부근과 하부근이 70~75mm 로 겹쳐 보이는 자리에서
        #   **결속대상 상부근 교차점 2개**를 신뢰도만 보고 버렸다 (사용자 정답과 대조).
        #   원래 목적(하부근 교차점 억제)도 제대로 못 했다. 층 구분은 층 판정이 맡는다.
        # ⚠⚠ [2026-11-30] 0 → **200 으로 되살렸다.** 위에서 끈 사유가 사라졌다 —
        #   그때는 층을 가를 수단이 `layer_ratio_min`(비율) 뿐이었고 그마저 꺼져
        #   있어서, 중복 제거가 상·하부근 쌍(70~75mm)을 신뢰도만 보고 합쳤다.
        #   지금은 `drop_lower_layer`(프레임 모델 기반, 2026-11-18 추가)가 **이
        #   중복 제거보다 먼저** 하부근을 빼낸다. 남은 것이 전부 상부근이면
        #   100mm 안에 있는 두 점은 같은 교차점일 수밖에 없다.
        #   실측 근거 (2026-11-30, 13점):
        #       중복 쌍      32 · 45 · 50mm   (이전 기록 51~59mm)
        #       실제 이웃   162 · 176 · 195mm
        #     → 두 구간 사이가 비어 있다. lim=100mm 는 아래로 1.7배, 위로 1.6배 여유.
        #   ⚠ **층 분리가 실제로 돌았을 때만 적용한다** (아래 `drop_on` 검사).
        #     프레임 모델이 실패하면 하부근이 남아 있어 위의 2026-10-20 고장이
        #     그대로 재현된다 — 그때는 중복 제거를 건너뛴다.
        self.declare_parameter('grid_spacing_mm', 200.0)
        # ⚠ **상부근만 남긴다** (2026-10-20 추가). 깊이로 층을 갈라 상부근
        #   띠에 걸친 검출만 내보낸다. 간격 필터(위)가 하려다 못 한 일을
        #   여기서 제대로 한다 — 층은 신뢰도가 아니라 **높이**로 갈린다.
        #   값은 "검출 둘레 원(반지름 `layer_radius_px`) 안에서 상부근 띠가
        #   차지하는 넓이 비율" 의 하한. 0 이면 끈다.
        #   실측 정답 대조 (2026-10-20, 현재 설정):
        #     진짜 상부근 교차점 0.416~0.482 / 허위·하부근 0.177~0.252
        #     → 빈 구간 한가운데인 **0.35**. 여유가 양쪽으로 0.07 이상이다.
        #   근거 그림: docs/design/figures/layer_roi_split.png 등
        self.declare_parameter('layer_ratio_min', 0.0)  # [2026-11-18 RB441T 기본값] 옛 비율 필터 끔 — 작업 범위 안 상부근을 오제외했다. 층은 drop_lower_layer 로
        self.declare_parameter('layer_radius_px', 50)
        # ⚠⚠ [2026-11-06] **1단 배근 구간에서는 층 필터를 건너뛴다.**
        #   테스트베드가 1단·2단 **혼재**라 전역으로 끌 수도, 켤 수도 없다.
        #   끄면 2단 구간에서 허위 교차점에 건을 내리고, 켜면 1단 구간에서
        #   검출이 전멸한다 (실측: 8개 전부 탈락, 비율 0.000~0.313).
        #   가르는 근거는 **띠 개수**다. `_bands` 가 12mm 보다 좁은 틈은 같은
        #   층으로 묶으므로, 상·하부근(70~75mm 간격)은 확실히 두 띠로 갈린다:
        #       1단  층 중심 [160, 0]mm   → 철근 띠 1개 + 데크
        #       2단  층 중심 [160, 88, 0] → 철근 띠 2개 + 데크
        #   철근 띠가 하나뿐이면 **가를 층이 없다** → 필터를 건너뛴다.
        #   ⚠ 2단인데 하부근이 가려져 안 보이면 1단으로 오인한다. 그때는
        #     허위 교차점이 통과하므로, 의심되면 false 로 끈다.
        self.declare_parameter('single_layer_pass', True)
        # 데크 평면에서 이 높이 이상인 띠만 '철근 띠'로 센다 (데크 자체 제외)
        self.declare_parameter('layer_floor_mm', 50.0)
        # ⚠⚠ [2026-10-17] 3 → **1**. 이름과 달리 **프레임을 모으는 게 아니라
        #   같은 RGB 한 장에 추론을 N 번 반복**한다 (아래 detect 참고).
        #   RF-DETR 은 결정론적이라 결과가 거의 같다 — 흔들림을 못 줄인다.
        #   실측 2026-10-17 (같은 장면, 각 4회):
        #     frames=3 → 중앙 0.82초, 출력 10~11, 모델 13~14
        #     frames=1 → 중앙 0.74초, 출력  9~10, 모델 12~14
        #   ⚠ 절감은 0.08초(10%)뿐이다. 추론이 전체 시간을 지배하지 않는다
        #     (영상 변환·깊이 중앙값·발행이 더 크다). '3배 빨라진다' 는 틀렸다.
        #   흔들림을 실제로 줄이는 것은 `depth_frames` 다 (시간 방향 중앙값).
        self.declare_parameter('frames', 1)            # 같은 영상 추론 반복 횟수
        self.declare_parameter('rate', 1.0)            # 0 이면 트리거로만 동작
        self.declare_parameter('depth_window', 5)      # 깊이 중앙값 창 (홀수)
        # ⚠⚠ [2026-10-16 사용자 지적] **depth 를 여러 장 모아 화소별 중앙값을 쓴다.**
        #   예전에는 `_on_depth` 가 마지막 1장만 들고 있어서, 그 한 장이 튀면
        #   그대로 깊이 오차가 됐다. 더 나쁜 건 **그 프레임에서 0 이면 그 교차점이
        #   통째로 버려진다**는 것이다 — depth 유효율이 57% 뿐이라 자주 일어난다.
        #   여러 장 중 하나만 값이 있으면 살아나므로 유효율도 같이 올라간다.
        #   ⚠ 지연은 없다 — 콜백에서 미리 쌓아 둔 것을 쓴다. 1 이면 옛 동작과 같다.
        self.declare_parameter('depth_frames', 5)      # 합칠 depth 장수 (1 = 끔)
        # ⚠⚠ [2026-11-06] **컬러도 여러 시점을 모아 추론한다.** `frames` 는 같은
        #   한 장을 재추론해서 흔들림을 못 줄인다(위 주석). 실제로 x·y 를 안정
        #   시키려면 **서로 다른 시점의 영상**에서 검출해 합쳐야 한다 —
        #   `_merge` 가 merge_px 안의 검출을 **평균**내므로 그냥 같이 넣으면 된다.
        #   근거(2026-11-06 캘리): 같은 교차점을 다시 검출하면 좌표가 1.1~2.6mm
        #   흔들린다. 캘리 잔차 3.68mm 의 상당 부분이 이 잡음이고, N장 평균이면
        #   √N 으로 준다. 추론이 N배 걸리지만 검출 시간은 결속 예산 밖이다.
        self.declare_parameter('color_frames', 3)     # 추론할 서로 다른 컬러 장수
        # 모델 검출(녹색) vs 실제 출력(빨강) 겹쳐 그린 그림. 빈 문자열이면 안 그린다.
        # ⚠ **절대경로여야 한다** — 상대경로는 노드의 작업 디렉터리(서비스 기준)에
        #   떨어져서 찾을 수 없다 (2026-10-16 에 실제로 그랬다).
        self.declare_parameter(
            'debug_png',
            '/home/koceti/ros2_ws/src/rebar_control/data/vision/detect_debug.png')
        self.declare_parameter('transform_yaml', '')   # 있으면 stage 좌표로 변환

        g = self.get_parameter
        self.weights = str(g('weights').value)
        self.threshold = float(g('threshold').value)
        self.merge_px = float(g('merge_px').value)
        self.grid_mm = float(g('grid_spacing_mm').value)
        self.n_frames = int(g('frames').value)
        self.win = max(1, int(g('depth_window').value) | 1)
        self.n_depth = max(1, int(g('depth_frames').value))
        from collections import deque
        self.depth_buf = deque(maxlen=self.n_depth)
        self.n_color = max(1, int(g('color_frames').value))
        self.color_buf = deque(maxlen=12)   # 최근 컬러 메시지 (변환은 검출 때만)
        self.classes = list(cfg['class_names'])

        if not os.path.isabs(self.weights):
            self.weights = os.path.join(os.path.expanduser('~/ros2_ws'), self.weights)

        self.bridge = None
        self.model = None
        self.color = None
        self.depth = None
        self.t_color = 0.0        # 마지막 컬러 **수신** 시각 (헤더 스탬프 아님)
        self.t_depth = 0.0
        self.K = None                                  # fx, fy, cx, cy

        self.create_subscription(Image, '/camera/color/image_raw',
                                 self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw',
                                 self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/color/camera_info',
                                 self._on_info, qos_profile_sensor_data)
        self.create_subscription(Empty, '/rebar/detect', lambda m: self.detect(), 10)

        self.pub = self.create_publisher(RebarGrid, '/rebar/crossings', 10)
        self.status_pub = self.create_publisher(String, '/rebar/detector_status', 10)
        # ── 국소 깊이 보정 + 배근 방향 (2026-11-18, `grid_refine.py`) ──────────────
        #   `local_refine`      : 계산하고 `/rebar/grid_info`(JSON) 로 **기록만** 한다 (좌표 그대로)
        #   `local_refine_apply`: 보정 좌표를 `/rebar/crossings` 에 쓴다 (보정량이 한도 안일 때만)
        #   ⚠ 둘 다 기본 꺼짐 — 끄면 이 기능이 없던 때와 똑같다. 정답 대비 정확도는 아직 미검증.
        #   배근 방향(`dir1_cam`)은 `tying_planner` 의 `diag_mode` 가 집게를 배근 대각에 맞추는 데 쓴다.
        self.declare_parameter('local_refine', True)  # [2026-11-18 RB441T 기본값] 기록만 (apply 는 꺼짐) — drop_lower_layer·대각이 쓴다
        # 영상이 이보다 오래되면 검출하지 않는다 (0 = 끔). `_not_ready` 주석 참고
        self.declare_parameter('image_max_age_sec', 3.0)
        self.declare_parameter('local_refine_apply', False)
        # [2026-12-02] 후보정 v2. docs/design/REFINE_v2_20261202.md
        # ⚠⚠ **v2 는 캘리 모델의 입력 좌표를 바꾼다.** 화소 깊이로 맞춘 기존
        #   stage_camera.yaml 의 A·b 에 v2 좌표를 넣으면 안 된다 — 켤 때는
        #   v2 좌표로 A·b 를 반드시 다시 맞추고, 롤→Y 보정은 끈다
        #   (자리별 Y 편향이 v2 로 사라지므로 롤 항이 없는 것을 고치려 든다).
        # v1 이 왜 모자란가: fm['Q'](평면용 ROI·3칸 솎음)를 써서 가장자리에서
        #   점이 없다 — 실측 12점 중 4점만 성공, 실결속 로그도 1/16점이었다.
        self.declare_parameter('local_refine_mode', 'v1')   # v1 | v2
        # 작업영역 밖 검출 제외. ⚠ **평면용 refine_roi_poly 로 거르면 안 된다** —
        #   일부러 좁게 잡은 다각형이라 정상 교차점까지 빠진다 (13개 중 5개만 남음).
        self.declare_parameter('drop_outside_roi', False)
        self.declare_parameter('detect_roi_poly', [330, 30, 990, 30, 1180, 640, 110, 640])
        self.declare_parameter('local_refine_max_mm', 8.0)    # 이보다 많이 옮기면 RF-DETR 값 유지 (이중 배근 등)
        self.declare_parameter('local_refine_radius_mm', 60.0)
        self.declare_parameter('refine_band_mm', [135.0, 190.0])   # 데크 위 상부근 높이 띠 (실측 167~173)
        self.declare_parameter('refine_roi_u', [260, 1020])        # 컬러 화소 열 범위 — 좌우 프레임 레일 제외
        # ── 평면 적합 ROI·띠 개선 (2026-12-02, docs/ROI_frame_model_20261202.md) ──
        # ⚠⚠ **지금 띠(135~190)는 철근이 아니라 프레임 레일을 잡고 있다.**
        #   이 테스트베드의 상부근은 데크 위 **128mm** 인데 레일이 154mm 라,
        #   hb·배근각·Q 가 전부 레일에서 나온다. drop_lower_layer 의 층 판정이
        #   26mm 어긋난 기준으로 돌고, 롤도 ±0.19~0.27° 흔들린다.
        # ⚠ **셋을 따로 켜면 안 된다.** 실측:
        #     ROI 만  → 띠가 레일 높이라 ROI 안에 띠 점이 없어 **10/10 실패**
        #     띠만    → 레일이 섞여 배근각이 -5.5° 튄다
        #     셋 다   → 롤 ±0.03°, hb 127~130 (= 진짜 상부근)
        # ⚠ ROI 는 **카메라 장착 상태 기준**이다. 장착이 바뀌면 다시 그릴 것.
        # ⚠ refine_roi_gun 은 **검출 표준 자세(X0·Y175·1번)** 에서만 맞다.
        # 기본값 = 꺼짐 → 켜기 전과 동작이 같다.
        # ⚠ 기본값을 `[]` 로 두면 rclpy 가 **BYTE_ARRAY** 로 추론해 정수 배열을
        #   넣을 수 없다 ("Wrong parameter type, expected Type.BYTE_ARRAY").
        #   `[0]` 으로 두면 INTEGER_ARRAY 가 되고, 길이 검사(>=6 / ==4)가
        #   그대로 "꺼짐" 판정이 된다.
        self.declare_parameter('refine_roi_poly', [0])  # [u,v, u,v, ...] 시계방향, 6개 미만 = 안 씀
        self.declare_parameter('refine_roi_gun', [0])   # [u0,v0,u1,v1] 결속건 가림 상자, 4개 아니면 안 씀
        self.declare_parameter('refine_plane_svd', False)   # RANSAC 뒤 인라이어 SVD 재적합
        self.declare_parameter('refine_band_auto', False)   # 상부근 띠를 높이 히스토그램으로 자동
        # ⚠ [2026-11-18] **하부근 가짜 교차점 제외** (`local_refine` 이 켜져 있어야 동작).
        #   상부근 띠 중앙값(`deck_h_mm`)보다 `drop_below_mm` 넘게 낮은 검출을 결과에서 뺀다.
        #   실측 2026-11-18: 상부근 0~-13mm / 하부근 -110~-129mm — 둘 사이가 넓다.
        #   그중 2개가 planner 깊이 필터(330~660)를 통과해 결속 예행연습에서 하부근으로 내려갔다.
        #   기본 꺼짐. 프레임 모델이 실패하면 아무것도 빼지 않는다.
        self.declare_parameter('drop_lower_layer', True)  # [2026-11-18 RB441T 기본값]
        self.declare_parameter('drop_below_mm', 50.0)
        # ── 교차점 모양 판정 (PCA) [2026-11-30] ───────────────────────────
        # ⚠⚠ **층 높이만으로는 못 거르는 가짜가 있다.** 상부 가로근과 **하부**
        #   세로근이 만나는 자리는 영상에서 교차로 보이고, 검출점 높이도
        #   상부근이라 `drop_lower_layer` 를 통과한다. 그런데 결속 대상이
        #   아니다 — 두 철근이 다른 층이라 묶이지 않는다 (2026-11-30 실장비에서
        #   사용자가 이 유형을 지목했다).
        # 어떻게 가르나 (ref/student 의 PCA 아이디어): 검출점 둘레에서
        #   **같은 층 화소만** 남기면, 진짜 교차점은 **십자**라 두 방향 분산이
        #   비슷하고(비율 ~1), 가짜는 가로근 **한 줄**만 남아 선이 된다(비율 큼).
        #   2x2 공분산 고유값 비율 l1/l2 로 재고 임계 이하만 남긴다.
        # ⚠⚠ **기준면은 검출점 자신의 높이다.** 전역 상부근 띠(`hb`)를 쓰면
        #   안 된다 — 화면 위치에 따라 철근이 117~155mm 로 흔들려 24mm 틀리고,
        #   크롭에 결속건이 들어오면 분위수 기준면이 235mm 로 오염된다.
        #   둘 다 2026-11-30 에 실제로 겪었고, 검출점 높이로 바꾸니 세 점이
        #   130~132mm 로 일관됐다.
        # ⚠ 크롭은 **120px 이하**. 160px 에서는 가장자리의 엉뚱한 세로 조각이
        #   섞여 가짜가 2.45 까지 내려온다 (아래 실측 참고).
        # ⚠⚠ **임계는 학생 코드의 2.0 이 아니라 10 이다.** 2026-11-30 라벨
        #   11점(진짜 10 · 가짜 1, crop 100 · band 18) 실측:
        #       진짜  1.12 1.16 1.21 1.34 1.73 1.94 1.99 2.10 4.61 5.05
        #       가짜  29.6
        #     → 5.05 와 29.6 사이가 **완전히 비어 있다**(5.9배). 10 이면 양쪽
        #       2배씩 여유다. 임계 스윕: 6~20 전부 11/11 정답.
        #   ⚠ 학생 값 **2.0 을 그대로 쓰면 진짜를 3/10 버린다**(30%). 그쪽
        #     장비는 깊이 품질과 거리가 달라 분포가 다른 것으로 보인다 —
        #     남의 임계를 그대로 가져오지 말 것.
        # ⚠⚠ **기본 꺼짐.** 가짜 표본이 **1개뿐**이라 임계 상한의 근거가 약하다.
        #   그리고 진짜 교차점에서 한쪽 철근 깊이가 통째로 빠지면 선으로 보여
        #   버려질 수 있는데, 그 오류는 아직 관측하지 못했다. 가짜를 더 모아
        #   확인한 뒤에 켤 것.
        # ── 교차 철근 높이 판정 (팔 높이) [2026-12-03] ─────────────────────
        # ⚠⚠ PCA 모양 판정은 이 장비의 하부근 가짜를 **못 거른다** — 사용자가 지목한 가짜
        #   (636,504) 가 5개 미션에서 PCA 1.8~2.7 로 진짜(1.1~5)와 같은 범위였다. 깊이 화면에서는
        #   위 철근(가로)만 보이고 아래 철근(트러스 하현재)은 ~100mm 아래라 "십자" 로 남는다.
        # 어떻게 가르나: 검출점에서 두 배근 방향(dir1·법선×dir1)으로 25~55mm 나가며, 옆으로 ±12mm
        #   안에서 **가장 높은 면**이 검출점보다 얼마나 낮은지(drop)를 잰다. 진짜 교차점은 네 방향
        #   모두 철근이 있어 drop 이 -5~15mm(철근 한 굵기). 가짜는 아래 철근 방향 **양쪽**이 90~100mm
        #   (하현재) 또는 바닥 — 한 방향 쌍이 양쪽 다 `cross_arm_drop_mm` 를 넘으면 가짜.
        #   실측 2026-12-03: 지목 가짜 5/5 (93~100mm), 같은 미션 진짜 결속점 0 오탐 (최대 15mm).
        #   오후 미션의 걸린 점 8개를 사진으로 보니 하현재·바닥 테이프와 겹친 자리였다 (결속은
        #   "성공" 했지만 상부근 하나만 묶었다).
        # ⚠ 옆으로 ±12mm 를 보는 이유: 검출점이 교차점에서 철근 굵기만큼 비켜 있으면 직선으로만
        #   재서 세로근을 놓쳤다 (오탐). ⚠ 한쪽만 깊은 것(철근 끝·영상 가장자리)은 가짜로 안 본다.
        # 값은 늘 계산해 grid_info 의 `arm_drop_mm` 에 남긴다. 빼는 것은 `cross_arm_drop` 일 때만.
        self.declare_parameter('cross_arm_drop', False)
        self.declare_parameter('cross_arm_drop_mm', 40.0)
        self.declare_parameter('cross_pca_on', False)
        self.declare_parameter('cross_pca_thr', 10.0)
        self.declare_parameter('cross_pca_crop_px', 100)
        self.declare_parameter('cross_pca_band_mm', 18.0)
        self.grid_info_pub = self.create_publisher(String, '/rebar/grid_info', 10)

        self.R, self.t = None, None
        self._load_transform(str(g('transform_yaml').value))

        rate = float(g('rate').value)
        if rate > 0:
            self.create_timer(1.0 / rate, self.detect)
        self.get_logger().info(
            f"교차점 검출 시작 — 모델 {os.path.basename(self.weights)}, "
            f"임계 {self.threshold}, {self.n_frames}프레임 합침, "
            f"depth {self.n_depth}장 중앙값, "
            f"좌표계 {'stage' if self.R is not None else 'camera(캘리브레이션 전)'}"
            + ("" if rate > 0 else ", 트리거 전용(/rebar/detect)"))

        # ⚠⚠ **모델을 기동 직후 미리 적재한다.** 예전에는 첫 검출 요청 때 올렸고
        #   그게 약 20초 걸렸다 — `tying_planner` 의 검출 대기가 15초라 **그 날의
        #   첫 시도가 항상 실패**했다 (2026-10-07 실측: 19:56:15 타임아웃 →
        #   19:56:20 적재 완료 → 19:56:24 검출 9개). 전원 켜고 기다려도 안 풀린다 —
        #   적재가 **요청 전에는 시작되지 않기** 때문이다.
        # ⚠ 생성자에서 바로 부르지 않는다 — 20초 동안 spin 이 안 돌면 이 노드가
        #   죽은 것처럼 보인다. one-shot 타이머로 첫 spin 뒤에 올린다.
        self._warm = self.create_timer(0.1, self._warmup)

    def _warmup(self):
        '''기동 직후 한 번 — 모델을 미리 올린다.

        적재가 실패해도 노드는 살려 둔다 — `detect` 가 다시 시도한다.
        적재 실패를 기동 실패로 만들면 카메라가 늦게 붙는 경우에 노드가 사라진다.
        '''
        self.destroy_timer(self._warm)
        t0 = time.time()
        ok = self._ensure_model()
        self.get_logger().info(
            f"모델 예비 적재 {'완료' if ok else '실패'} — {time.time() - t0:.1f}초"
            + ('' if ok else ' (첫 검출에서 다시 시도한다)'))

    # ---- 준비 --------------------------------------------------------------
    def _load_transform(self, path):
        if not path or not os.path.exists(path):
            return
        try:
            import yaml
            d = yaml.safe_load(open(path, encoding='utf-8')) or {}
            self.R = np.array(d['R'], dtype=float).reshape(3, 3)
            self.t = np.array(d['t'], dtype=float).reshape(3)
            self.get_logger().info(f"좌표변환 적용: {path}")
        except Exception as e:
            self.get_logger().error(f"좌표변환 읽기 실패 ({path}): {e}")

    def _ensure_model(self):
        if self.model is not None:
            return True
        try:
            import contextlib
            import io
            import rfdetr
            import torch
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(buf):
                self.model = rfdetr.RFDETRMedium(
                    pretrain_weights=self.weights, num_classes=len(self.classes))
                if bool(self.get_parameter('fp16').value):
                    self.model.inference(dtype=torch.float16)
            self.get_logger().info("모델 적재 완료")
            return True
        except Exception as e:
            self.get_logger().error(f"모델 적재 실패: {e}")
            return False

    # ---- 입력 --------------------------------------------------------------
    def _on_color(self, msg):
        self.color = msg
        self.t_color = time.time()
        self.color_buf.append(msg)      # 변환은 하지 않는다 — 검출 때 쓸 것만 바꾼다

    def _on_depth(self, msg):
        self.depth = msg
        self.t_depth = time.time()
        # ⚠ 원본 메시지가 아니라 **배열로** 쌓는다 — 뒤에서 한 번에 쌓으려면
        #   변환을 N 번 해야 하고, 해상도가 섞이면 stack 이 터진다.
        try:
            a = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception:
            return
        if self.depth_buf and self.depth_buf[0].shape != a.shape:
            self.depth_buf.clear()          # 해상도가 바뀌었다 — 섞지 않는다
        self.depth_buf.append(a.copy())

    def _on_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    # ---- 검출 --------------------------------------------------------------
    def _depth_stack(self):
        """최근 depth 들을 **화소별 중앙값**으로 합친 한 장.

        0 은 "못 쟀다" 는 뜻이라 평균에 넣으면 거리를 끌어내린다. 그래서 화소마다
        **0 이 아닌 값들만** 보고 중앙값을 낸다. 전부 0 인 화소만 0 으로 남는다.
        그래서 장수를 늘리면 깊이가 안정될 뿐 아니라 **유효 화소가 늘어난다.**
        """
        buf = list(self.depth_buf)
        if not buf:
            return self.bridge.imgmsg_to_cv2(self.depth,
                                             desired_encoding='passthrough')
        if len(buf) == 1:
            return buf[0]
        a = np.stack(buf).astype(np.float32)
        a[a <= 0] = np.nan
        with np.errstate(all='ignore'):
            med = np.nanmedian(a, axis=0)
        return np.nan_to_num(med, nan=0.0).astype(buf[0].dtype)

    def _depth_at(self, dimg, u, v, scale=(1.0, 1.0)):
        """작은 창의 중앙값. 한 픽셀만 읽으면 0 이나 튄 값을 잡는다.

        `scale` 은 컬러→depth 화소 비율이다. `depth_registration` 을 끄면 depth 가
        컬러보다 작게 나오는데(예: 컬러 1280x800, depth 640x400), 그대로 읽으면
        **큰 좌표가 범위를 벗어나 조용히 버려진다** — 화면 오른쪽·아래 검출이
        통째로 사라진다 (2026-09-30 무부하 시험에서 6개 중 4개가 이렇게 없어졌다).
        """
        h, w = dimg.shape
        u = int(round(u * scale[0]))
        v = int(round(v * scale[1]))
        r = self.win // 2
        u0, u1 = max(0, u - r), min(w, u + r + 1)
        v0, v1 = max(0, v - r), min(h, v + r + 1)
        patch = dimg[v0:v1, u0:u1]
        good = patch[patch > 0]
        return float(np.median(good)) if good.size else 0.0

    def detect(self):
        why = self._not_ready()
        if why:
            self._status(why)
            return
        if not self._ensure_model():
            self._status('모델 적재 실패')
            return

        # ⚠ [2026-10-17] **검출마다 다시 읽는다.** 예전에는 `__init__` 에서만 읽어
        #   `ros2 param set` 이 조용히 안 먹었다 — `frames` 를 1 로 바꿔 측정했는데
        #   시간이 그대로여서 알았다. 튜닝하려면 노드를 재시작해야 했다.
        g = self.get_parameter
        self.n_frames = max(1, int(g('frames').value))
        self.win = max(1, int(g('depth_window').value) | 1)
        self.threshold = float(g('threshold').value)
        self.grid_mm = float(g('grid_spacing_mm').value)
        self.layer_min = float(g('layer_ratio_min').value)
        self.layer_r = int(g('layer_radius_px').value)

        import cv2
        bgr = self.bridge.imgmsg_to_cv2(self.color, desired_encoding='bgr8')
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        dimg = self._depth_stack()

        # **서로 다른 시점**의 컬러 여러 장에서 검출해 합친다 (`color_frames`).
        #   `_merge` 가 가까운 검출의 좌표를 평균내므로 그대로 넣으면 평균이 된다.
        #   `frames`(같은 장 재추론)와 달리 이쪽은 실제로 흔들림을 줄인다.
        self.n_color = max(1, int(g('color_frames').value))
        imgs = [rgb]
        if self.n_color > 1:
            seen = {id(self.color)}
            for m in reversed(list(self.color_buf)[:-1]):
                if len(imgs) >= self.n_color:
                    break
                if id(m) in seen:
                    continue
                seen.add(id(m))
                try:
                    imgs.append(cv2.cvtColor(
                        self.bridge.imgmsg_to_cv2(m, desired_encoding='bgr8'),
                        cv2.COLOR_BGR2RGB))
                except Exception:
                    pass
        raw = []
        for _img in imgs:
            for _ in range(max(1, self.n_frames)):
                det = self.model.predict(_img, threshold=self.threshold,
                                         include_source_image=False)
                for (x1, y1, x2, y2), cid, conf in zip(det.xyxy, det.class_id,
                                                       det.confidence):
                    cid = int(cid)
                    name = (self.classes[cid] if 0 <= cid < len(self.classes)
                            else f'slot{cid}')
                    raw.append([(x1 + x2) / 2.0, (y1 + y2) / 2.0,
                                name, float(conf)])

        merged = self._merge(raw)
        total = len(merged)

        # 컬러와 depth 해상도가 다르면 화소 좌표를 환산해야 한다
        ch, cw = rgb.shape[:2]
        dh, dw = dimg.shape[:2]
        scale = (dw / float(cw), dh / float(ch))
        if (dw, dh) != (cw, ch) and not getattr(self, '_warned_size', False):
            self._warned_size = True
            self.get_logger().warning(
                f"컬러 {cw}x{ch} 와 depth {dw}x{dh} 해상도가 다릅니다 — 화소를 "
                f"{scale[0]:.3f}x{scale[1]:.3f} 로 환산합니다. "
                f"정확도를 위해 depth_registration:=true 를 권합니다")

        out = RebarGrid()
        out.grid_rows = 0            # 격자 정렬 안 함 (2차년도 2x3 개념을 쓰지 않는다)
        out.grid_cols = 0
        out.total_detected = min(255, total)
        fx, fy, cx, cy = self.K
        # ── 국소 깊이 보정 준비 (켜져 있을 때만) ───────────────────────────────
        refine_on = bool(g('local_refine').value)
        refine_apply = refine_on and bool(g('local_refine_apply').value)
        fm, fm_why, grid_rows = None, '', []
        if refine_on:
            t_fm = time.time()
            try:
                from rebar_vision.grid_refine import frame_model
                band = [float(x) for x in g('refine_band_mm').value]
                roi = [int(x) for x in g('refine_roi_u').value]
                Kd = (fx * scale[0], fy * scale[1], cx * scale[0], cy * scale[1])
                poly = [int(x) for x in (g('refine_roi_poly').value or [])]
                mask = None
                if len(poly) >= 6:
                    mask = np.zeros(np.asarray(dimg).shape[:2], np.uint8)
                    pts = (np.array(poly, np.float32).reshape(-1, 2)
                           * np.array(scale, np.float32)).astype(np.int32)
                    cv2.fillPoly(mask, [pts], 1)
                    gb = [int(x) for x in (g('refine_roi_gun').value or [])]
                    if len(gb) == 4:
                        mask[int(gb[1] * scale[1]):int(gb[3] * scale[1]),
                             int(gb[0] * scale[0]):int(gb[2] * scale[0])] = 0
                fm, fm_why = frame_model(
                    np.asarray(dimg, np.float32), Kd, band=tuple(band),
                    roi_u=((0, 10 ** 9) if mask is not None
                           else (roi[0] * scale[0], roi[1] * scale[0])),
                    roi_mask=mask,
                    refine_plane=bool(g('refine_plane_svd').value),
                    auto_band=bool(g('refine_band_auto').value))
            except Exception as e:                       # 보정이 검출을 막으면 안 된다
                fm, fm_why = None, f'예외 {type(e).__name__}: {e}'
            t_fm = time.time() - t_fm
        dets = []
        drop_on = fm is not None and bool(g('drop_lower_layer').value)
        drop_lim = float(g('drop_below_mm').value)
        n_low = 0
        n_arm, arm_out = 0, []
        # 작업영역 밖 검출 제외 (평면용 refine_roi_poly 와 **다른** 넓은 다각형)
        n_out = 0
        drop_roi = None
        if bool(g('drop_outside_roi').value):
            dp = [int(x) for x in (g('detect_roi_poly').value or [])]
            if len(dp) >= 6:
                drop_roi = np.array(dp, np.int32).reshape(-1, 2)
            else:
                self.get_logger().warning(
                    'drop_outside_roi 가 켜졌는데 detect_roi_poly 가 비었다 — 거르지 않는다')
        for u, v, name, conf in merged:
            ui, vi = int(round(u)), int(round(v))
            z = self._depth_at(dimg, ui, vi, scale)
            if z <= 0:
                continue                       # 깊이 없는 검출은 3D 로 못 바꾼다
            # ⚠ [2026-10-15] 깊이를 빼고 화소 비례로 가는 안을 시험했다가 **되돌렸다.**
            #   이 장비는 카메라가 비스듬해 **스테이지 X 와 깊이의 상관이 -0.89** 다 —
            #   X 를 맞추는 정보가 사실상 깊이에 들어 있다. 빼면 LOO 가
            #   12.0 → 20.2mm 로 나빠졌다 (짝 47개, 다섯 모델 비교).
            p = np.array([(u - cx) * z / fx, (v - cy) * z / fy, z], dtype=float)
            h_rel = None
            if fm is not None:
                h_rel = float(p @ fm['n'] + fm['d0'] - fm['hb'])   # 상부근 띠 중앙 기준 높이 (mm)
                mode = str(g('local_refine_mode').value or 'v1')
                r, r_why, mv_v2 = None, '', None
                try:
                    if mode == 'v2':
                        from rebar_vision.grid_refine import refine_local
                        r, extra = refine_local(
                            np.asarray(dimg, np.float32), Kd, fm,
                            ui * scale[0], vi * scale[1],
                            max_move=float(g('local_refine_max_mm').value))
                        if r is None:
                            r_why = str(extra)
                        else:
                            # ⚠ v2 의 **진짜 이동량**은 자기 출발점(광선∩윗면)
                            #   기준이다. 화소깊이 p 와의 거리로 재면 높이 보정이
                            #   섞여 한도(25mm)를 넘은 것처럼 보인다 — 실제로
                            #   37mm 로 찍혀 "가닥 건너뜀" 감시가 무의미해졌다.
                            mv_v2 = float(extra)
                    else:
                        from rebar_vision.grid_refine import refine
                        r = refine(fm, p,
                                   r_local=float(g('local_refine_radius_mm').value))
                        if r is None:
                            r_why = 'v1 점 부족'
                except Exception as e:
                    # ⚠ 보정이 검출을 막으면 안 된다. 다만 **조용히 넘기지 않는다** —
                    #   전에 여기서 사유를 안 남겨 왜 보정이 안 도는지 몰랐다.
                    r, r_why = None, f'{type(e).__name__}: {e}'
                mv = None if r is None else float(np.linalg.norm(r - p))
                if mv_v2 is not None:
                    mv = mv_v2          # v2 는 출발점 기준 이동량을 쓴다
                if mode == 'v2':
                    # v2 는 refine_local 안에서 이미 max_move 로 걸렀고, 이동량은
                    #   **출발점(광선∩윗면) 기준**이라 화소 깊이 p 와의 거리로
                    #   다시 재면 안 된다 (높이까지 바뀌어 항상 커 보인다).
                    used = bool(refine_apply and r is not None)
                else:
                    used = bool(refine_apply and r is not None
                                and mv <= float(g('local_refine_max_mm').value))
                grid_rows.append({'u': ui, 'v': vi, 'conf': round(float(conf), 3),
                                  'mode': mode, 'why': r_why or None,
                                  # 화소깊이 점과의 거리도 같이 남긴다 (높이
                                  #   보정 포함 — 두 값의 차이가 곧 높이 보정량)
                                  'move_from_px_mm': (None if r is None else
                                                      round(float(np.linalg.norm(r - p)), 2)),
                                  'raw': [round(float(x), 2) for x in p],
                                  'ref': None if r is None else [round(float(x), 2) for x in r],
                                  'move_mm': None if mv is None else round(mv, 2), 'applied': used,
                                  'h_rel_mm': round(h_rel, 1),
                                  'dropped': bool(drop_on and h_rel < -drop_lim)})
                if drop_on and h_rel < -drop_lim:
                    n_low += 1
                    continue                   # 하부근 — 결속 대상 아님
                # 교차 철근 높이 판정 — 늘 재서 남기고, 켜져 있을 때만 뺀다 (파라미터 주석)
                try:
                    arms = self._arm_drops(dimg, scale, np.asarray(r if r is not None else p, float), fm)
                except Exception as e:
                    arms = None
                    self.get_logger().warning(f'팔 높이 판정 실패 — {type(e).__name__}: {e}',
                                              throttle_duration_sec=10.0)
                if arms is not None:
                    lim_a = float(g('cross_arm_drop_mm').value)
                    under = any(a is not None and b is not None and min(a, b) > lim_a
                                for a, b in ((arms[0], arms[1]), (arms[2], arms[3])))
                    grid_rows[-1]['arm_drop_mm'] = [None if a is None else round(a, 1) for a in arms]
                    grid_rows[-1]['under_cross'] = bool(under)
                    if under and bool(g('cross_arm_drop').value):
                        grid_rows[-1]['dropped'] = True
                        n_arm += 1
                        arm_out.append((ui, vi, arms))
                        continue               # 위·아래 층이 겹쳐 보이는 가짜 교차점
                if used:
                    p = np.asarray(r, dtype=float)
            if drop_roi is not None and cv2.pointPolygonTest(
                    drop_roi, (float(ui), float(vi)), False) < 0:
                n_out += 1
                continue                       # 작업영역 밖 — 결속 대상 아님
            if self.R is not None:
                p = self.R @ p + self.t
            d = RebarDetection()
            d.pixel_u, d.pixel_v = ui, vi
            d.depth_mm = float(z)
            d.x, d.y, d.z = float(p[0]), float(p[1]), float(p[2])
            d.confidence = float(conf)
            d.camera_id = 0
            dets.append(d)

        if refine_on:
            import json as _json
            info = {'ok': fm is not None, 'why': fm_why, 'frame': 'camera', 'apply': refine_apply,
                    't_frame_ms': round(t_fm * 1000, 1), 'crossings': grid_rows}
            if fm is not None:
                info.update({'dir1_cam': [round(float(x), 5) for x in fm['dir1']],
                             'normal_cam': [round(float(x), 5) for x in fm['n']],
                             'deck_h_mm': round(fm['hb'], 1), 'n_lines': fm['n_lines'],
                             'spread_deg': round(fm['spread'], 3),
                             # ⚠ 실제로 쓴 띠를 남긴다 — auto_band 면 프레임마다
                             #   달라지므로 안 적으면 나중에 재현이 안 된다.
                             'band_mm': [round(x, 1) for x in fm.get('band', band)],
                             'roi_poly': bool(mask is not None),
                             'plane_svd': bool(g('refine_plane_svd').value),
                             'band_auto': bool(g('refine_band_auto').value)})
            self.grid_info_pub.publish(String(data=_json.dumps(info, ensure_ascii=False)))
            if drop_on:
                self.get_logger().info(f"하부근 제외 {n_low}개 (상부근보다 {drop_lim:.0f}mm 넘게 낮음)")
            if n_arm:
                self.get_logger().warning(
                    f"층 겹침 가짜 교차점 {n_arm}개 제외 (교차 철근이 양쪽 다 "
                    f"{float(g('cross_arm_drop_mm').value):.0f}mm 넘게 낮음): "
                    + ", ".join(f"({u},{v}) " + "/".join('-' if a is None else f"{a:.0f}" for a in arms)
                                for u, v, arms in arm_out))
            else:
                flag = [(r_['u'], r_['v']) for r_ in grid_rows if r_.get('under_cross')]
                if flag:
                    self.get_logger().info(f"층 겹침 의심 {len(flag)}개 (기록만, cross_arm_drop 꺼짐): {flag}")
            if n_out:
                self.get_logger().info(f"작업영역 밖 제외 {n_out}개 (detect_roi_poly)")
            mvs = [r['move_mm'] for r in grid_rows if r['move_mm'] is not None]
            self.get_logger().info(
                f"국소 보정 {'적용' if refine_apply else '기록만'} — "
                + (f"{len(mvs)}/{len(grid_rows)}점, 이동 중앙 {np.median(mvs):.1f}mm, "
                   f"상부근 데크 위 {fm['hb']:.0f}mm, 프레임 {t_fm * 1000:.0f}ms" if fm is not None and mvs
                   else f"실패: {fm_why}"))
        n_depth_ok = len(dets)
        dets = self._layer_filter(dets, dimg, scale)
        n_layer_ok = len(dets)

        # 교차점 모양 판정 (PCA). ⚠ 프레임 모델이 있어야 층 높이를 낼 수 있다.
        n_pca = 0
        if bool(g('cross_pca_on').value) and fm is not None and dets:
            dets, pca_out = self._cross_pca(dets, dimg, scale, fm)
            n_pca = len(pca_out)
            if pca_out:
                self.get_logger().warning(
                    f"모양 판정 {n_pca}개 제외 (PCA > "
                    f"{float(g('cross_pca_thr').value):.1f} = 십자가 아니라 선): "
                    + ", ".join(f"({d.pixel_u},{d.pixel_v}) {r:.1f}"
                                for d, r in pca_out))
        elif bool(g('cross_pca_on').value) and fm is None:
            self.get_logger().warning('모양 판정 건너뜀 — 프레임 모델 실패')

        # 배근 간격의 **절반**보다 가까운 검출끼리는 한 점으로 본다 (위 주석).
        #   신뢰도가 높은 쪽을 남긴다 — 낮은 쪽이 오검출일 확률이 높다.
        #   ⚠ **조용히 버리지 않는다.** 왜 점이 줄었는지 로그에 남아야 사람이 안다.
        # ⚠⚠ **`drop_on` 을 함께 본다.** 층 분리가 안 돈 상태에서 이 제거를 걸면
        #   상·하부근 쌍(70~75mm)을 합치면서 **하부근을 남길 수 있다** —
        #   2026-10-20 에 실제로 그래서 껐다 (위 파라미터 주석).
        if self.grid_mm > 0 and len(dets) > 1 and not drop_on:
            self.get_logger().warning(
                f"간격 중복 제거 건너뜀 — 층 분리가 돌지 않았다 "
                f"(프레임 모델 {'실패' if fm is None else '정상'}, "
                f"drop_lower_layer {'켬' if bool(g('drop_lower_layer').value) else '끔'}). "
                f"하부근이 섞여 있을 수 있어 신뢰도로 합치면 위험하다")
        elif self.grid_mm > 0 and len(dets) > 1:
            lim = self.grid_mm / 2.0
            keep, dropped = [], []
            for d in sorted(dets, key=lambda e: -e.confidence):
                near = next((k for k in keep
                             if float(np.hypot(k.x - d.x, k.y - d.y)) < lim), None)
                if near is None:
                    keep.append(d)
                else:
                    dropped.append((d, near, float(np.hypot(near.x - d.x, near.y - d.y))))
            if dropped:
                self.get_logger().warning(
                    f"간격 중복 {len(dropped)}개 제외 (기준 {lim:.0f}mm = 배근 "
                    f"{self.grid_mm:.0f}mm 의 절반): "
                    + ", ".join(f"conf {d.confidence:.2f} ↔ {n.confidence:.2f} "
                                f"{g:.0f}mm" for d, n, g in dropped))
            dets = keep

        out.detections = dets
        out.valid = bool(dets)
        frame = 'stage' if self.R is not None else 'camera'
        out.error_message = (f"frame={frame}" if dets else
                             f"frame={frame} / 유효 검출 없음")
        self.pub.publish(out)
        # 어디서 줄었는지 한 줄로 보인다 — 뭉뚱그리면 원인을 못 찾는다
        self._status(
            f"검출 {total}개 → 깊이 {n_depth_ok}개 → 상부근 {n_layer_ok}개"
            + (f" → 모양 {n_layer_ok - n_pca}개" if n_pca else "")
            + f" → 출력 {len(dets)}개, 좌표계 {frame}")
        self._debug_png(bgr, merged, dets, scale, dimg)

    def _arm_drops(self, dimg, scale, P, fm, rs=(25.0, 35.0, 45.0, 55.0),
                   lat=(-12.0, -6.0, 0.0, 6.0, 12.0)):
        """검출점 P(카메라, mm)에서 네 배근 방향으로 철근 윗면이 얼마나 낮은가 [+dir1, -dir1, +dir2, -dir2].

        근거는 `cross_arm_drop` 파라미터 주석. 못 잰 방향은 None.
        """
        fx, fy, cx, cy = self.K
        d = np.asarray(dimg, np.float32)
        h, w = d.shape[:2]
        up = np.asarray(fm['n'], float)
        up = up / np.linalg.norm(up)
        d1 = np.asarray(fm['dir1'], float)
        d1 = d1 - d1.dot(up) * up
        d1 = d1 / np.linalg.norm(d1)
        d2 = np.cross(up, d1)
        out = []
        for dv, side in ((d1, d2), (-d1, d2), (d2, d1), (-d2, d1)):
            best = None
            for r in rs:
                for l in lat:
                    X = P + dv * r + side * l
                    if X[2] <= 1.0:
                        continue
                    u = (X[0] * fx / X[2] + cx) * scale[0]
                    v = (X[1] * fy / X[2] + cy) * scale[1]
                    ui, vi = int(round(u)), int(round(v))
                    if not (0 <= ui < w and 0 <= vi < h):
                        continue
                    patch = d[max(0, vi - 2):vi + 3, max(0, ui - 2):ui + 3]
                    patch = patch[patch > 0]
                    if patch.size == 0:
                        continue
                    z = float(patch.min())                  # 창에서 가장 가까운 점 = 철근 윗면
                    q = np.array([(ui / scale[0] - cx) * z / fx,
                                  (vi / scale[1] - cy) * z / fy, z])
                    drop = float((P - q).dot(up))           # + = 검출점보다 낮다
                    best = drop if best is None else min(best, drop)
            out.append(best)
        return out

    def _cross_pca(self, dets, dimg, scale, fm):
        """교차점 모양 판정 — 같은 층 화소가 **십자인가 선인가**. (남길 것, 버린 것)

        근거와 실측은 `cross_pca_on` 파라미터 주석에. 요지는 두 가지다 —
        기준면은 **검출점 자신의 높이**이고, 크롭은 **120px 이하**여야 한다.
        """
        g = self.get_parameter
        thr = float(g('cross_pca_thr').value)
        crop = int(g('cross_pca_crop_px').value)
        band = float(g('cross_pca_band_mm').value)
        fx, fy, cx, cy = (self.K[0] * scale[0], self.K[1] * scale[1],
                          self.K[2] * scale[0], self.K[3] * scale[1])
        d = np.asarray(dimg, np.float32)
        dh, dw = d.shape[:2]
        keep, dropped = [], []
        for det in dets:
            u0 = int(round(det.pixel_u * scale[0]))
            v0 = int(round(det.pixel_v * scale[1]))
            # 기준면 — 검출점 둘레 7화소 깊이 중앙값으로 낸 높이
            w = 7
            s0 = d[max(0, v0 - w):v0 + w, max(0, u0 - w):u0 + w]
            s0 = s0[s0 > 0]
            if len(s0) < 5:
                keep.append(det)                 # 깊이가 없으면 **판정하지 않는다**
                continue
            z0 = float(np.median(s0))
            h0 = float(np.array([(u0 - cx) * z0 / fx, (v0 - cy) * z0 / fy, z0])
                       @ fm['n'] + fm['d0'])
            c2 = max(8, int(round(crop * scale[0])) // 2)
            x0, x1 = max(0, u0 - c2), min(dw, u0 + c2)
            y0, y1 = max(0, v0 - c2), min(dh, v0 + c2)
            sub = d[y0:y1, x0:x1]
            vv, uu = np.nonzero(sub > 0)
            if len(uu) < 10:
                keep.append(det)
                continue
            D = sub[vv, uu]
            U, V = uu + x0, vv + y0
            P = np.stack([(U - cx) * D / fx, (V - cy) * D / fy, D], 1)
            h = P @ fm['n'] + fm['d0']
            m = np.abs(h - h0) < band
            if int(m.sum()) < 3:
                keep.append(det)
                continue
            xs, ys = U[m].astype(float), V[m].astype(float)
            a, b2 = xs.var(), ys.var()
            cxy = ((xs - xs.mean()) * (ys - ys.mean())).mean()
            half = 0.5 * (a + b2)
            diff = float(np.sqrt(0.25 * (a - b2) ** 2 + cxy ** 2))
            l1, l2 = half + diff, half - diff
            r = (l1 / l2) if l2 > 1e-6 else float('inf')
            # ⚠ **메시지 객체에 속성을 붙이지 않는다.** `RebarDetection` 은
            #   `__slots__` 이 있어 `det._pca = r` 이 AttributeError 로 터진다
            #   (2026-11-30 에 노드가 이걸로 죽었다). 비율은 따로 들고 나간다.
            if r <= thr:
                keep.append(det)
            else:
                dropped.append((det, r))
        return keep, dropped

    def _layer_filter(self, dets, dimg, scale):
        """상부근 띠에 걸친 검출만 남긴다. `layer_ratio_min` 이 0 이면 끈다.

        왜 필요한가: 검출 모델은 층을 모른다. 하부근끼리의 교차점이나,
        상부근이 하부근 위를 지나가는 **허위 교차점**도 똑같이 찾아낸다.
        거기에 건을 내리면 헛친다. 층은 깊이로만 갈린다.

        ⚠ **조용히 버리지 않는다** — 몇 개를 어떤 비율로 버렸는지 남긴다.
        """
        # ⚠⚠ [2026-11-06] **매번 다시 읽는다** (`debug_png` 와 같은 이유).
        #   층 필터는 **2단 배근 전용**이다. 하부근이 없는 1단 배근에서는
        #   가를 층이 없는데도 "상부근 띠에 35% 이상" 을 요구해 **검출을
        #   전멸시킨다** — 실측 비율 0.000~0.304 로 8개 전부 탈락했다.
        #   배근 방식은 현장에서 바뀌는데 기동 시 한 번만 읽으면 서비스를
        #   재시작해야 하고, 그러면 **호밍이 날아간다.** 그래서 런타임 값이다:
        #       ros2 param set /crossing_detector layer_ratio_min 0.0   # 1단
        #       ros2 param set /crossing_detector layer_ratio_min 0.35  # 2단
        self.layer_min = float(self.get_parameter('layer_ratio_min').value)
        if self.layer_min <= 0 or not dets or self.K is None:
            return dets
        try:
            from rebar_vision.layer_rank import rank_map, layer_ratio, pick_rank
        except ImportError as e:
            self.get_logger().warning(f"층 분리 모듈을 못 읽었다 — 층 필터 건너뜀: {e}")
            return dets

        # 깊이 영상 기준 내부 파라미터. 컬러와 해상도가 다르면 비례로 환산한다
        fx, fy, cx, cy = self.K
        sx, sy = scale
        Kd = (fx / sx, fy / sy, cx / sx, cy / sy)
        rank, info = rank_map(np.asarray(dimg, dtype=np.float32), Kd)

        # 1단 구간인가 — 철근 띠가 하나뿐이면 가를 층이 없다
        floor_mm = float(self.get_parameter('layer_floor_mm').value)
        heights = sorted((-c for c in info['centers']), reverse=True)
        rebar_bands = [h for h in heights if h >= floor_mm]
        if (bool(self.get_parameter('single_layer_pass').value)
                and len(rebar_bands) < 2):
            self.get_logger().info(
                f"1단 배근 구간 — 층 필터 건너뜀 "
                f"(철근 띠 {len(rebar_bands)}개, 층 중심 "
                f"{[round(h) for h in heights]}mm)",
                throttle_duration_sec=10.0)
            return dets

        up = pick_rank(info, 120, 300, 'high')
        if up is None:
            self.get_logger().warning(
                "상부근 띠를 못 골랐다 — 층 필터 건너뜀 "
                f"(띠 높이 {[round(-c) for c in info['centers']]})")
            return dets

        keep, drop = [], []
        for d in dets:
            r = layer_ratio(rank, d.pixel_u / sx, d.pixel_v / sy, self.layer_r, up)
            (keep if r >= self.layer_min else drop).append((d, r))
        if drop:
            self.get_logger().warning(
                f"상부근 아님 {len(drop)}개 제외 (비율 < {self.layer_min:.2f}, "
                f"상부근 높이 {-info['centers'][up]:.0f}mm): "
                + ", ".join(f"({d.pixel_u},{d.pixel_v}) {r:.3f}" for d, r in drop))
        return [d for d, _ in keep]

    def _debug_png(self, bgr, merged, dets, scale, dimg):
        """모델이 찾은 것과 실제로 나간 것을 한 장에 겹쳐 그린다.

        ⚠⚠ [2026-10-16] 시연 직전에 **모델은 8~9개를 찾는데 출력이 4~6개**인
          상황이 나왔다. 어디서 버려지는지 토픽만 봐서는 알 수 없다 —
          `total_detected` 와 개수 차이로 "몇 개" 만 알 뿐 "어느 것" 을 모른다.
          그래서 두 집합을 겹쳐 그린다.
            **녹색** = 모델이 찾은 것 (merged)
            **빨강** = 실제로 나간 것 (dets)
          녹색만 있고 빨강이 없는 점이 **버려진 점**이고, 그 자리의 깊이를 같이
          적어 둬서 "깊이 0 이라 버려졌는지" 가 그림에서 바로 보이게 한다.
        """
        # 매번 다시 읽는다 — `ros2 param set` 으로 껐다 켤 수 있게 (재시작 불필요)
        png = str(self.get_parameter('debug_png').value or '')
        if not png:
            return
        try:
            import cv2
            im = bgr.copy()
            # 번호 = 발행되는 detections 의 인덱스. 사람과 "몇 번 점" 으로 대화하려고
            #   그린다 — 검출마다 순서가 바뀌니 번호는 **그 장 안에서만** 유효하다.
            got = [(int(round(d.pixel_u)), int(round(d.pixel_v))) for d in dets]
            for u, v, name, conf in merged:
                ui, vi = int(round(u)), int(round(v))
                z = self._depth_at(dimg, ui, vi, scale)
                idx = next((i for i, (a, b) in enumerate(got)
                            if abs(ui - a) <= 2 and abs(vi - b) <= 2), None)
                cv2.circle(im, (ui, vi), 22, (0, 255, 0), 2)
                if idx is not None:
                    cv2.circle(im, (ui, vi), 11, (0, 0, 255), -1)
                    # 맨 윗줄은 위에 쓰면 상단 띠(30px)에 가려진다 → 아래에 쓴다
                    org = (ui - 46, vi - 18 if vi > 60 else vi + 44)
                    cv2.putText(im, str(idx), org, cv2.FONT_HERSHEY_SIMPLEX,
                                0.9, (0, 0, 0), 5)
                    cv2.putText(im, str(idx), org, cv2.FONT_HERSHEY_SIMPLEX,
                                0.9, (255, 255, 255), 2)
                cv2.putText(im, f"{conf:.2f}", (ui + 26, vi - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                cv2.putText(im, ("z%d" % z) if z > 0 else "z0!",
                            (ui + 26, vi + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            (0, 255, 0) if z > 0 else (0, 0, 255), 1)
            cv2.rectangle(im, (0, 0), (im.shape[1], 30), (0, 0, 0), -1)
            cv2.putText(im, f"green=model {len(merged)}   red=output {len(dets)}"
                            f"   dropped {len(merged) - len(dets)}",
                        (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 1)
            cv2.imwrite(png, im)
        except Exception as e:                      # 디버그 그림이 검출을 막으면 안 된다
            self.get_logger().warning(f"디버그 그림 실패: {e}")

    def _not_ready(self):
        if self.color is None:
            return '컬러 영상 없음 (드라이버 확인)'
        if self.depth is None:
            return 'depth 영상 없음 (depth_registration 확인)'
        if self.K is None:
            return 'camera_info 없음'
        # ⚠⚠ [2026-12-18] **묵은 영상으로 추론하면 안 된다.**
        #   예전에는 `is None` 만 봤다. 한 번이라도 프레임이 오면 마지막 장이
        #   영원히 남으므로, 카메라가 죽어도 그 사진으로 계속 검출했다.
        #   실제 사고: 13:37 에 USB 허브를 건드려 작업 카메라가 끊겼는데
        #   13:41·13:42 미션이 **검출 11개로 두 번 똑같이** 나왔다 — 200mm
        #   전진한 뒤인데 같은 사진이었다. 결속이 전진 전 좌표로 들어갔다.
        #   **카메라가 빠지면 멈춰야 한다. 틀린 자리에 결속하는 것보다 낫다.**
        #   0 = 검사 끔(예전 동작). 기본 3초 — 10fps 발행이라 넉넉하다.
        try:
            lim = float(self.get_parameter('image_max_age_sec').value)
        except Exception:
            lim = 0.0
        if lim > 0:
            now = time.time()
            for nm, t in (('컬러', self.t_color), ('depth', self.t_depth)):
                age = now - t
                if t <= 0 or age > lim:
                    return (f'{nm} 영상이 묵었다 ({age:.1f}초 > {lim:.0f}초) — '
                            f'카메라가 끊겼다. 묵은 사진으로 검출하지 않는다')
        return None

    def _merge(self, raw):
        """merge_px 안의 검출을 한 점으로 합친다. 좌표는 평균, 라벨은 최고 신뢰도."""
        groups = []
        for u, v, name, conf in raw:
            for gp in groups:
                if abs(gp['u'] - u) <= self.merge_px and abs(gp['v'] - v) <= self.merge_px:
                    gp['pts'].append((u, v))
                    if conf > gp['conf']:
                        gp['conf'], gp['name'] = conf, name
                    gp['u'] = sum(p[0] for p in gp['pts']) / len(gp['pts'])
                    gp['v'] = sum(p[1] for p in gp['pts']) / len(gp['pts'])
                    break
            else:
                groups.append(dict(u=u, v=v, pts=[(u, v)], conf=conf, name=name))
        return [(g['u'], g['v'], g['name'], g['conf']) for g in groups]

    def _status(self, msg):
        self.status_pub.publish(String(data=msg))
        if msg != getattr(self, '_last_status', None):
            self._last_status = msg
            self.get_logger().info(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CrossingDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
