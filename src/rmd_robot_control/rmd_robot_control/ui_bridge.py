"""웹 UI 브릿지 — 브라우저에서 호밍·미션을 돌리고 상태를 본다.

왜 웹인가 (2026-10-07): 리허설에서 터미널에 `ros2 topic pub --once ...` 를 치는
것은 느리고 틀리기 쉽다. 특히 **멈춰야 할 때** 긴 명령을 치는 것이 위험하다.

왜 DDS 직결이 아닌가: ROS 2 기본 탐색은 **멀티캐스트**다. 공유기·AP 를 거치면
멀티캐스트를 막거나 흘리지 않는 경우가 흔해 "같은 네트워크인데 토픽이 안 보인다"
가 된다. 리허설 당일에 그걸 디버깅하게 된다. HTTP 는 유니캐스트라 라우터만
통과하면 되고, 노트북에 ROS 2 를 깔 필요도 없다.

왜 2차년도 체인을 안 쓰나: `zenoh_client` 는 `/mission/command`(String) 를 쓰는데
3차년도는 `/mission/start`·`/mission/abort`(Empty) 와 `/homing_cmd`(String) 다.
그대로 띄우면 **명령이 아무 데도 안 닿는다.**

⚠⚠ **이 UI 의 정지를 1차 수단으로 삼지 말 것.** 가장 빠르고 확실한 정지는
  **리모콘 비상정지**다. 여기는 브라우저→와이파이→HTTP→ROS 를 거치므로 그만큼
  느리고, 통신이 끊기면 눌러도 안 간다. 보조 수단이다.

⚠ 호밍은 **자동으로 돌지 않는다.** 사람이 눌러야 한다 — 되살아난 즉시 자동으로
  돌면 아무도 시키지 않았는데 장비가 움직이고, `respawn` 과 겹치면 크래시 루프가
  재호밍 루프가 된다 (런치 주석 참고).

규격은 `docs/guides/UI_INTERFACE.md` 에 있다. 태블릿 UI 확장안(v2)은
`~/ros2_ws/docs/UI_API_v2_20261203.md`.

  GET  /            UI 페이지 (같이 들어 있다)
  GET  /state       상태 JSON 한 덩어리
  POST /cmd/homing  전체 호밍
  POST /cmd/mission 미션 시작
  POST /cmd/stop    정지 (세 토픽 동시)
  POST /cmd/path/line | /cmd/path/rect     경로 선택 (직선 왕복 / 사각형)
  POST /cmd/repeat/on | /cmd/repeat/off    반복 켜고 끄기

## v2 (2026-12-03) — 태블릿 UI 용. **전부 파라미터로 켠다 (기본 꺼짐)**

기본값으로 띄우면 위 v1 과 똑같이 돈다. 달라지는 것은 응답에 `reason` 이 붙고
`/state` 에 필드가 늘어나는 것뿐이다 (둘 다 덧붙이기라 기존 페이지는 그대로 된다).

  authority_gate  리모콘 S20(Auto) 일 때만 UI 조작을 받는다. S19(Manual)·중립·
                  리모콘 두절이면 **모니터링만** (사용자 결정 2026-12-03).
                  정지·rosbag·GET 은 언제나 받는다.
  stop_on_manual  (gate 켠 상태에서) S20 → S19/두절로 바뀌면 정지를 쏜다
  allow_cmd_cidrs 조작 POST 를 받을 출발지. 비면 전부 (현행). Tailscale 원격은
                  보기 전용으로 두려면 ['192.168.0.0/24', '127.0.0.1/32']
  cmd_lock        먼저 조작한 클라이언트(X-Client-Id)만 조작. /state 폴링이
                  lock_timeout_sec 끊기면 풀린다 — 태블릿 두 대가 동시에 쏘지 않게
  stop_extended   정지를 `/autonomy/cmd stop`·`/plan/abort`·`/drive/abort`·
                  `/tying/abort` 까지 넓힌다
  v2_cmds         새 조작 엔드포인트 (아래)

  POST /cmd/mission        {"mode":"fence"|"vision"} → /autonomy/cmd start (v2_cmds)
  POST /cmd/area/<c>       c = corner|done|clear|reload|show → /work_area/cmd
  POST /cmd/homing/yaw_declare {"pose":1}  → /stage/yaw_declare
  POST /cmd/stage/jog      {"axis":"x","mm":10}  현재+Δ 를 limit 안으로 → /stage/goal
  POST /cmd/drive/jog      {"mm":100}    → /drive/step
  POST /cmd/lateral/jog    {"turns":1}   → /lateral/step
  POST /cmd/gun_enabled    {"value":false} → tying_sequence 파라미터
  POST /cmd/rosbag/start   {"preset":"state"|"work"|"all"} ,  /cmd/rosbag/stop
  POST /cmd/stop_after     {"on":true}  지금 단계 끝나고 멈춤 (navigator ui_ext)
  POST /cmd/resume         멈춘 단계 다음부터 / 중단된 단계부터 다시
  POST /cmd/confirm_mode   {"on":true}  검출 확인 (tying_planner plan_only)
  POST /cmd/plan/execute | /cmd/plan/skip | /cmd/plan/redetect
  POST /cmd/plan/exclude   {"idx":[3,5]}  확인 단계에서 뺄 검출 번호 (tying_planner ui_ext)
  POST /cmd/path/select    {"name":"시연"}  UI 로 저장한 경로 고르기
  GET  /v2                 태블릿 UI (ui_page_v2.html)
  POST /cmd/path/custom    {"name":"시연","waypoints":[[x,y,결속],…]} mm, x 전진·y 좌측
  GET  /paths
  GET  /map                작업도 — 경로 모드: 웨이포인트·진행·자리별 결속 결과 / 자율: 최신 격자 지도
  GET  /missions , /missions/<id> , /missions/<id>/file?p=<상대경로>
  GET  /bags
  GET  /img/<name>.jpg     img_topics 에 등록한 영상(Image·CompressedImage)의 최신 프레임.
                           img_always 밖은 **요청이 있을 때만 구독**하고 img_idle_sec 동안
                           안 보면 끊는다 — ZED 원본(수 MB/프레임)을 늘 받으면 CPU 를 먹는다

사용
  ros2 run rmd_robot_control ui_bridge
  브라우저에서  http://<젯슨IP>:8080
"""

import gzip
import ipaddress
import json
import math
import os
import re
import shutil
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point
from std_msgs.msg import Bool, Empty, Float32, Int32, String

try:
    from rmd_robot_control.track_fusion import fuse_track
except ImportError:          # 모듈이 없으면 융합만 빠진다
    fuse_track = None

HERE = os.path.dirname(os.path.abspath(__file__))
PAGE_FILE = os.path.join(HERE, 'ui_page.html')
PAGE_V2 = os.path.join(HERE, 'ui_page_v2.html')     # 태블릿 UI (GET /v2)

# /state 에 그대로 싣는 JSON 상태 토픽 (v1 4개 + v2)
STATUS_TOPICS = (
    ('homing', '/homing_status'),
    ('mission', '/mission/status'),
    ('stage', '/stage/status'),
    ('drive', '/drive/status'),
    # v2 — 구독만 한다. 안 떠 있는 노드는 그냥 비어 있다
    ('plan', '/plan/status'),
    ('tying', '/tying/status'),
    ('autonomy', '/autonomy/status'),
    ('work_area', '/work_area/status'),
    ('deck_edge', '/deck_edge/status'),
    ('obstacle', '/obstacle_status'),
    ('marvelmind', '/marvelmind/status'),
    ('z_watchdog', '/z_watchdog/status'),
    ('detector', '/rebar/detector_status'),
    ('control_mode', '/control_mode'),
    ('lateral', '/lateral/state'),
)

# rosbag 프리셋. 카메라 토픽 이름은 장비마다 달라 파라미터로 덧붙인다
BAG_STATE = [t for _, t in STATUS_TOPICS] + [
    '/safety/state', '/remote_control', '/rebar/crossings', '/rebar/grid_info',
    '/marvelmind/pose', '/cmd_vel', '/drive/step', '/lateral/step',
    '/stage/goal', '/tying/goal', '/tying/goal_pose',
    '/mission/start', '/mission/abort', '/homing_cmd',
    # 실내측위 원시값 — 비컨↔작업 좌표 정렬(짧은 ㅁ 주행)을 백 하나로 풀 수 있게 (2026-12-03)
    '/hedgehog_pos_ang', '/beacons_pos_addressed',
    '/uwb/pose', '/uwb/state',            # UWB(DWM1001) — 2026-12-18
]

# S19 에서도(=모니터링만일 때도) 받는 명령. 장비를 움직이지 않는 것만
ALWAYS_OK = ('stop', 'rosbag/start', 'rosbag/stop')

try:
    from rmd_robot_control.lateral_axes import MM_PER_TURN
except Exception:                     # 패키지 밖에서 시험할 때
    MM_PER_TURN = 50.0

JOG_LIMIT = {'stage_mm': 50.0, 'drive_mm': 500.0, 'lateral_turns': 2}


class Reject(Exception):
    """사람에게 보여줄 거절 사유. HTTP 코드와 같이 올린다."""

    def __init__(self, reason, code=409):
        super().__init__(reason)
        self.reason, self.code = reason, code


class Bridge(Node):
    """상태를 모아 두고 명령을 쏜다. 웹 스레드가 `snapshot()` 을 읽는다."""

    def __init__(self):
        super().__init__('ui_bridge')
        dp = self.declare_parameter
        dp('port', 8080)
        # ---- v2 (전부 기본 꺼짐) ----
        dp('authority_gate', False)
        dp('stop_on_manual', False)
        dp('remote_timeout_sec', 1.0)
        # [2026-12-03 리허설] 리모콘 **수신 두절**(신호 공백)은 스위치를 실제로 바꾼 것과 다르다.
        #   리허설 중 0.5~6초 공백이 수백 번 있었고, 그중 하나가 미션을 끊었다. 0 보다 크면
        #   두절이 이 시간 넘게 이어질 때만 정지한다 (그 사이 미션은 계속). S19·중립으로 **바꾼**
        #   것은 지금처럼 즉시 정지. 0 = 옛 동작 (두절도 즉시 정지).
        dp('remote_loss_grace_sec', 0.0)
        dp('allow_cmd_cidrs', [''])          # [''] = 제한 없음 (빈 배열 파라미터는 타입을 못 정한다)
        dp('cmd_lock', False)
        dp('lock_timeout_sec', 10.0)
        dp('stop_extended', False)
        dp('v2_cmds', False)
        # 비컨 직사각형 작업영역 — [원점, X축, Y축] 비컨 주소 (2026-12-18)
        dp('mm_area_beacons', [52, 9, 25])
        dp('uwb_area_anchors', ['3202', '27CC', '1057'])
        dp('beacon_source', 'auto')         # 화면 기본 선택: auto|marvelmind|uwb
        # [2026-12-20] 리포트 '작업 위치' 를 엔코더(미션 단계)+정지 중 비컨 중앙값으로 융합. track_fusion.py
        dp('track_fusion', False)
        dp('missions_root', '')              # '' = ~/ros2_ws/src/rebar_control/data/missions
        dp('bags_root', '')                  # '' = ~/ros2_ws/bags
        dp('bag_min_free_gb', 20.0)
        dp('bag_split_sec', 300)
        dp('bag_topics_work', ['/rebar/detection_image'])
        dp('bag_topics_all', [''])
        # '원본' 프리셋 (2026-12-03): 상태 + 이 목록만 (작업·전체 목록과 별개). 원본 영상은 분당 수 GB 라
        #   bag_raw_max_sec 가 지나면 **스스로 멈춘다** — 켜 놓고 잊으면 디스크가 찬다.
        dp('bag_topics_raw', [''])
        dp('bag_raw_max_sec', 300)
        dp('img_topics', ['detection:/rebar/detection_image'])
        dp('img_always', ['detection'])      # 늘 구독 (검출 때만 오는 영상은 놓치면 안 된다)
        dp('img_idle_sec', 10.0)
        # ⚠ [2026-12-03] **LTE 라우터 원격 접속 대비.** 작업 카메라 원본 JPEG 은 205KB 라
        #   모니터링 탭 하나가 시간당 1.7GB 를 쓴다. 긴 변 img_max_side 로 줄여 다시 굽는다
        #   (원본이 img_passthrough_kb 보다 작으면 그대로 넘긴다).
        dp('img_quality', 70)
        # 검출 영상 후처리: 검출 작업영역 밖을 회색으로 (2026-12-03 사용자 요청).
        #   다각형은 crossing_detector 의 detect_roi_poly 를 **살아 있는 노드에서** 읽고
        #   (60초 캐시), 못 읽으면 아래 기본값을 쓴다. 좌표는 원본 컬러 영상 px.
        dp('det_roi_poly', [330, 30, 990, 30, 1180, 640, 110, 640])
        dp('det_roi_dim', True)
        # 빠진 검출(플래너가 뺀 점)을 회색 원으로 덮는다. 카메라 mm → px 는 컬러 내부 파라미터로
        dp('det_mark_rejected', True)
        dp('det_camera_info', '/camera/color/camera_info')
        dp('img_passthrough_kb', 60)
        # 이 대역 밖에서 온 화면은 `/state.remote_client=true` → 페이지가 절약 모드로 시작한다
        dp('lan_cidrs', ['192.168.0.0/24', '127.0.0.0/8'])
        dp('img_max_side', 640)
        dp('ui_paths_dir', '')               # '' = ~/ros2_ws/src/rebar_control/data/ui_paths
        dp('autonomy_log_dir', '')           # '' = ~/rebar_runs (drive_autonomy_node run_log_dir)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.port = int(g('port'))
        self.gate = bool(g('authority_gate'))
        self.stop_on_manual = bool(g('stop_on_manual'))
        self.remote_timeout = float(g('remote_timeout_sec'))
        self.loss_grace = float(g('remote_loss_grace_sec'))
        self._loss_t = None
        self.cidrs = []
        for c in g('allow_cmd_cidrs') or []:
            if c:
                try:
                    self.cidrs.append(ipaddress.ip_network(c, strict=False))
                except ValueError:
                    self.get_logger().error(f'allow_cmd_cidrs 값이 틀렸다: {c!r} — 무시')
        self.lock_on = bool(g('cmd_lock'))
        self.lock_timeout = float(g('lock_timeout_sec'))
        self.stop_ext = bool(g('stop_extended'))
        self.v2 = bool(g('v2_cmds'))
        self.missions_root = os.path.expanduser(
            g('missions_root') or '~/ros2_ws/src/rebar_control/data/missions')
        self.bags_root = os.path.expanduser(g('bags_root') or '~/ros2_ws/bags')
        self.bag_min_free = float(g('bag_min_free_gb'))
        self.bag_split = int(g('bag_split_sec'))
        self.bag_work = [t for t in g('bag_topics_work') or [] if t]
        self.bag_all = [t for t in g('bag_topics_all') or [] if t]
        self.bag_raw = [t for t in g('bag_topics_raw') or [] if t]
        self.bag_raw_max = float(g('bag_raw_max_sec'))
        self.img_max = int(g('img_max_side'))
        self.img_q = int(g('img_quality'))
        self.det_poly_default = [int(v) for v in g('det_roi_poly') or []]
        self.det_dim = bool(g('det_roi_dim'))
        self._det_poly = (None, 0.0)   # (다각형, 읽은 시각)
        self.det_mark = bool(g('det_mark_rejected'))
        self._K = None                 # (fx, fy, cx, cy, width)
        try:
            from sensor_msgs.msg import CameraInfo
            self.create_subscription(
                CameraInfo, str(g('det_camera_info')),
                lambda m: setattr(self, '_K', (m.k[0], m.k[4], m.k[2], m.k[5], m.width)), 1)
        except ImportError:
            pass
        self.img_pass = float(g('img_passthrough_kb')) * 1024
        self.lan = []
        for c in g('lan_cidrs') or []:
            try:
                self.lan.append(ipaddress.ip_network(c, strict=False))
            except ValueError:
                pass
        self.auto_dir = os.path.expanduser(g('autonomy_log_dir') or '~/rebar_runs')
        # 작업도: 결속 한 자리가 끝날 때마다 (미션 단계 번호 → 점별 결과) 를 쌓는다
        self._ties = {}
        self._reach = None           # (Reach, 모델 파일 mtime) — 카메라 mm → 정준(1번 자세 스테이지) mm
        self._tie_run = None         # 지금 미션을 가리는 표식 (시작 시각)
        self._plan_prev = None
        self._mission_prev = None
        self.paths_dir = os.path.expanduser(
            g('ui_paths_dir') or '~/ros2_ws/src/rebar_control/data/ui_paths')

        self._raw = {}
        self._seen = {}            # 토픽별 마지막 수신 시각
        self.estop = None
        self.safety = None         # estop 외에 막는 조건까지 — _on_safety 참고
        self.estop_t = 0.0
        self.remote = None         # (s19, s20, 수신시각)
        self._was_auto = False
        self.lock = None           # (client_id, 마지막 시각)
        self._lk = threading.Lock()
        self.bag = None            # {'proc', 'name', 'preset', 't0', 'path'}
        self._imgs = {}            # name -> 최신 Image 메시지
        self._jpg = {}             # name -> (stamp, bytes)
        self._cpu_prev = None
        self._sys = {}

        self.homing_pub = self.create_publisher(String, '/homing_cmd', 10)
        self.mission_pub = self.create_publisher(Empty, '/mission/start', 10)
        self.abort_pub = self.create_publisher(Empty, '/mission/abort', 10)
        self.stage_stop = self.create_publisher(Empty, '/stage/stop', 10)
        # ⚠ 경로·반복은 **navigator 가 이름으로 받는다** (파라미터 서비스 아님).
        #   UI 에서 파라미터 서비스를 부르면 타임아웃·블로킹을 또 다뤄야 한다.
        self.path_pub = self.create_publisher(String, '/mission/path', 10)
        self.repeat_pub = self.create_publisher(Bool, '/mission/repeat', 10)
        # v2 — 발행자는 만들어 두기만 한다. 쏘는 것은 v2_cmds·stop_extended 가 켜졌을 때뿐
        self.autonomy_pub = self.create_publisher(String, '/autonomy/cmd', 10)
        self.plan_abort = self.create_publisher(Empty, '/plan/abort', 10)
        self.drive_abort = self.create_publisher(Empty, '/drive/abort', 10)
        self.tying_abort = self.create_publisher(Empty, '/tying/abort', 10)
        self.wa_pub = self.create_publisher(String, '/work_area/cmd', 10)
        self.declare_pub = self.create_publisher(Int32, '/stage/yaw_declare', 10)
        self.goal_pub = self.create_publisher(Point, '/stage/goal', 10)
        self.drive_pub = self.create_publisher(Float32, '/drive/step', 10)
        self.lateral_pub = self.create_publisher(Int32, '/lateral/step', 10)
        self.stop_after_pub = self.create_publisher(Bool, '/mission/stop_after', 10)
        self.resume_pub = self.create_publisher(Empty, '/mission/resume', 10)
        self.plan_exec = self.create_publisher(Empty, '/plan/execute', 10)
        self.plan_start = self.create_publisher(Empty, '/plan/start', 10)
        self.plan_excl = self.create_publisher(String, '/plan/exclude', 10)
        self.plan_skip = self.create_publisher(Empty, '/plan/skip', 10)
        self._param_cli = {}

        for key, topic in STATUS_TOPICS:
            self.create_subscription(
                String, topic,
                (lambda k: (lambda m: self._set(k, m.data)))(key), 10)
        try:
            from rebar_base_interfaces.msg import SafetyState
            self.create_subscription(SafetyState, '/safety/state',
                                     self._on_safety, 1)
        except ImportError:
            self.get_logger().warning(
                'SafetyState 를 못 불러왔다 — 비상정지 표시가 빠진다')
        try:
            from rebar_base_interfaces.msg import RemoteControl
            self.create_subscription(RemoteControl, '/remote_control',
                                     self._on_remote, 10)
        except ImportError:
            self.get_logger().warning(
                'RemoteControl 을 못 불러왔다 — 권한(S19/S20) 판정을 못 한다'
                + (' → authority_gate 가 켜져 있어 UI 조작이 전부 막힌다' if self.gate else ''))
        self._img_specs = {}         # 이름 -> 토픽
        for spec in g('img_topics') or []:
            if ':' in spec:
                name, topic = spec.split(':', 1)
                self._img_specs[name.strip()] = topic.strip()
        self._img_always = set(g('img_always') or []) & set(self._img_specs)
        self._img_idle = float(g('img_idle_sec'))
        self._img_subs = {}          # 이름 -> 구독
        self._img_t = {}             # 이름 -> 마지막 수신 시각
        self._img_want = {}          # 이름 -> 마지막 요청 시각 (HTTP 스레드가 적는다)
        # Marvelmind — 고정 비컨 좌표와 hedge 원시 위치 (비컨 맵 프레임, m). 2026-12-03
        self._beacons = {}            # 주소 -> (x, y, z, 받은 시각)
        self._hedge = None            # dict
        self._hedge_trail = []        # 최근 유효 위치 (작업영역 탭 궤적)
        try:
            from marvelmind_ros2_msgs.msg import BeaconPositionAddressed, HedgePositionAngle
            self.create_subscription(BeaconPositionAddressed, '/beacons_pos_addressed',
                                     self._on_beacon, 10)
            self.create_subscription(HedgePositionAngle, '/hedgehog_pos_ang', self._on_hedge, 10)
        except ImportError:
            self.get_logger().warning('marvelmind_ros2_msgs 를 못 불러왔다 — 비컨 표시가 빠진다')
        # UWB(DWM1001) — uwb_bridge 가 내는 상태 한 덩어리 (UWB 좌표, m). 2026-12-18
        self._uwb = None              # 마지막 /uwb/state (dict) + 't'
        self._uwb_trail = []
        self._mm_area = [int(v) for v in g('mm_area_beacons')]
        self._uwb_area = [str(v).upper() for v in g('uwb_area_anchors')]
        self._bsrc = str(g('beacon_source') or 'auto')
        self._fuse_on = bool(g('track_fusion'))
        self.create_subscription(String, '/uwb/state', self._on_uwb, 10)
        # 비컨 궤적을 1초마다 파일에 남긴다 — 리포트가 미션 구간만 잘라 그린다.
        #   화면 궤적은 2분치뿐이고 rosbag 은 늘 켜져 있지 않아서 따로 둔다. 하루 한 파일.
        self._trk_dir = os.path.join(os.path.dirname(self.missions_root), 'beacon_track')
        self._trk_f = None            # (날짜, 파일)
        self._trk_area = None         # 마지막으로 적은 사각 (바뀔 때만 다시 적는다)
        self.create_timer(1.0, self._trk_tick)
        self._deck_on = None          # safety_node use_deck_edge (10초마다 묻는다)
        # 주행 카메라 (ZED 전·후방) 켜기·끄기 — 2026-12-03. 데크끝 판정(deck_edge)이 ZED 영상을
        #   받을 때 CPU 7코어를 쓴다. 시연에서는 꺼서 여유를 둔다. 켜기는 브리지가
        #   `ros2 launch rebar_vision zed_dual.launch.py` 를 띄운다 (서비스 재시작 불필요).
        self._zed_on = None
        self._zed_q = 0.0
        self._zed_proc = None
        self._deck_q = 0.0
        # ⚠ [2026-12-03] 'file:<경로>' 도 받는다. 3차년도 crossing_detector 는 검출 영상을
        #   **토픽으로 내지 않고** debug_png 파일로 덮어쓴다 (`/rebar/detection_image` 는
        #   2차년도 rebar_detection_node 것이라 발행자가 0 이었다 — 화면이 비어 있었다).
        for n in self._img_always:
            if not self._img_specs[n].startswith('file:'):
                self._img_sub(n)

        self.create_timer(0.2, self._tick)
        self.get_logger().info(
            f'v2 설정 — authority_gate={self.gate} stop_on_manual={self.stop_on_manual} '
            f'allow_cmd_cidrs={[str(c) for c in self.cidrs] or "제한 없음"} '
            f'cmd_lock={self.lock_on} stop_extended={self.stop_ext} v2_cmds={self.v2}')

    # ---- 상태 -----------------------------------------------------------
    def _set(self, key, raw):
        try:
            self._raw[key] = json.loads(raw)
            if key in ('plan', 'mission'):
                self._track_ties(key)
        except ValueError:
            # v1 4개는 JSON 이 깨지면 버리고 옛 값을 둔다. v2 의 평문 상태(`/lateral/state`
            # 등)는 글자 그대로 싣는다 — 버리면 "노드가 죽었다" 로 보인다
            if key in ('homing', 'mission', 'stage', 'drive'):
                return
            self._raw[key] = {'text': raw}
        self._seen[key] = time.time()

    def _track_ties(self, key):
        """작업도용. 미션이 새로 시작되면 비우고, 결속 한 자리가 done 이 되면 결과를 적는다."""
        m = self._raw.get('mission') or {}
        if key == 'mission':
            ph = m.get('phase')
            # 새 미션 = idle/done/failed → run 이면서 첫 단계. (paused·이어서 시작은 이어 쓴다)
            if ph == 'run' and self._mission_prev in (None, 'idle', 'done', 'failed') \
                    and (m.get('current') in (0, None)) and not m.get('laps'):
                self._ties, self._tie_run = {}, time.time()
            self._mission_prev = ph
            return
        p = self._raw.get('plan') or {}
        ph = p.get('phase')
        if ph == 'done' and self._plan_prev in ('run', 'park'):
            pts = p.get('points') or []
            cnt = {}
            for q in pts:
                st = q.get('state') or ''
                k = ('done' if st == '완료' else 'excluded' if st.startswith('제외')
                     else 'skipped' if st.startswith('건너뜀') else 'failed')
                cnt[k] = cnt.get(k, 0) + 1
            step = m.get('current') if m.get('phase') in ('run', 'paused') else None
            # 겹침 주행으로 미션이 먼저 다음 단계로 넘어가 있을 수 있다 — 직전 tie 단계를 찾는다
            steps = m.get('steps') or []
            if step is not None:
                for i in range(step, -1, -1):
                    if i < len(steps) and steps[i].get('step') == 'tie':
                        step = i
                        break
            self._ties[str(step)] = {'t': round(time.time(), 1), 'n': len(pts), **cnt,
                                     'rejected': len(p.get('rejected') or []),
                                     'lap': m.get('laps', 0),
                                     'pts': self._crossings(pts, p.get('rejected') or [])}
        self._plan_prev = ph

    def _canon(self):
        """`coverage_reach.Reach` — 자율 지도와 **같은 변환**을 쓴다. 캘리 파일이 바뀌면 다시 읽는다."""
        try:
            from rmd_robot_control.coverage_reach import Reach, _find_root
            root = os.environ.get('REBAR_ROOT') or _find_root(HERE)
            f = f'{root}/data/calibration/stage_camera.yaml'
            mt = os.path.getmtime(f)
            if self._reach is None or self._reach[1] != mt:
                self._reach = (Reach.from_files(), mt)
            return self._reach[0]
        except Exception as e:
            self.get_logger().warning(f'교차점 좌표 변환을 못 만든다 — {e!r}', throttle_duration_sec=300.0)
            return None

    def _ref(self, R):
        """작업도 기준점 = **결속 가능 영역(스테이지 도달 범위)의 가운데**.
        카메라는 앞쪽에 달려 뒤를 보므로 광축 아래 점은 결속 영역 중심보다 ~110mm 앞이다.
        로봇(=웨이포인트)을 결속 영역 중심에 두면 로봇 상자 안에 결속 영역이 들어온다."""
        bb = R.bbox()
        return 0.5 * (bb[0] + bb[1]), 0.5 * (bb[2] + bb[3])

    def reach_box(self):
        """기준점 기준 결속 가능 영역 [dU 최소, 최대, dV 최소, 최대] (U 전진, V 우측)."""
        R = self._canon()
        if R is None:
            return None
        bb = R.bbox()
        u0, v0 = self._ref(R)
        return [round(bb[0] - u0), round(bb[1] - u0), round(bb[2] - v0), round(bb[3] - v0)]

    def _crossings(self, pts, rejected):
        """한 자리의 검출 교차점을 **결속 영역 중심 기준 바닥 mm** (dU 전진, dV 우측) 로.

        좌표 방향 확인 (2026-12-03): 작업영역 카메라는 앞쪽에 달려 **뒤를 본다.** 영상
        아래(cam y+) = 카메라에 가까움 = 앞쪽 → 정준 U 가 커진다 (U+ = 전진, 스테이지 X).
        영상 오른쪽(cam x+) = 뒤를 보는 카메라의 오른쪽 = 로봇 왼쪽 → V 가 작아진다
        (V+ = 로봇 오른쪽). 그래서 작업도(y = 좌측)에는 y = −dV 로 그린다.

        정준 좌표는 1번 자세 스테이지 mm 라 로봇에 고정된 평면 좌표다 (coverage_map 머리말).
        카메라 광축 아래 점을 0 으로 두어 웨이포인트에 겹쳐 그린다 — 절대 위치는 카메라
        장착 오프셋만큼 일정하게 밀려 있지만, 자리 사이·점 사이의 상대 위치는 맞다."""
        R = self._canon()
        if R is None:
            return []
        u0, v0 = self._ref(R)
        out = []
        for q in pts:
            c = q.get('cam_mm')
            if not c:
                continue
            u, v = R.canon_of_cam(float(c[0]), float(c[1]))
            st = q.get('state') or ''
            k = ('done' if st == '완료' else 'excluded' if st.startswith('제외')
                 else 'skipped' if st.startswith('건너뜀') else 'failed')
            out.append([round(u - u0, 1), round(v - v0, 1), k, st[:60]])
        for q in rejected:
            c = q.get('cam_mm')
            if not c:
                continue
            u, v = R.canon_of_cam(float(c[0]), float(c[1]))
            why = q.get('why') or ''
            k = ('unreach' if '도달' in why else 'lowconf' if '신뢰도' in why
                 else 'depth' if '깊이' in why else 'dup')
            out.append([round(u - u0, 1), round(v - v0, 1), k, why[:60]])
        return out

    def _on_safety(self, msg):
        # ⚠⚠ **estop 만 보면 안 된다.** 2026-10-07 에 STOP 스위치가 눌린 채로
        #   화면이 "비상정지 해제" 를 띄웠고, [전체 호밍] 을 눌러도 중재기가
        #   조용히 거절했다 — 눌렀는데 아무 일도 안 일어나고 이유가 화면에
        #   없었다. 막는 조건을 **전부** 넘긴다.
        self.estop = bool(msg.estop)
        self.safety = {
            'estop': bool(msg.estop),
            'stop_switch': bool(getattr(msg, 'stop_switch', False)),
            'inputs_stale': bool(getattr(msg, 'inputs_stale', False)),
            'blocked_axes': list(getattr(msg, 'blocked_axes', [])),
            'reason': str(getattr(msg, 'reason', '')),
        }
        self.estop_t = time.time()

    def _on_remote(self, msg):
        # switch_s10 = S19 (2차년도 필드명). remote_teleop_node 와 같은 해석
        self.remote = (bool(msg.switch_s10), bool(msg.switch_s20), time.time())

    def authority(self):
        """리모콘 모드 → UI 가 조작할 수 있는가. 이유 문장까지 만든다."""
        r = self.remote
        age = None if r is None else round(time.time() - r[2], 2)
        if r is None or age > self.remote_timeout:
            mode, why = 'none', '리모콘 신호 없음 — 모니터링만'
        elif r[0] and not r[1]:
            mode, why = 'manual', '리모콘이 Manual(S19) — UI 조작은 S20 에서'
        elif r[1] and not r[0]:
            mode, why = 'auto', ''
        else:
            mode, why = 'none', '리모콘 모드 스위치 중립 — 모니터링만'
        can = (mode == 'auto') if self.gate else True
        return {'remote': mode, 's19': None if r is None else r[0],
                's20': None if r is None else r[1], 'age': age,
                'gate': self.gate, 'ui_can_command': can,
                'reason': '' if can else why}

    def _busy(self):
        """장비가 스스로 움직이는 중인가 — 조그를 막는 데 쓴다."""
        m = self._raw.get('mission') or {}
        h = self._raw.get('homing') or {}
        a = self._raw.get('autonomy') or {}
        if m.get('phase') == 'run':
            return '미션 진행 중'
        if h.get('state') not in (None, 'idle', 'done', 'failed'):
            return '호밍 중'
        if a.get('state') not in (None, 'idle', 'IDLE', 'done', 'stopped'):
            return '자율 주행 중'
        return ''

    def _tick(self):
        # S20 → S19/두절: 조작자가 "내가 잡겠다" 고 넘긴 것이다. 미션을 계속 두면
        # 리모콘 스틱은 mode_arbiter 에 막히고 미션은 권한을 기다리며 서 있게 된다
        au = self.authority()
        auto = au['remote'] == 'auto'
        lost = self.remote is None or (au['age'] is not None and au['age'] > self.remote_timeout)
        if lost and self._was_auto and self.loss_grace > 0:
            # 두절 — 유예 동안은 Auto 로 본다 (미션 계속). 넘기면 아래에서 정지한다.
            if self._loss_t is None:
                self._loss_t = time.time()
                self.get_logger().warning(
                    f'리모콘 수신 두절 — {self.loss_grace:.0f}초 안에 돌아오면 계속한다')
            if time.time() - self._loss_t < self.loss_grace:
                return self._tick_rest()
        elif not lost and self._loss_t is not None:
            self.get_logger().info(
                f'리모콘 수신 회복 ({time.time() - self._loss_t:.1f}초 두절) — 계속')
            self._loss_t = None
        if self.gate and self.stop_on_manual and self._was_auto and not auto and self._busy():
            self.get_logger().warning(
                f"리모콘 {'수신 두절 ' + format(self.loss_grace, '.0f') + '초 초과' if lost else '이 Auto 에서 벗어났다'} — 정지")
            self._stop()
        self._was_auto = auto
        if auto:
            self._loss_t = None
        self._tick_rest()

    def _tick_rest(self):
        if self.bag and self.bag.get('limit') and time.time() - self.bag['t0'] > self.bag['limit']:
            self.get_logger().warning(
                f"원본 기록 {self.bag['limit']:.0f}초 제한 — 자동 정지 ({self.bag['name']})")
            try:
                self._bag_stop()
            except Reject:
                pass
        if self.bag and self.bag['proc'].poll() is not None:
            self.get_logger().error(
                f"rosbag 이 스스로 끝났다 (코드 {self.bag['proc'].returncode}) — {self.bag['name']}")
            self.bag = None
        self._poll_deck_flag()
        if time.time() - self._zed_q > 3.0:
            self._zed_q = time.time()
            self._zed_on = bool(self._zed_pids())
        try:
            self._img_manage()
        except Exception as e:
            self.get_logger().warning(f'영상 구독 관리 실패 — {e!r}', throttle_duration_sec=60.0)
        try:
            self._sys_poll()
        except Exception as e:        # 시스템 수치 때문에 브릿지가 죽으면 안 된다
            self.get_logger().warning(f'시스템 수치 읽기 실패 — {e!r}', throttle_duration_sec=60.0)

    # ---- 영상 구독 (구독 생성·해제는 실행기 스레드에서만 한다) -------------------
    def _img_sub(self, name):
        try:
            from sensor_msgs.msg import CompressedImage, Image
        except ImportError:
            return
        topic = self._img_specs[name]
        typ = CompressedImage if topic.endswith('/compressed') else Image
        self._img_subs[name] = self.create_subscription(
            typ, topic, lambda m, n=name: self._on_img(n, m), qos_profile_sensor_data)
        self.get_logger().info(f'영상 구독 시작 {name} ← {topic}')

    def _on_img(self, name, msg):
        self._imgs[name] = msg
        self._img_t[name] = time.time()

    def _img_manage(self):
        now = time.time()
        for n, t in list(self._img_want.items()):
            if self._img_specs.get(n, '').startswith('file:'):
                continue
            if n not in self._img_subs and now - t < self._img_idle:
                self._img_sub(n)
        for n in list(self._img_subs):
            if n not in self._img_always and now - self._img_want.get(n, 0) > self._img_idle:
                self.destroy_subscription(self._img_subs.pop(n))
                self._imgs.pop(n, None)
                self._jpg.pop(n, None)
                self.get_logger().info(f'영상 구독 해제 {n} (아무도 안 본다)')

    def _on_beacon(self, m):
        self._beacons[int(m.address)] = (round(m.x_m, 3), round(m.y_m, 3), round(m.z_m, 3), time.time())

    def _beacon_now(self):
        """지금 살아 있는 측위 수단 하나. (이름, x, y, 사각 꼭지점) 또는 None. UWB 우선."""
        now = time.time()
        u = self._uwb
        if u and u.get('ok') and u.get('tag') and now - u['t'] < 2:
            an = {str(a['addr']).upper(): a for a in (u.get('anchors') or []) if a.get('x') is not None}
            ar = _rect_area(*[(k, (an[k]['x'], an[k]['y'])) if k in an else None
                              for k in self._uwb_area[:3]], (u['tag']['x'], u['tag']['y']))
            return 'uwb', u['tag']['x'], u['tag']['y'], ar
        h = self._hedge
        if h and h.get('ok') and now - h['t'] < 2:
            bm = self._beacons
            ar = _rect_area(*[(a, bm[a][:2]) if a in bm else None for a in self._mm_area[:3]],
                            (h['x'], h['y']))
            return 'marvelmind', h['x'], h['y'], ar
        return None

    def _trk_tick(self):
        b = self._beacon_now()
        if b is None:
            return
        src, x, y, ar = b
        now = time.time()
        day = time.strftime('%Y%m%d', time.localtime(now))
        try:
            if self._trk_f is None or self._trk_f[0] != day:
                if self._trk_f:
                    self._trk_f[1].close()
                os.makedirs(self._trk_dir, exist_ok=True)
                self._trk_f = (day, open(os.path.join(self._trk_dir, day + '.jsonl'), 'a',
                                         encoding='utf-8', buffering=1))
                self._trk_area = None
            f = self._trk_f[1]
            key = (src, ar and ar['corners'])
            if ar and key != self._trk_area:
                f.write(json.dumps({'t': round(now, 1), 'src': src, 'area': ar['corners']}) + '\n')
                self._trk_area = key
            f.write(json.dumps({'t': round(now, 1), 'src': src, 'x': round(x, 3), 'y': round(y, 3),
                                'in': None if not ar else ar['inside']}) + '\n')
        except OSError as e:
            self.get_logger().warning(f'비컨 궤적을 못 적었다: {e}', throttle_duration_sec=60)

    def _track_between(self, t0, t1, cap=600):
        """[t0, t1] 구간의 비컨 궤적. {src, pts:[[x,y,in]], area, n} 또는 None."""
        if not (t0 and t1) or not os.path.isdir(self._trk_dir):
            return None
        pts, ts, area, src = [], [], None, None
        days = sorted({time.strftime('%Y%m%d', time.localtime(t)) for t in (t0, t1)})
        for day in days:
            p = os.path.join(self._trk_dir, day + '.jsonl')
            if not os.path.isfile(p):
                continue
            with open(p, encoding='utf-8') as f:
                for ln in f:
                    try:
                        d = json.loads(ln)
                    except ValueError:
                        continue
                    if d['t'] > t1 + 5:
                        break
                    if 'area' in d:
                        area = d['area']
                    elif d['t'] >= t0 - 5:
                        pts.append([d['x'], d['y'], d.get('in')])
                        ts.append(d['t'])
                        src = d.get('src')
        if not pts:
            return None
        n = len(pts)
        n_out = sum(1 for q in pts if q[2] is False)
        step = max(1, n // cap)
        return {'src': src, 'area': area, 'n': n, 'n_out': n_out, 'pts': pts[::step] + [pts[-1]],
                '_smp': [(t, q[0], q[1]) for t, q in zip(ts, pts)], '_step': step}

    def _mission_report(self, d, mid, mission, t0, t1):
        """리포트 머리말·자리별 표에 쓸 값. 파일에 있는 것만 센다 — 추정하지 않는다."""
        ms = (mission or {}).get('mission') or {}
        pf = ms.get('path_file') or ''
        name = ms.get('path_name') or (os.path.basename(pf)[:-4] if pf.endswith('.txt') else '')
        rep = {'t0': t0, 't1': t1, 'dur_s': round(t1 - t0, 1) if (t0 and t1) else None,
               'path': (name[3:] if name.startswith('ui_') else name) or None,
               'steps': ms.get('total'), 'laps': ms.get('laps'), 'spots': []}
        tot = {'tie': 0, 'done': 0, 'unreach': 0, 'lowconf': 0, 'dup': 0, 'depth': 0, 'other': 0}
        first = None    # 첫 자리 meta.json 의 미션 상태 — mission.json 에는 경로 이름이 없다
        for c in sorted(x for x in os.listdir(d) if x.startswith('corner_')):
            row = {'corner': c, 't': None, 't_after': None, 'points': None, 'rej': {}}
            try:
                meta = json.load(open(os.path.join(d, c, 'meta.json'), encoding='utf-8'))
                row['t'] = meta.get('t')
                first = first or (meta.get('mission') or {})
            except (OSError, ValueError):
                pass
            try:
                a = json.load(open(os.path.join(d, c, 'after_meta.json'), encoding='utf-8'))
            except (OSError, ValueError):
                a = None
            if a is not None:
                row['t_after'] = a.get('t')
                row['points'] = [{'idx': q.get('idx'), 'pose': q.get('pose'),
                                  'ok': q.get('state') == '완료', 'state': str(q.get('state') or '')[:40]}
                                 for q in (a.get('points') or [])]
                tot['tie'] += len(row['points'])
                tot['done'] += sum(1 for q in row['points'] if q['ok'])
                for q in (a.get('rejected') or []):
                    w = str(q.get('why') or '')
                    k = ('unreach' if '도달 불가' in w else 'lowconf' if '신뢰도' in w
                         else 'dup' if '이미 결속' in w else 'depth' if '깊이' in w else 'other')
                    row['rej'][k] = row['rej'].get(k, 0) + 1
                    tot[k] += 1
            rep['spots'].append(row)
        rep['tot'] = tot
        if first and not rep['path']:
            pf = first.get('path_file') or ''
            name = first.get('path_name') or (os.path.basename(pf)[:-4] if pf.endswith('.txt') else '')
            rep['path'] = (name[3:] if name.startswith('ui_') else name) or None
        st = ms.get('steps') or []
        rep['steps'] = rep['steps'] or (first or {}).get('total') or (len(st) or None)
        rep['steps_done'] = sum(1 for s in st if s.get('state') == '완료') if st else None
        rep['detail'] = ms.get('detail')
        # 서로 다른 교차점 수는 화면이 /missions/<id>/map 의 stats 에서 가져온다 (같은 계산을 두 번 안 한다)
        rep['track'] = trk = self._track_between(t0, t1)
        if trk:
            smp, step = trk.pop('_smp'), trk.pop('_step')
            if self._fuse_on and fuse_track is not None:
                try:
                    evs = []
                    with open(os.path.join(d, 'events.jsonl'), encoding='utf-8') as f:
                        for ln in f:
                            if '"mission"' in ln[:80] or '"drive"' in ln[:80]:
                                try:
                                    evs.append(json.loads(ln))
                                except ValueError:
                                    pass
                    fu = fuse_track(smp, evs, MM_PER_TURN)
                    if fu:
                        fu['pts'] = fu['pts'][::step] + [fu['pts'][-1]]
                        trk['fused'] = fu
                except Exception as e:
                    trk['fused_err'] = f'{type(e).__name__}: {e}'
        return rep

    def _on_uwb(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        now = time.time()
        d['t'] = now
        self._uwb = d
        tg = d.get('tag')
        if d.get('ok') and tg and (not self._uwb_trail or now - self._uwb_trail[-1][2] > 0.5):
            self._uwb_trail.append((tg['x'], tg['y'], now))
            self._uwb_trail = self._uwb_trail[-240:]

    def _on_hedge(self, m):
        ok = not (int(m.flags) & 1)           # 비트0 = 좌표 사용 불가 (marvelmind_bridge 주석)
        now = time.time()
        h = self._hedge or {'n': 0, 'n_bad': 0, 't0': now}
        h.update({'addr': int(m.address), 'x': round(m.x_m, 3), 'y': round(m.y_m, 3),
                  'angle': round(float(m.angle), 1), 'flags': int(m.flags), 'ok': ok, 't': now})
        h['n'] += 1
        h['n_bad'] += 0 if ok else 1
        self._hedge = h
        if ok and (not self._hedge_trail or now - self._hedge_trail[-1][2] > 0.5):
            self._hedge_trail.append((h['x'], h['y'], now))
            self._hedge_trail = self._hedge_trail[-240:]   # 2분

    @staticmethod
    def _zed_pids():
        """ZED 래퍼·state publisher 프로세스 (네임스페이스 /zed_front·/zed_back)."""
        out = []
        for d in os.listdir('/proc'):
            if not d.isdigit():
                continue
            try:
                with open(f'/proc/{d}/cmdline', 'rb') as f:
                    c = f.read().replace(b'\0', b' ')
            except OSError:
                continue
            if b'__ns:=/zed_front' in c or b'__ns:=/zed_back' in c:
                out.append(int(d))
        return out

    def _zed_set(self, on):
        pids = self._zed_pids()
        if on:
            if pids:
                return
            self._zed_proc = subprocess.Popen(
                ['ros2', 'launch', 'rebar_vision', 'zed_dual.launch.py'],
                start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.get_logger().warning('주행 카메라(ZED) 켬 — zed_dual.launch.py')
        else:
            for p in pids:
                try:
                    os.kill(p, signal.SIGINT)
                except ProcessLookupError:
                    pass
            if self._zed_proc and self._zed_proc.poll() is None:
                try:
                    os.killpg(os.getpgid(self._zed_proc.pid), signal.SIGINT)
                except ProcessLookupError:
                    pass
            self._zed_proc = None
            self.get_logger().warning(f'주행 카메라(ZED) 끔 — 프로세스 {len(pids)}개에 SIGINT')
        self._zed_q = 0.0

    def _poll_deck_flag(self):
        """데크끝 차단이 꺼져 있으면 태블릿에 늘 경고한다 (시연 때 끄고 현장에서 잊지 않게).
        타이머 안이라 기다리지 않는다 — 응답은 콜백으로 받는다."""
        if time.time() - self._deck_q < 10.0:
            return
        self._deck_q = time.time()
        try:
            from rcl_interfaces.srv import GetParameters
            cli = self._param_cli.get('safety_node#get')
            if cli is None:
                cli = self._param_cli['safety_node#get'] = self.create_client(
                    GetParameters, '/safety_node/get_parameters')
            if not cli.service_is_ready():
                self._deck_on = None
                return
            fut = cli.call_async(GetParameters.Request(names=['use_deck_edge']))

            def done(f):
                try:
                    v = f.result().values
                    # 파라미터가 없는 옛 safety_node 면 타입 0(NOT_SET) — 항상 켜진 것과 같다
                    self._deck_on = bool(v[0].bool_value) if v and v[0].type == 1 else True
                except Exception:
                    self._deck_on = None
                    return
                self._sync_deck_node()
            fut.add_done_callback(done)
        except Exception:
            self._deck_on = None

    def _sync_deck_node(self):
        """판정 노드 enabled 가 safety 의 use_deck_edge 와 다르면 맞춘다 (기다리지 않는다).
        판정 노드는 respawn 되면 기본값(True)으로 뜨므로, 시연 모드에서 죽었다 살아나도 10초 안에 다시 쉰다."""
        want = self._deck_on
        st = self._raw.get('deck_edge') or {}
        if want is None or 'enabled' not in st or bool(st['enabled']) == want:
            return
        try:
            from rcl_interfaces.srv import SetParameters
            from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
            cli = self._param_cli.get('deck_edge_node')
            if cli is None:
                cli = self._param_cli['deck_edge_node'] = self.create_client(
                    SetParameters, '/deck_edge_node/set_parameters')
            if not cli.service_is_ready():
                return
            cli.call_async(SetParameters.Request(parameters=[Parameter(
                name='enabled', value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=want))]))
            self.get_logger().info(f"데크끝 판정 노드 enabled → {want} (safety 와 맞춤)")
        except Exception as e:
            self.get_logger().warning(f'판정 노드 맞춤 실패: {e}')

    def _sys_poll(self):
        s = {}
        try:
            with open('/proc/stat') as f:
                v = [int(x) for x in f.readline().split()[1:]]
            idle, tot = v[3] + v[4], sum(v)
            if self._cpu_prev:
                di, dt = idle - self._cpu_prev[0], tot - self._cpu_prev[1]
                s['cpu'] = round(100.0 * (1 - di / dt), 1) if dt else None
            self._cpu_prev = (idle, tot)
        except (OSError, ValueError):
            pass
        temps = []
        for i in range(12):
            try:
                with open(f'/sys/class/thermal/thermal_zone{i}/temp', 'rb') as f:
                    temps.append(int(f.read()) / 1000.0)
            except Exception:         # 일부 존은 읽기가 깨진다 (젯슨 실측 2026-12-03) — 건너뛴다
                pass
        if temps:
            s['temp_c'] = round(max(temps), 1)
        for p in ('/sys/devices/gpu.0/load', '/sys/devices/platform/gpu.0/load'):
            try:
                with open(p, 'rb') as f:
                    s['gpu'] = round(int(f.read()) / 10.0, 1)
                break
            except Exception:
                pass
        try:
            s['disk_free_gb'] = round(shutil.disk_usage(os.path.expanduser('~')).free / 1e9, 1)
        except OSError:
            pass
        self._sys = {**self._sys, **s}

    def is_lan(self, addr):
        try:
            ip = ipaddress.ip_address(addr)
        except ValueError:
            return False
        return any(ip in n for n in self.lan)

    def snapshot(self, client=None, addr=None):
        """⚠ **얼마나 오래됐는지도 같이 준다.** 값만 주면 UI 가 '멈춘 로봇' 과
        '끊긴 통신' 을 구분하지 못한다 — 화면상 똑같아 보인다."""
        now = time.time()
        age = {k: round(now - t, 1) for k, t in self._seen.items()}
        if self.estop is not None:
            age['safety'] = round(now - self.estop_t, 1)
        if client:
            self._touch_lock(client)
        auth = self.authority()
        with self._lk:
            lk = self.lock
        auth['lock'] = (None if not (self.lock_on and lk) else
                        {'client': lk[0], 'mine': lk[0] == client})
        out = {**{k: self._raw.get(k, {}) for k in
                  ('homing', 'mission', 'stage', 'drive')},
               'estop': self.estop, 'safety': self.safety,
               'age_sec': age, 'now': round(now, 1)}
        # v2 — 덧붙이기만 한다
        out.update({k: self._raw.get(k, {}) for k, _ in STATUS_TOPICS[4:]})
        out['authority'] = auth
        out['v2_cmds'] = self.v2
        b = self.bag
        out['rosbag'] = ({'on': True, 'name': b['name'], 'preset': b['preset'],
                          'sec': round(now - b['t0']), 'mb': round(_du(b['path']) / 1e6),
                          'limit': b.get('limit')}
                         if b else {'on': False})
        out['system'] = self._sys
        out['images'] = sorted(self._img_specs)
        out['remote_client'] = None if addr is None else not self.is_lan(addr)
        out['image_age'] = {n: round(now - t, 1) for n, t in self._img_t.items() if n in self._imgs}
        for n, src in self._img_specs.items():
            if src.startswith('file:'):
                try:
                    out['image_age'][n] = round(now - os.path.getmtime(src[5:]), 1)
                except OSError:
                    pass
        out['lateral_mm_per_turn'] = MM_PER_TURN
        out['deck_edge_enabled'] = self._deck_on
        _de = self._raw.get('deck_edge') or {}
        out['deck_node_enabled'] = _de.get('enabled') if 'enabled' in _de else None
        out['zed_running'] = self._zed_on
        h = self._hedge
        out['beacons'] = {
            'stationary': [{'addr': a, 'x': b[0], 'y': b[1], 'z': b[2], 'age': round(now - b[3], 1)}
                           for a, b in sorted(self._beacons.items())],
            'hedge': None if h is None else {
                **{k: h[k] for k in ('addr', 'x', 'y', 'angle', 'flags', 'ok')},
                'age': round(now - h['t'], 2),
                'hz': round(h['n'] / max(1.0, now - h['t0']), 1),
                'bad_frac': round(h['n_bad'] / max(1, h['n']), 3)},
            'trail': [[p[0], p[1]] for p in self._hedge_trail[-120:]],
        }
        # 직사각형 작업영역 (원점·X·Y 비컨) — 비컨 좌표 그대로. 2026-12-18
        bm = self._beacons
        out['beacons']['area'] = _rect_area(
            *[(a, bm[a][:2]) if a in bm else None for a in self._mm_area[:3]],
            (h['x'], h['y']) if h and h.get('ok') and now - h['t'] < 2 else None)
        u = self._uwb
        if u is None:
            out['uwb'] = None
        else:
            age = round(now - u['t'] + (u.get('age_s') or 0.0), 2) if u.get('age_s') is not None else None
            live = bool(u.get('ok')) and now - u['t'] < 2
            tg = u.get('tag')
            an = {str(a['addr']).upper(): a for a in (u.get('anchors') or []) if a.get('x') is not None}
            nn = (u.get('n_ok') or 0) + (u.get('n_dropped') or 0)
            out['uwb'] = {
                'stationary': [{'addr': k, 'x': a['x'], 'y': a['y'], 'z': a['z'],
                                'age': round(a.get('age', 0) + now - u['t'], 1)}
                               for k, a in sorted(an.items())],
                'hedge': None if not tg else {
                    'addr': '무버', 'x': tg['x'], 'y': tg['y'], 'angle': 0.0, 'flags': 0,
                    'ok': live, 'age': age if age is not None else 999,
                    'hz': u.get('rate_hz') or 0, 'qf': u.get('qf'),
                    'bad_frac': round((u.get('n_dropped') or 0) / max(1, nn), 3)},
                'trail': [[p[0], p[1]] for p in self._uwb_trail[-120:]],
                'status': {k: u.get(k) for k in ('ok', 'rate_hz', 'n_dropped', 'port_ok', 'err', 'qf')},
                # [2026-12-20] 장비에서 풀기 (uwb_bridge solve_mode) — 화면의 좌표 편집용
                'mode': u.get('mode') or 'tag',
                'solve': {k: u.get(k) for k in ('res_m', 'dz', 'dz_auto', 'used', 'dropped',
                                                 'ranges', 'fw_pos', 'n_range_rej')},
                'anchors_all': u.get('anchors') or [],
                'roles': list(self._uwb_area[:3]),
                'area': _rect_area(
                    *[(k, (an[k]['x'], an[k]['y'])) if k in an else None for k in self._uwb_area[:3]],
                    (tg['x'], tg['y']) if tg and live else None),
            }
        out['beacon_source'] = self._bsrc
        return out

    # ---- 권한·잠금 -------------------------------------------------------
    def _touch_lock(self, client):
        with self._lk:
            if self.lock and self.lock[0] == client:
                self.lock = (client, time.time())

    def check(self, what, addr, client, body=None):
        """조작 POST 를 받아도 되는가. 안 되면 Reject."""
        if what in ALWAYS_OK or what.startswith('rosbag/'):
            return
        # 데크끝 차단 **켜기** 는 안전을 늘리는 쪽이라 언제나 받는다 (끄기는 아래 권한 검사)
        if what == 'deck_edge' and (body or {}).get('on') is True:
            return
        if self.cidrs:
            try:
                ip = ipaddress.ip_address(addr)
            except ValueError:
                raise Reject(f'출발지를 모른다 ({addr})', 403)
            if not any(ip in n for n in self.cidrs):
                raise Reject(f'{addr} 에서는 보기만 된다 — 조작은 현장 네트워크에서', 403)
        a = self.authority()
        if not a['ui_can_command']:
            raise Reject(a['reason'])
        if self.lock_on:
            if not client:
                raise Reject('X-Client-Id 가 없다 — 조작 잠금이 켜져 있다', 400)
            with self._lk:
                now = time.time()
                lk = self.lock
                if lk and lk[0] != client and now - lk[1] < self.lock_timeout:
                    raise Reject(f'다른 화면({lk[0]})이 조작 중')
                self.lock = (client, now)

    # ---- 명령 -----------------------------------------------------------
    def _stop(self):
        # ⚠ **세 경로로 한 번에.** 어느 한 노드가 죽어 있어도 나머지가
        #   멈춘다. 멈추는 쪽은 중복이 안전하다.
        self.homing_pub.publish(String(data='stop'))
        self.abort_pub.publish(Empty())
        self.stage_stop.publish(Empty())
        if self.stop_ext:
            self.autonomy_pub.publish(String(data='stop'))
            self.plan_abort.publish(Empty())
            self.drive_abort.publish(Empty())
            self.tying_abort.publish(Empty())

    def command(self, what, body=None):
        """처리하면 None, 아니면 Reject 를 올린다."""
        body = body or {}
        # ⚠ 경로·반복은 인자가 붙는다 (`path/rect`, `repeat/on`). 값이 틀리면
        #   **아무것도 쏘지 않고 거절한다** — 모르는 값을 기본값으로 바꿔 보내면
        #   사람이 고른 것과 장비가 도는 것이 달라진다.
        if what.startswith('path/') and what not in ('path/custom', 'path/select'):
            name = what.split('/', 1)[1]
            if name not in ('line', 'rect'):
                raise Reject(f'모르는 경로 {name!r} — line|rect', 400)
            self.path_pub.publish(String(data=name))
        elif what.startswith('repeat/'):
            val = what.split('/', 1)[1]
            if val not in ('on', 'off'):
                raise Reject(f'모르는 값 {val!r} — on|off', 400)
            self.repeat_pub.publish(Bool(data=(val == 'on')))
        elif what == 'homing':
            self.homing_pub.publish(String(data='all'))
        elif what == 'mission':
            mode = body.get('mode', 'demo')
            if mode == 'demo':
                self.mission_pub.publish(Empty())
            elif mode in ('fence', 'vision'):
                self._need_v2()
                # 작업영역이 있으면 그 안에서, 없으면 데크끝·범퍼까지 — 둘 다 같은 노드다.
                # 차이는 작업영역 파일이 실려 있느냐 뿐이라 화면에서 확인시킨다
                wa = (self._raw.get('work_area') or {})
                if mode == 'fence' and not (wa.get('area') or wa.get('rect') or wa.get('active')):
                    self.get_logger().warning('fence 로 시작했지만 /work_area/status 에 경계가 안 보인다')
                self.autonomy_pub.publish(String(data='start'))
            else:
                raise Reject(f'모르는 mode {mode!r} — demo|fence|vision', 400)
        elif what == 'stop':
            self._stop()
        elif what.startswith('area/'):
            self._need_v2()
            c = what.split('/', 1)[1]
            if c not in ('corner', 'done', 'clear', 'reload', 'show'):
                raise Reject(f'모르는 작업영역 명령 {c!r}', 400)
            self.wa_pub.publish(String(data=c))
        elif what == 'homing/yaw_declare':
            self._need_v2()
            pose = _int(body.get('pose'))
            if pose is None or not 0 <= pose <= 4:
                raise Reject('pose 는 0~4', 400)
            self.declare_pub.publish(Int32(data=pose))
        elif what == 'stage/jog':
            self._need_v2()
            self._jog_stage(body)
        elif what == 'drive/jog':
            self._need_v2()
            self._not_busy()
            mm = _num(body.get('mm'))
            if mm is None or abs(mm) > JOG_LIMIT['drive_mm'] or mm == 0:
                raise Reject(f"mm 는 0 아닌 ±{JOG_LIMIT['drive_mm']:.0f} 이내", 400)
            self.drive_pub.publish(Float32(data=float(mm)))
        elif what == 'lateral/jog':
            self._need_v2()
            self._not_busy()
            n = _int(body.get('turns'))
            if n is None or n == 0 or abs(n) > JOG_LIMIT['lateral_turns']:
                raise Reject(f"turns 는 0 아닌 ±{JOG_LIMIT['lateral_turns']} 이내", 400)
            self.lateral_pub.publish(Int32(data=n))
        elif what == 'gun_enabled':
            self._need_v2()
            v = body.get('value')
            if not isinstance(v, bool):
                raise Reject('value 는 true|false', 400)
            self._set_bool_param('tying_sequence', 'gun_enabled', v)
        elif what == 'deck_edge':
            # 데크끝 차단 켜기/끄기 — safety_node 에 바로 적용하고 ui_v2.yaml 에도 적어
            # 재시작해도 유지되게 한다 (시연 때 끄고 현장에서 켜는 일을 UI 에서 하려고)
            self._need_v2()
            on = body.get('on')
            if not isinstance(on, bool):
                raise Reject('on 은 true|false', 400)
            if not on and (self._raw.get('mission') or {}).get('phase') == 'run':
                raise Reject('미션 중에는 데크 끝 판정을 끄지 않는다 — 끝난 뒤에')
            self._set_bool_param('safety_node', 'use_deck_edge', on)
            self._deck_on, self._deck_q = on, time.time()
            note = self._persist_yaml('safety_node', 'use_deck_edge', on)
            # [2026-12-20] 판정 노드(deck_edge_node)의 enabled 를 켜고 끈다. 끄면 추론을 쉬어
            #   CPU 를 아끼고, **카메라는 그대로 둔다** (rosbag 에 주행 카메라를 남기려고 — 사용자 요청).
            #   켤 때는 판정에 ZED 가 필요하므로 꺼져 있으면 같이 켠다 (30초~1분 '입력 두절').
            #   예전(12-03~12-18)에는 판정 끄기 = ZED 끄기였다.
            try:
                self._set_bool_param('deck_edge_node', 'enabled', on)
            except Reject as e:
                note += f' · 판정 노드 설정 실패({e}) — 10초 안에 다시 맞춘다'
            if on and not self._zed_pids():
                self._zed_set(True)
                note += self._persist_yaml('launch', 'use_zed', True)
                note += ' · 주행 카메라도 켬'
            self.get_logger().warning(f"데크끝 차단 {'켬' if on else '끔 (시연 모드)'} — UI 에서{note}")
        elif what == 'uwb/config':
            # [2026-12-20] UWB 앵커 좌표·역할·풀이 모드를 화면에서 (B안 — 앵커를 USB 로 안 꽂는다).
            #   body: {mode?: 'tag'|'self', anchors?: {주소: [x, y, z]}, dz?: 숫자|null(자동),
            #          roles?: [원점, X, Y]}
            self._need_v2()
            if (self._raw.get('mission') or {}).get('phase') == 'run':
                raise Reject('미션 중에는 UWB 설정을 바꾸지 않는다 — 끝난 뒤에')
            from rcl_interfaces.msg import ParameterType as PT
            ps, notes = [], []
            if 'anchors' in body:
                an = body.get('anchors') or {}
                items = []
                for a, v in an.items():
                    a = str(a).strip().upper()[-4:]
                    if not re.fullmatch(r'[0-9A-F]{4}', a):
                        raise Reject(f'앵커 주소가 이상하다: {a!r}', 400)
                    try:
                        x, y, z = (float(t) for t in (list(v) + [0.0])[:3])
                    except (TypeError, ValueError):
                        raise Reject(f'{a} 좌표가 숫자가 아니다', 400)
                    if not all(math.isfinite(t) and abs(t) < 500 for t in (x, y, z)):
                        raise Reject(f'{a} 좌표 범위가 이상하다', 400)
                    items.append(f'{a}:{x:.3f},{y:.3f},{z:.3f}')
                ps.append(('anchor_xyz', PT.PARAMETER_STRING_ARRAY, items or ['']))
            if 'dz' in body:
                dz = body.get('dz')
                dz = -1.0 if dz is None or dz == '' else float(dz)
                if not math.isfinite(dz) or dz > 5:
                    raise Reject('높이차가 이상하다', 400)
                ps.append(('tag_dz_m', PT.PARAMETER_DOUBLE, dz))
            if 'mode' in body:
                m = str(body.get('mode'))
                if m not in ('tag', 'self'):
                    raise Reject('mode 는 tag|self', 400)
                ps.append(('solve_mode', PT.PARAMETER_STRING, m))
            if ps:
                self._set_params('uwb_bridge', ps)
                for name, _, v in ps:
                    notes.append(self._persist_yaml_value('uwb_bridge', name, v))
            if 'roles' in body:
                r = [str(a).strip().upper()[-4:] for a in (body.get('roles') or [])]
                if len(r) != 3 or len(set(r)) != 3:
                    raise Reject('역할은 원점·X·Y 서로 다른 앵커 셋', 400)
                self._uwb_area = r
                notes.append(self._persist_yaml_value('ui_bridge', 'uwb_area_anchors', r))
            self.get_logger().warning(f'UWB 설정 변경 — {body}{"".join(notes)}')
        elif what == 'zed':
            self._need_v2()
            on = body.get('on')
            if not isinstance(on, bool):
                raise Reject('on 은 true|false', 400)
            if (self._raw.get('mission') or {}).get('phase') == 'run' and not on:
                raise Reject('미션 중에는 주행 카메라를 끄지 않는다 — 끝난 뒤에')
            if not on and self._deck_on:
                raise Reject('데크 끝 판정이 켜져 있다 — 판정을 먼저 끄세요 (켜진 채 카메라를 끄면 입력 두절로 주행이 멈춘다)')
            self._zed_set(on)
            note = self._persist_yaml('launch', 'use_zed', on)
            self.get_logger().warning(f"주행 카메라 {'켬' if on else '끔'} — UI 에서{note}")
        elif what == 'confirm_mode':
            self._need_v2()
            v = body.get('on')
            if not isinstance(v, bool):
                raise Reject('on 은 true|false', 400)
            # 플래너가 `tie` 시작마다 다시 읽는다 — 진행 중인 결속에는 안 먹고 다음부터
            self._set_bool_param('tying_planner', 'plan_only', v)
        elif what == 'stop_after':
            self._need_v2()
            on = body.get('on', True)
            if not isinstance(on, bool):
                raise Reject('on 은 true|false', 400)
            if on and (self._raw.get('mission') or {}).get('phase') != 'run':
                raise Reject('미션이 돌고 있지 않다')
            self._need_node_ext('mission')
            self.stop_after_pub.publish(Bool(data=on))
        elif what == 'resume':
            self._need_v2()
            self._need_node_ext('mission')
            m = self._raw.get('mission') or {}
            if m.get('phase') == 'paused' or (m.get('phase') == 'failed' and m.get('resume_at') is not None):
                self.resume_pub.publish(Empty())
            else:
                raise Reject('이어서 할 것이 없다 — 처음부터 시작하라')
        elif what in ('plan/execute', 'plan/skip', 'plan/exclude', 'plan/redetect'):
            self._need_v2()
            ph = (self._raw.get('plan') or {}).get('phase')
            if ph != 'planned':
                raise Reject(f'검출 확인 단계가 아니다 (지금 {ph})')
            if what == 'plan/execute':
                self.plan_exec.publish(Empty())
            elif what == 'plan/redetect':
                self.plan_start.publish(Empty())
            else:
                if 'rejected' not in (self._raw.get('plan') or {}):
                    raise Reject('tying_planner 가 ui_ext 없이 떠 있다')
                if what == 'plan/skip':
                    self.plan_skip.publish(Empty())
                else:
                    idx = body.get('idx')
                    if not isinstance(idx, list) or any(_int(i) is None for i in idx):
                        raise Reject('idx 는 정수 배열', 400)
                    self.plan_excl.publish(String(data=json.dumps({'idx': [int(i) for i in idx]})))
        elif what == 'path/select':
            self._need_v2()
            name = str(body.get('name') or '')
            path = os.path.join(self.paths_dir, f'ui_{name}.txt')
            if not re.fullmatch(r'[0-9A-Za-z_\-가-힣ㄱ-ㅎㅏ-ㅣ]{1,40}', name) or not os.path.isfile(path):
                raise Reject(f'저장된 경로 {name!r} 가 없다', 404)
            self.path_pub.publish(String(data=path))
        elif what == 'path/custom':
            self._need_v2()
            path = self._write_path(body)
            self.path_pub.publish(String(data=path))   # navigator 는 이름이 아니면 경로로 받는다
        elif what == 'rosbag/start':
            self._need_v2()
            self._bag_start(body.get('preset', 'state'))
        elif what == 'rosbag/stop':
            self._need_v2()
            self._bag_stop()
        else:
            raise Reject(f'모르는 명령 {what!r}', 400)
        self.get_logger().info(f'UI 명령: {what} {json.dumps(body, ensure_ascii=False) if body else ""}')

    def _need_v2(self):
        if not self.v2:
            raise Reject('v2 명령이 꺼져 있다 (ui_bridge 파라미터 v2_cmds)', 403)

    def _not_busy(self):
        b = self._busy()
        if b:
            raise Reject(f'{b} — 수동 조작 불가')
        if self.estop:
            raise Reject('비상정지 중')

    def _jog_stage(self, body):
        self._not_busy()
        ax = body.get('axis')
        d = _num(body.get('mm'))
        if ax not in ('x', 'y', 'z'):
            raise Reject('axis 는 x|y|z', 400)
        if d is None or d == 0 or abs(d) > JOG_LIMIT['stage_mm']:
            raise Reject(f"mm 는 0 아닌 ±{JOG_LIMIT['stage_mm']:.0f} 이내", 400)
        st = self._raw.get('stage') or {}
        cur = st.get('current_mm')
        if not cur or cur.get(ax) is None:
            raise Reject('호밍 전 — 스테이지 위치를 모른다')
        if time.time() - self._seen.get('stage', 0) > 1.0:
            raise Reject('/stage/status 가 1초 넘게 안 온다')
        tgt = float(cur[ax]) + d
        lim = (st.get('limit_mm') or {}).get(ax)
        if lim:
            # 범위 밖이면 자르지 않고 거절한다 — 사람이 누른 양과 실제로 간 양이 달라진다
            if not lim[0] <= tgt <= lim[1]:
                raise Reject(f'{ax.upper()} {tgt:.1f}mm 는 범위 {lim[0]:.1f}~{lim[1]:.1f} 밖')
        p = Point(x=math.nan, y=math.nan, z=math.nan)
        setattr(p, ax, tgt)
        self.goal_pub.publish(p)

    def _need_node_ext(self, key):
        if 'ui_ext' in (self._raw.get(key) or {}) and not self._raw[key]['ui_ext']:
            raise Reject('navigator 가 ui_ext 없이 떠 있다 (단계 후 정지·이어서 시작 불가)')

    def _write_path(self, body):
        """웨이포인트를 navigator 경로 파일(`번호, x, y, 결속`)로 쓴다. 파일 경로를 돌려준다.

        navigator 와 **같은 규칙으로 먼저 검사한다** — 거기서 거부되면 로그에만 남고
        화면에는 이유가 안 온다."""
        name = str(body.get('name') or '').strip()
        if not re.fullmatch(r'[0-9A-Za-z_\-가-힣ㄱ-ㅎㅏ-ㅣ]{1,40}', name):
            raise Reject('name 은 한글·영문·숫자·_- 40자 이내', 400)
        wps = body.get('waypoints')
        if not isinstance(wps, list) or len(wps) < 2:
            raise Reject('waypoints 는 [[x,y,결속],…] 두 개 이상', 400)
        pts = []
        for k, w in enumerate(wps, 1):
            if not isinstance(w, list) or len(w) < 2:
                raise Reject(f'{k}번 웨이포인트 형식이 틀렸다', 400)
            x, y = _num(w[0]), _num(w[1])
            if x is None or y is None:
                raise Reject(f'{k}번 좌표가 숫자가 아니다', 400)
            pts.append((x, y, bool(w[2]) if len(w) > 2 else True))
        for k in range(1, len(pts)):
            dx, dy = pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1]
            if abs(dx) > 1.0 and abs(dy) > 1.0:
                raise Reject(f'{k}→{k + 1} 이 대각선이다 — 전진과 횡이동을 따로 (조향 없음)', 400)
            if abs(dy) > 1.0 and abs(dy / MM_PER_TURN - round(dy / MM_PER_TURN)) > 1e-6:
                raise Reject(f'{k}→{k + 1} 횡이동 {dy:+.0f}mm 가 {MM_PER_TURN:.0f}mm 의 배수가 아니다', 400)
        os.makedirs(self.paths_dir, exist_ok=True)
        path = os.path.join(self.paths_dir, f'ui_{name}.txt')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(f'# 태블릿 UI 에서 저장 {time.strftime("%Y-%m-%d %H:%M:%S")}\n'
                    '# 번호, x(전진 mm), y(좌측 mm), 결속(1/0)\n')
            for k, (x, y, t) in enumerate(pts, 1):
                f.write(f'{k}, {x:.0f}, {y:.0f}, {1 if t else 0}\n')
        return path

    def work_map(self):
        """작업도 한 덩어리. 경로 모드와 자율 모드를 같이 준다 (화면이 고른다)."""
        m = self._raw.get('mission') or {}
        out = {'t': round(time.time(), 1), 'path': None, 'autonomy': None}
        pf = m.get('path_file') or ''
        if pf and os.path.isfile(pf):
            try:
                wps, step_wp = _path_steps(pf)
                cur = m.get('current')
                ph = m.get('phase')
                steps = m.get('steps') or []
                # 로봇 위치 = 마지막으로 끝난 단계의 웨이포인트 (+ 주행 중이면 진행량)
                done_i = -1
                for i, s_ in enumerate(steps):
                    if str(s_.get('state', '')).startswith('완료'):
                        done_i = i
                wp_i = step_wp[done_i] if 0 <= done_i < len(step_wp) else 0
                rx, ry = wps[wp_i][0], wps[wp_i][1]
                d = self._raw.get('drive') or {}
                if ph == 'run' and cur is not None and cur < len(steps) \
                        and str(steps[cur].get('step', '')).startswith('drive') and d.get('moving'):
                    rx += float(d.get('moved_mm') or 0.0)
                ties = {}
                for si, r in self._ties.items():
                    try:
                        w = step_wp[int(si)]
                    except (ValueError, IndexError, TypeError):
                        continue
                    ties.setdefault(str(w), []).append(r)
                out['path'] = {'file': pf, 'name': m.get('path_name'), 'waypoints': wps,
                               'reach': self.reach_box(),
                               'step_wp': step_wp, 'current': cur, 'phase': ph,
                               'robot': [round(rx, 1), round(ry, 1)], 'ties': ties,
                               'run_started': self._tie_run}
            except Exception as e:
                out['path'] = {'error': f'경로 파일을 못 읽었다: {e}'}
        # 자율: 가장 최근 *_map.json (drive_autonomy_node 가 정차마다 쓴다)
        try:
            files = [os.path.join(self.auto_dir, f) for f in os.listdir(self.auto_dir)
                     if f.endswith('_map.json')]
            if files:
                f = max(files, key=os.path.getmtime)
                with open(f, encoding='utf-8') as fh:
                    mp = json.load(fh)
                mp['file'] = os.path.basename(f)
                mp['age_s'] = round(time.time() - os.path.getmtime(f), 1)
                au = self._raw.get('autonomy') or {}
                if au.get('pose'):
                    mp['live_pose'] = [au['pose'].get('u'), au['pose'].get('v')]
                mp['work_area'] = (self._raw.get('work_area') or {}) or au.get('work_area')
                out['autonomy'] = mp
        except OSError:
            pass
        return out

    def list_paths(self):
        out = []
        if os.path.isdir(self.paths_dir):
            for n in sorted(os.listdir(self.paths_dir)):
                if n.endswith('.txt'):
                    p = os.path.join(self.paths_dir, n)
                    out.append({'name': n[3:-4] if n.startswith('ui_') else n[:-4],
                                'file': p, 'mtime': round(os.path.getmtime(p))})
        m = self._raw.get('mission') or {}
        return {'dir': self.paths_dir, 'paths': out, 'named': m.get('path_choices'),
                'current': m.get('path_file')}

    def _persist_yaml(self, node, key, value):
        """ui_v2.yaml 의 `node:` 절 안 `key:` 값을 바꾼다 (주석은 그대로). 실패해도 적용은 됐다."""
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory('rmd_robot_control')
            path = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
                os.path.dirname(share)))), 'src', 'rebar_control', 'src', 'rmd_robot_control',
                'config', 'ui_v2.yaml')
            lines = open(path, encoding='utf-8').read().split('\n')
            inside, hit = False, False
            for i, ln in enumerate(lines):
                if re.match(r'^\S', ln):
                    inside = ln.split(':')[0].strip() == node
                elif inside and re.match(rf'^\s+{key}:', ln):
                    lines[i] = re.sub(rf'({key}:\s*)(true|false)', rf'\g<1>{"true" if value else "false"}', ln)
                    hit = True
            if not hit:
                return ' (ui_v2.yaml 에 항목이 없어 재시작하면 되돌아간다)'
            tmp = path + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                f.write('\n'.join(lines))
            os.replace(tmp, path)
            return ' · ui_v2.yaml 에도 저장'
        except Exception as e:
            return f' (ui_v2.yaml 저장 실패: {e})'

    def _set_params(self, node_name, items):
        """items: [(이름, ParameterType, 값)] — 한 번에 보낸다. 실패하면 Reject."""
        from rcl_interfaces.srv import SetParameters
        from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType as PT
        cli = self._param_cli.get(node_name)
        if cli is None:
            cli = self._param_cli[node_name] = self.create_client(
                SetParameters, f'/{node_name}/set_parameters')
        if not cli.wait_for_service(timeout_sec=1.0):
            raise Reject(f'{node_name} 가 안 떠 있다')
        pl = []
        for name, t, v in items:
            pv = ParameterValue(type=t)
            if t == PT.PARAMETER_STRING_ARRAY:
                pv.string_array_value = list(v)
            elif t == PT.PARAMETER_DOUBLE:
                pv.double_value = float(v)
            elif t == PT.PARAMETER_STRING:
                pv.string_value = str(v)
            elif t == PT.PARAMETER_BOOL:
                pv.bool_value = bool(v)
            pl.append(Parameter(name=name, value=pv))
        fut = cli.call_async(SetParameters.Request(parameters=pl))
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 2.0:
            time.sleep(0.02)
        if not fut.done():
            raise Reject(f'{node_name} 응답 없음 (2초)')
        for (name, _, _), res in zip(items, fut.result().results):
            if not res.successful:
                raise Reject(f'{name} 거절됨: {res.reason}')

    def _persist_yaml_value(self, node, key, value):
        """ui_v2.yaml 의 `node:` 절 안 `key:` 를 값으로 바꾸거나(주석 유지) 없으면 넣는다.
        절이 없으면 파일 끝에 만든다. 값은 JSON 표기(문자열·숫자·리스트) — YAML 로도 맞다."""
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory('rmd_robot_control')
            path = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
                os.path.dirname(share)))), 'src', 'rebar_control', 'src', 'rmd_robot_control',
                'config', 'ui_v2.yaml')
            txt = json.dumps(value, ensure_ascii=False)
            lines = open(path, encoding='utf-8').read().split('\n')
            si = next((i for i, ln in enumerate(lines) if re.match(rf'^{node}:\s*(#.*)?$', ln)), None)
            if si is None:
                lines += [f'{node}:', '  ros__parameters:', f'    {key}: {txt}']
            else:
                end = next((j for j in range(si + 1, len(lines)) if re.match(r'^\S', lines[j])), len(lines))
                hit = False
                for j in range(si + 1, end):
                    m = re.match(rf'^(\s+{key}:\s*)(\[[^\]]*\]|"[^"]*"|\'[^\']*\'|[^#\s]+)(.*)$', lines[j])
                    if m:
                        lines[j] = m.group(1) + txt + m.group(3)
                        hit = True
                        break
                if not hit:
                    rp = next((j for j in range(si + 1, end) if 'ros__parameters' in lines[j]), si)
                    lines.insert(rp + 1, f'    {key}: {txt}')
            tmp = path + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                f.write('\n'.join(lines))
            os.replace(tmp, path)
            return f' · ui_v2.yaml {node}.{key} 저장'
        except Exception as e:
            return f' (ui_v2.yaml 저장 실패: {e})'

    def _set_bool_param(self, node_name, pname, value):
        from rcl_interfaces.srv import SetParameters
        from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
        cli = self._param_cli.get(node_name)
        if cli is None:
            cli = self._param_cli[node_name] = self.create_client(
                SetParameters, f'/{node_name}/set_parameters')
        if not cli.wait_for_service(timeout_sec=1.0):
            raise Reject(f'{node_name} 가 안 떠 있다')
        req = SetParameters.Request(parameters=[Parameter(
            name=pname,
            value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value))])
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 2.0:   # 응답은 메인 스레드 spin 이 처리한다
            time.sleep(0.02)
        if not fut.done():
            raise Reject(f'{node_name} 응답 없음 (2초)')
        res = fut.result().results[0]
        if not res.successful:
            raise Reject(f'거절됨: {res.reason}')

    def _bag_start(self, preset):
        if self.bag:
            raise Reject(f"이미 기록 중 — {self.bag['name']}")
        if preset not in ('state', 'work', 'all', 'raw'):
            raise Reject('preset 은 state|work|all|raw', 400)
        topics = list(BAG_STATE)
        if preset in ('work', 'all'):
            topics += self.bag_work
        if preset == 'all':
            topics += self.bag_all
        if preset == 'raw':
            if not self.bag_raw:
                raise Reject('원본 프리셋 토픽이 비어 있다 (ui_v2.yaml bag_topics_raw)', 400)
            topics += self.bag_raw
        topics = list(dict.fromkeys(topics))     # 중복 토픽 제거 (순서 유지)
        os.makedirs(self.bags_root, exist_ok=True)
        free = shutil.disk_usage(self.bags_root).free / 1e9
        if free < self.bag_min_free:
            raise Reject(f'디스크 남은 공간 {free:.0f}GB — {self.bag_min_free:.0f}GB 아래면 기록하지 않는다')
        name = time.strftime('%Y%m%d_%H%M%S')
        path = os.path.join(self.bags_root, name)
        cmd = ['ros2', 'bag', 'record', '-o', path,
               '--max-bag-duration', str(self.bag_split)] + topics
        # 새 세션으로 띄워 SIGINT 를 그룹째 보낸다 — ros2 cli 가 자식을 하나 더 띄운다
        proc = subprocess.Popen(cmd, start_new_session=True,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.bag = {'proc': proc, 'name': name, 'preset': preset,
                    't0': time.time(), 'path': path,
                    'limit': self.bag_raw_max if preset == 'raw' else None}
        self.get_logger().warning(f'rosbag 시작 {path} ({preset}, 토픽 {len(topics)})')

    def _bag_stop(self):
        b = self.bag
        if not b:
            raise Reject('기록 중이 아니다')
        # ⚠ SIGINT 로 끝낸다. SIGKILL 이면 metadata.yaml 이 안 써져 백을 못 연다
        try:
            os.killpg(os.getpgid(b['proc'].pid), signal.SIGINT)
            b['proc'].wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.get_logger().error('rosbag 이 10초 안에 안 끝난다 — SIGTERM')
            os.killpg(os.getpgid(b['proc'].pid), signal.SIGTERM)
        except ProcessLookupError:
            pass
        self.bag = None
        self.get_logger().warning(f"rosbag 정지 {b['name']}")

    # ---- 읽기 전용 (GET) --------------------------------------------------
    def list_bags(self):
        out = []
        if os.path.isdir(self.bags_root):
            for n in sorted(os.listdir(self.bags_root), reverse=True)[:50]:
                p = os.path.join(self.bags_root, n)
                if os.path.isdir(p):
                    out.append({'name': n, 'mb': round(_du(p) / 1e6),
                                'recording': bool(self.bag and self.bag['name'] == n)})
        free = shutil.disk_usage(os.path.expanduser('~')).free / 1e9
        return {'root': self.bags_root, 'bags': out, 'disk_free_gb': round(free, 1)}

    def list_missions(self):
        out = []
        root = self.missions_root
        if os.path.isdir(root):
            for n in sorted(os.listdir(root), reverse=True)[:100]:
                d = os.path.join(root, n)
                if not os.path.isdir(d):
                    continue
                item = {'id': n, 'mtime': round(os.path.getmtime(d))}
                mj = os.path.join(d, 'mission.json')
                if os.path.isfile(mj):
                    try:
                        with open(mj, encoding='utf-8') as f:
                            data = json.load(f)
                        # 목록에는 짧은 값만 — 점별 배열은 /missions/<id> 에서
                        item['summary'] = {k: v for k, v in data.items()
                                           if not isinstance(v, (list, dict))}
                    except (OSError, ValueError) as e:
                        item['error'] = f'mission.json 을 못 읽었다: {e}'
                else:
                    item['summary'] = None    # 진행 중이거나 비정상 종료
                out.append(item)
        return {'root': root, 'missions': out}

    def mission_dir(self, mid):
        d = os.path.realpath(os.path.join(self.missions_root, mid))
        if os.path.dirname(d) != os.path.realpath(self.missions_root) or not os.path.isdir(d):
            raise Reject('그런 미션이 없다', 404)
        return d

    def get_mission(self, mid):
        d = self.mission_dir(mid)
        out = {'id': mid, 'files': []}
        mj = os.path.join(d, 'mission.json')
        if os.path.isfile(mj):
            with open(mj, encoding='utf-8') as f:
                out['mission'] = json.load(f)
        ev = os.path.join(d, 'events.jsonl')
        t0 = t1 = None
        if os.path.isfile(ev):
            with open(ev, encoding='utf-8') as f:
                lines = f.readlines()
            for ln, key in ((lines[:1], 't0'), (lines[-1:], 't1')):
                try:
                    v = float(json.loads(ln[0])['t'])
                    t0, t1 = (v, t1) if key == 't0' else (t0, v)
                except (IndexError, KeyError, TypeError, ValueError):
                    pass
            lines = lines[-500:]
            out['events'] = []
            for ln in lines:
                try:
                    out['events'].append(json.loads(ln))
                except ValueError:
                    pass
        for base, _, files in os.walk(d):
            for fn in files:
                out['files'].append(os.path.relpath(os.path.join(base, fn), d))
        out['files'].sort()
        try:
            out['report'] = self._mission_report(d, mid, out.get('mission'), t0, t1)
        except Exception as e:
            out['report'] = {'error': f'{type(e).__name__}: {e}'}
        return out

    def mission_map(self, mid):
        """리포트용 배근도. 코너(=결속한 자리)마다 meta.json 의 미션 상태로 웨이포인트를 찾고,
        after_meta.json 의 점·빠진 검출을 그 자리 기준으로 찍는다."""
        d = self.mission_dir(mid)
        out = {'id': mid, 'waypoints': None, 'spots': [], 'reach': self.reach_box()}
        for c in sorted(x for x in os.listdir(d) if x.startswith('corner_')):
            try:
                meta = json.load(open(os.path.join(d, c, 'meta.json'), encoding='utf-8'))
            except (OSError, ValueError):
                continue
            ms = meta.get('mission') or {}
            pf, cur = ms.get('path_file'), ms.get('current')
            wp = None
            if pf and os.path.isfile(pf) and cur is not None:
                try:
                    wps, sw = _path_steps(pf)
                    out['waypoints'] = out['waypoints'] or wps
                    wp = sw[cur] if cur < len(sw) else None
                except Exception:
                    pass
            am = os.path.join(d, c, 'after_meta.json')
            src = None
            if os.path.isfile(am):
                try:
                    src = json.load(open(am, encoding='utf-8'))
                except ValueError:
                    pass
            pts = self._crossings((src or {}).get('points') or [], (src or {}).get('rejected') or [])
            out['spots'].append({'corner': c, 'wp': wp, 'step': cur, 'pts': pts,
                                 'has_after': src is not None})
        try:
            out['stats'] = _rebar_stats(out['spots'], out['waypoints'] or [])
        except Exception as e:
            out['stats'] = {'error': f'{type(e).__name__}: {e}'}
        return out

    def mission_file(self, mid, rel):
        d = self.mission_dir(mid)
        p = os.path.realpath(os.path.join(d, rel or ''))
        if not p.startswith(d + os.sep) or not os.path.isfile(p):
            raise Reject('그런 파일이 없다', 404)
        return p

    def jpeg(self, name):
        if name not in self._img_specs:
            raise Reject(f'등록 안 된 영상 {name!r} (img_topics)', 404)
        self._img_want[name] = time.time()
        src = self._img_specs[name]
        if src.startswith('file:'):
            path = src[5:]
            try:
                st = os.path.getmtime(path)
            except OSError:
                raise Reject(f'{name} 파일이 아직 없다 ({path}) — 검출이 한 번 돌아야 생긴다', 404)
            if name == 'detection':
                # 플래너 결과가 바뀌면(점 상태) 다시 그려야 한다 — 캐시 열쇠에 넣는다
                pl = self._raw.get('plan') or {}
                st = (st, json.dumps([pl.get('points'), pl.get('rejected')], sort_keys=True,
                                     ensure_ascii=False))
            hit = self._jpg.get(name)
            if hit and hit[0] == st:
                return hit[1]
            import cv2
            img = cv2.imread(path, cv2.IMREAD_COLOR)
            if img is None:
                raise Reject(f'{name} 파일을 못 읽었다 (쓰는 중일 수 있다)', 503)
            if name == 'detection' and self.det_dim:
                img = self._dim_outside(img)
            if name == 'detection' and self.det_mark:
                img = self._mark_rejected(img)
            return self._encode(name, st, img)
        msg = self._imgs.get(name)
        if msg is None:
            raise Reject(f'{name} 영상을 받는 중 — 잠시 뒤', 503)
        st = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        hit = self._jpg.get(name)
        if hit and hit[0] == st:
            return hit[1]
        import cv2
        import numpy as np
        if hasattr(msg, 'format'):           # CompressedImage — JPEG 면 그대로 넘긴다 (디코딩 없음)
            if ('jpeg' in msg.format.lower() or 'jpg' in msg.format.lower()) \
                    and len(msg.data) <= self.img_pass:
                data = bytes(msg.data)
                self._jpg[name] = (st, data)
                return data
            img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                raise Reject(f'압축 영상 해독 실패 ({msg.format})', 415)
            return self._encode(name, st, img)
        enc = msg.encoding.lower()
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint16 if '16' in enc else np.uint8)
        if enc in ('rgb8', 'bgr8'):
            img = buf.reshape(msg.height, msg.step // 3)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            if enc == 'rgb8':
                img = img[:, :, ::-1]
        elif enc in ('bgra8', 'rgba8'):         # ZED
            img = buf.reshape(msg.height, msg.step // 4)[:, :msg.width * 4].reshape(msg.height, msg.width, 4)[:, :, :3]
            if enc == 'rgba8':
                img = img[:, :, ::-1]
        elif enc in ('mono8', '8uc1'):
            img = buf.reshape(msg.height, msg.step)[:, :msg.width]
        elif enc in ('16uc1', 'mono16'):
            dep = buf.reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float32)
            v = dep[dep > 0]
            hi = float(np.percentile(v, 98)) if v.size else 1.0
            img = cv2.applyColorMap(np.clip(dep / hi * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
        else:
            raise Reject(f'지원 안 하는 인코딩 {msg.encoding}', 415)
        return self._encode(name, st, img)

    def _roi_poly(self):
        """crossing_detector 의 detect_roi_poly. 60초마다 다시 묻는다 (노드가 바뀌면 따라간다)."""
        poly, t = self._det_poly
        if poly is not None and time.time() - t < 60.0:
            return poly
        got = None
        try:
            from rcl_interfaces.srv import GetParameters
            cli = self._param_cli.get('crossing_detector#get')
            if cli is None:
                cli = self._param_cli['crossing_detector#get'] = self.create_client(
                    GetParameters, '/crossing_detector/get_parameters')
            if cli.wait_for_service(timeout_sec=0.3):
                fut = cli.call_async(GetParameters.Request(names=['detect_roi_poly']))
                t0 = time.time()
                while not fut.done() and time.time() - t0 < 1.0:
                    time.sleep(0.02)
                if fut.done() and fut.result().values:
                    v = list(fut.result().values[0].integer_array_value)
                    if len(v) >= 6:
                        got = v
        except Exception:
            pass
        poly = got or self.det_poly_default
        self._det_poly = (poly, time.time())
        return poly

    def _dim_outside(self, img):
        """검출 작업영역 밖을 어둡고 흐린 회색으로. 위쪽 글자 띠는 그대로 둔다."""
        import cv2
        import numpy as np
        poly = self._roi_poly()
        if len(poly) < 6:
            return img
        pts = np.array(poly, np.int32).reshape(-1, 2)
        mask = np.zeros(img.shape[:2], np.uint8)
        cv2.fillPoly(mask, [pts], 255)
        band = 40 if img.shape[0] > 400 else 0          # debug png 맨 위 범례 띠
        gray = cv2.cvtColor(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
        dim = cv2.addWeighted(gray, 0.35, np.full_like(img, 40), 0.65, 0)
        out = np.where(mask[..., None] > 0, img, dim)
        if band:
            out[:band] = img[:band]
        cv2.polylines(out, [pts], True, (255, 163, 77), 3, cv2.LINE_AA)
        x0, y0 = pts[0]                                   # 첫 꼭지점(왼쪽 위) 안쪽에 표시
        cv2.putText(out, 'WORK AREA', (int(x0) + 10, int(max(y0, band) + 32)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 163, 77), 2, cv2.LINE_AA)
        return out

    def _mark_rejected(self, img):
        """플래너가 뺀 검출을 **회색 원**으로 덮는다 (빨간 점 = 결속 계획, 회색 = 빠짐).
        카메라 mm(x 오른쪽, y 아래, z 깊이) → px: u = fx·x/z + cx. 2026-12-03 실측 투영이
        영상의 빨간 점과 몇 px 안에서 겹쳤다."""
        import cv2
        K = self._K
        rej = (self._raw.get('plan') or {}).get('rejected') or []
        if K is None or not rej:
            return img
        fx, fy, cx, cy, w = K
        sc = img.shape[1] / float(w or img.shape[1])
        for r in rej:
            c = r.get('cam_mm')
            if not c or not c[2]:
                continue
            u = int(round((fx * c[0] / c[2] + cx) * sc))
            v = int(round((fy * c[1] / c[2] + cy) * sc))
            if not (0 <= u < img.shape[1] and 0 <= v < img.shape[0]):
                continue
            cv2.circle(img, (u, v), 17, (150, 150, 150), -1, cv2.LINE_AA)
            cv2.circle(img, (u, v), 25, (185, 185, 185), 3, cv2.LINE_AA)
        return img

    def _encode(self, name, st, img):
        import cv2
        s = self.img_max / max(img.shape[:2])
        if s < 1:
            img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.img_q])
        if not ok:
            raise Reject('JPEG 변환 실패', 500)
        data = jpg.tobytes()
        self._jpg[name] = (st, data)
        return data


def _rect_area(o, x, y, p=None):
    """원점·X·Y 비컨으로 직사각형 작업영역을 만든다 (비컨 좌표, m). 2026-12-18

    X축 = 원점→X 비컨. 길이 = 그 거리. Y 쪽 길이 = Y 비컨까지의 **수직 거리**
    (Y 비컨이 정확히 직각에 안 놓여도 사각은 직각이다 — 어긋난 각은 `skew_deg`).
    각 인자는 `(주소, (x, y))` 또는 None. 셋 중 하나라도 없으면 None.
    `p` = 장비 위치 — 있으면 `inside` 와 사각 안 좌표 `uv`(m) 를 같이 준다.
    """
    if not (o and x and y):
        return None
    (oa, (ox, oy)), (xa, (xx, xy)), (ya, (yx, yy)) = o, x, y
    lx = math.hypot(xx - ox, xy - oy)
    if lx < 1e-6:
        return None
    ex = ((xx - ox) / lx, (xy - oy) / lx)
    ey = (-ex[1], ex[0])
    ly = (yx - ox) * ey[0] + (yy - oy) * ey[1]
    if ly < 0:
        ey, ly = (-ey[0], -ey[1]), -ly
    if ly < 1e-6:
        return None
    along = (yx - ox) * ex[0] + (yy - oy) * ex[1]
    c = [(ox, oy), (ox + lx * ex[0], oy + lx * ex[1]),
         (ox + lx * ex[0] + ly * ey[0], oy + lx * ex[1] + ly * ey[1]),
         (ox + ly * ey[0], oy + ly * ey[1])]
    out = {'corners': [[round(a, 3), round(b, 3)] for a, b in c],
           'lx': round(lx, 3), 'ly': round(ly, 3),
           'skew_deg': round(math.degrees(math.atan2(along, ly)), 1),
           'origin': oa, 'x': xa, 'y': ya, 'inside': None, 'uv': None}
    if p is not None:
        pu = (p[0] - ox) * ex[0] + (p[1] - oy) * ex[1]
        pv = (p[0] - ox) * ey[0] + (p[1] - oy) * ey[1]
        out['uv'] = [round(pu, 3), round(pv, 3)]
        out['inside'] = bool(0.0 <= pu <= lx and 0.0 <= pv <= ly)
    return out


def _path_steps(pf):
    """navigator 경로 파일 → (웨이포인트 [[x,y,결속]], 단계→웨이포인트 번호). navigator._from_path 와 같은 규칙."""
    wps = []
    for line in open(pf, encoding='utf-8'):
        line = line.split('#')[0].strip()
        if not line:
            continue
        f = [v.strip() for v in line.split(',')]
        if len(f) >= 3:
            tw = (f[3].lower() if len(f) > 3 and f[3] else '')
            tie = tw in ('1', 'y', 'yes', 'tie', '결속') if tw else True
            wps.append([float(f[1]), float(f[2]), tie])
    step_wp = []
    if wps and wps[0][2]:
        step_wp.append(0)
    for k in range(1, len(wps)):
        dx, dy = wps[k][0] - wps[k - 1][0], wps[k][1] - wps[k - 1][1]
        if abs(dx) > 1.0:
            step_wp.append(k)
        elif abs(dy) > 1.0:
            step_wp += [k] * max(1, math.ceil(abs(round(dy / MM_PER_TURN)) / 4))
        else:
            continue
        if wps[k][2]:
            step_wp.append(k)
    return wps, step_wp


def _clusters(vals, tol):
    """1차원 값들을 tol 안쪽끼리 묶어 (중심, 개수) 목록. 정렬돼 나온다."""
    out = []
    for v in sorted(vals):
        if out and v - out[-1][-1] <= tol:
            out[-1].append(v)
        else:
            out.append([v])
    return [(sum(c) / len(c), len(c)) for c in out]


def _spacing(centers):
    """인접 간격. 중앙값의 1.6배 넘는 틈은 **빠진 철근(또는 못 본 줄)** 으로 따로 센다."""
    d = [b - a for a, b in zip(centers, centers[1:])]
    if not d:
        return None
    med = sorted(d)[len(d) // 2]
    ok = [x for x in d if x <= 1.6 * med]
    gaps = [round(x) for x in d if x > 1.6 * med]
    if not ok:
        return None
    mean = sum(ok) / len(ok)
    sd = (sum((x - mean) ** 2 for x in ok) / len(ok)) ** 0.5
    return {'n': len(ok), 'median': round(sorted(ok)[len(ok) // 2]), 'mean': round(mean, 1),
            'min': round(min(ok)), 'max': round(max(ok)), 'sd': round(sd, 1), 'gaps': gaps,
            'all': [round(x) for x in d]}


def _slope(pts, along):
    """철근 기울기. along=0 이면 가로근(x 일정, y 를 따라 뻗음): 같은 철근 위 두 점은 dx 작고 dy 큼.
    그런 쌍들의 dx/dy 중앙값. 철근이 살짝 비스듬해도 한 줄로 묶이게 한다."""
    a, b = along, 1 - along
    ks = []
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            da, db = pts[j][a] - pts[i][a], pts[j][b] - pts[i][b]
            if abs(db) > 120 and abs(da) < 0.35 * abs(db):
                ks.append(da / db)
    return sorted(ks)[len(ks) // 2] if ks else 0.0


def _rebar_stats(spots, wps, merge_mm=45.0, line_tol=45.0):
    """리포트용 배근 요약. 자리별 교차점(결속 영역 중심 기준)을 웨이포인트로 옮겨 합친다.

    ⚠ 위치는 단계로 추정한 로봇 포즈에 얹은 것이다 — 자리 **안**의 간격은 정확하고
      (캘리 모델 평면 mm), 자리 **사이**는 주행·횡이동 정확도만큼 흔들린다. 그래서 간격은
      자리마다 따로 재서 모으고, 개수·줄 수만 전체를 합쳐 센다.
    하부근 후보(깊이 밖)·신뢰도 낮음은 상부 배근에서 뺀다."""
    keep = ('done', 'failed', 'excluded', 'skipped', 'unreach')
    world, sx, sy = [], [], []
    for z in spots:
        if z.get('wp') is None or z['wp'] >= len(wps):
            continue
        w = wps[z['wp']]
        loc = [(w[0] + q[0], w[1] - q[1], q[2]) for q in z['pts'] if q[2] in keep]
        world += loc
        # 자리 안 간격: x(전진) 방향 = 가로근 사이, y(좌우) = 세로 줄 사이. 기울기 보정 후 묶는다
        kx, ky = _slope(loc, 0), _slope(loc, 1)
        for key, idx in ((sx, 0), (sy, 1)):
            if idx == 0:
                vals = [p[0] - kx * p[1] for p in loc]
            else:
                vals = [p[1] - ky * p[0] for p in loc]
            cs = [c for c, n in _clusters(vals, line_tol)]
            sp = _spacing(cs)
            if sp:
                key += [x for x in sp['all'] if x <= 1.6 * sp['median']]
    # 같은 교차점이 두 자리에서 보이면 하나로 (결과는 좋은 쪽: 결속 > 실패 > …)
    rank = {'done': 0, 'failed': 1, 'excluded': 2, 'skipped': 3, 'unreach': 4}
    uniq = []
    for p in sorted(world, key=lambda p: rank[p[2]]):
        if not any(math.hypot(p[0] - q[0], p[1] - q[1]) < merge_mm for q in uniq):
            uniq.append(p)
    cnt = {}
    for p in uniq:
        cnt[p[2]] = cnt.get(p[2], 0) + 1
    kx, ky = _slope(uniq, 0), _slope(uniq, 1)
    rows_x = _clusters([p[0] - kx * p[1] for p in uniq], line_tol)     # 가로근 (x 일정, y=0 에서의 x)
    rows_y = _clusters([p[1] - ky * p[0] for p in uniq], line_tol)     # 세로 줄 (y 일정, x=0 에서의 y)
    def stat(v):
        if not v:
            return None
        v = sorted(v)
        med = v[len(v) // 2]
        v = [x for x in v if x <= 1.6 * med] or v   # 2026-12-18 — 393mm(한 줄 건너뜀)가 범위에 섞였다
        m = sum(v) / len(v)
        return {'n': len(v), 'median': round(v[len(v) // 2]), 'mean': round(m, 1), 'min': round(v[0]),
                'max': round(v[-1]), 'sd': round((sum((x - m) ** 2 for x in v) / len(v)) ** 0.5, 1),
                'all': [round(x) for x in v]}
    return {
        'crossings': len(uniq), 'by_state': cnt,
        'skew_deg': [round(math.degrees(math.atan(kx)), 1), round(math.degrees(math.atan(ky)), 1)],
        'bars_x': [round(c) for c, n in rows_x], 'bars_y': [round(c) for c, n in rows_y],
        'spacing_x': stat(sx), 'spacing_y': stat(sy),
        'gaps_x': (_spacing([c for c, n in rows_x]) or {}).get('gaps', []),
        'gaps_y': (_spacing([c for c, n in rows_y]) or {}).get('gaps', []),
        'points': [[round(p[0]), round(p[1]), p[2]] for p in uniq],
    }


def _num(v):
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def _int(v):
    f = _num(v)
    return int(f) if f is not None and f == int(f) else None


def _du(path):
    tot = 0
    for base, _, files in os.walk(path):
        for fn in files:
            try:
                tot += os.path.getsize(os.path.join(base, fn))
            except OSError:
                pass
    return tot


CTYPE = {'.jpg': 'image/jpeg', '.jpeg': 'image/jpeg', '.png': 'image/png',
         '.json': 'application/json', '.jsonl': 'application/json',
         '.yaml': 'text/plain; charset=utf-8', '.txt': 'text/plain; charset=utf-8',
         '.npy': 'application/octet-stream'}


def make_handler(node):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass                      # 접속 로그로 터미널을 덮지 않는다

        def _send(self, code, body, ctype):
            # 상태 JSON 은 gzip 으로 (5KB → 2KB). JPEG 은 이미 압축돼 있어 손해다
            gz = (ctype.startswith('application/json') and len(body) > 1024
                  and 'gzip' in (self.headers.get('Accept-Encoding') or ''))
            if gz:
                body = gzip.compress(body, 5)
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            if gz:
                self.send_header('Content-Encoding', 'gzip')
                self.send_header('Vary', 'Accept-Encoding')
            self.send_header('Content-Length', str(len(body)))
            # UI 를 노트북에서 띄우든 장비에서 받아가든 둘 다 되게 연다
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
            self.send_header('Access-Control-Allow-Headers', 'Content-Type, X-Client-Id')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            if self.command != 'HEAD':
                self.wfile.write(body)

        def _json(self, code, obj):
            self._send(code, json.dumps(obj, ensure_ascii=False).encode(),
                       'application/json; charset=utf-8')

        def _client(self, q):
            return self.headers.get('X-Client-Id') or (q.get('client') or [None])[0]

        def do_OPTIONS(self):
            self._send(204, b'', 'text/plain')

        def do_GET(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            parts = [unquote(p) for p in u.path.strip('/').split('/') if p]
            try:
                if parts[:1] == ['state']:
                    return self._json(200, node.snapshot(self._client(q), self.client_address[0]))
                if parts == ['missions']:
                    return self._json(200, node.list_missions())
                if len(parts) == 3 and parts[0] == 'missions' and parts[2] == 'map':
                    return self._json(200, node.mission_map(parts[1]))
                if len(parts) == 2 and parts[0] == 'missions':
                    return self._json(200, node.get_mission(parts[1]))
                if len(parts) == 3 and parts[0] == 'missions' and parts[2] == 'file':
                    p = node.mission_file(parts[1], (q.get('p') or [''])[0])
                    with open(p, 'rb') as f:
                        return self._send(200, f.read(), CTYPE.get(
                            os.path.splitext(p)[1].lower(), 'application/octet-stream'))
                if parts == ['map']:
                    return self._json(200, node.work_map())
                if parts == ['paths']:
                    return self._json(200, node.list_paths())
                if parts == ['bags']:
                    return self._json(200, node.list_bags())
                if len(parts) == 2 and parts[0] == 'img' and parts[1].endswith('.jpg'):
                    return self._send(200, node.jpeg(parts[1][:-4]), 'image/jpeg')
            except Reject as e:
                return self._json(e.code, {'ok': False, 'reason': e.reason})
            except Exception as e:        # 화면에 이유를 띄운다 — 조용히 500 을 내지 않는다
                node.get_logger().error(f'GET {u.path} 실패 — {e!r}')
                return self._json(500, {'ok': False, 'reason': f'{type(e).__name__}: {e}'})
            page = PAGE_V2 if parts[:1] == ['v2'] else PAGE_FILE
            try:
                with open(page, 'rb') as f:
                    self._send(200, f.read(), 'text/html; charset=utf-8')
            except OSError:
                self._send(500, f'{os.path.basename(page)} 을 못 읽었다'.encode(),
                           'text/plain; charset=utf-8')

        def do_POST(self):
            u = urlparse(self.path)
            if not u.path.startswith('/cmd/'):
                return self._json(404, {'ok': False, 'reason': '없는 경로'})
            # ⚠ `rsplit('/', 1)[-1]` 로는 `path/rect` 가 `rect` 로 잘린다 —
            #   접두사 뒤 **전부**를 넘겨야 인자가 살아 있다
            what = u.path[len('/cmd/'):].strip('/')
            body = {}
            n = int(self.headers.get('Content-Length') or 0)
            if n:
                try:
                    body = json.loads(self.rfile.read(min(n, 65536)) or b'{}')
                except ValueError:
                    return self._json(400, {'ok': False, 'reason': '본문이 JSON 이 아니다'})
                if not isinstance(body, dict):
                    return self._json(400, {'ok': False, 'reason': '본문은 JSON 객체여야 한다'})
            try:
                node.check(what, self.client_address[0], self._client(parse_qs(u.query)), body)
                node.command(what, body)
            except Reject as e:
                node.get_logger().warning(f'UI 명령 거절: {what} — {e.reason}')
                return self._json(e.code, {'ok': False, 'reason': e.reason})
            except Exception as e:
                node.get_logger().error(f'UI 명령 실패: {what} — {e!r}')
                return self._json(500, {'ok': False, 'reason': f'{type(e).__name__}: {e}'})
            self._json(200, {'ok': True})
    return H


def main(args=None):
    rclpy.init(args=args)
    node = Bridge()
    srv = ThreadingHTTPServer(('0.0.0.0', node.port), make_handler(node))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    node.get_logger().info(f'웹 UI — http://<젯슨IP>:{node.port}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                         # SIGINT 는 rclpy 가 받아 ExternalShutdown 으로 온다
    finally:
        if node.bag:                 # 기록 중에 죽으면 백이 깨진다 — 닫고 나간다
            try:
                node._bag_stop()
            except Exception:
                pass
        srv.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
