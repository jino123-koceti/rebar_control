#!/usr/bin/env python3
"""L4 — 웨이포인트 미션을 순서대로 실행한다.

시연은 **자율 작업이 아니라 미리 정한 순서**로 간다 (사용자 지정 2026-10-04).
그래야 다음 동작을 예측할 수 있고, 한 단계가 어긋나도 그 단계만 보면 된다.

미션은 문자열 목록이다 (`mission` 파라미터):

    ['tie', 'drive 350', 'tie', 'drive 350', 'tie']

  `tie`            지금 자리에서 검출→결속 한 바퀴 (`tying_planner`)
  `drive <mm>`     전진(+)·후진(-) 스텝 (`drive_node`)
  `lateral <회전>` 횡이동. +가 좌측, 1회전 = 100mm (`lateral_node`)
  `wait <초>`      그냥 기다린다 (사람이 확인할 틈)

## 왜 각 단계를 하위에 맡기는가

`tie` 한 번이 이미 **검출 자세 확보 → 검출 → 계획 → 점마다 결속 → 복귀** 다.
`tying_planner` 가 그걸 끝까지 하고 **검출 자세로 끝낸다** — 그래서 바로 다음
`drive` 로 이어진다. 이 노드는 순서와 "끝났는가" 만 본다.

## 한 단계가 실패하면 멈춘다

점 하나가 안 되는 것은 `tying_planner` 가 알아서 건너뛴다. 여기까지 올라온
실패는 **단계 자체가 안 된 것**(주행이 안 끝남, 검출 0개, 호밍 없음)이라,
다음 단계로 밀고 나가면 장비가 엉뚱한 자리에서 결속을 시도한다.

## 토픽

  구독  /mission/start   Empty         미션 실행
        /mission/abort   Empty         즉시 중단
        /drive/status    String(JSON)
        /plan/status     String(JSON)
        /lateral/complete String       "COMPLETE" / "FAILED"
        /safety/state    SafetyState
  발행  /drive/step      Float32
        /plan/start      Empty
        /lateral/step    Int32
        /drive/abort     Empty         중단 전파
        /plan/abort      Empty
        /mission/status  String(JSON)  단계·진행·사유
"""

import json
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Point
from std_msgs.msg import Bool, Empty, Float32, Int32, String
from rebar_base_interfaces.msg import SafetyState

from rmd_robot_control.lateral_axes import MM_PER_TURN


# 경로 파일 네 번째 값 — **그 웨이포인트에서 결속할지**. 생략하면
# `tie_at_waypoints` 를 따른다 (= 옛 3열 경로 파일은 동작이 그대로다).
TIE_WORD = {'1': True,  'y': True,  'yes': True,  'tie': True,  '결속': True,
            '0': False, 'n': False, 'no': False, 'skip': False, '주행': False}


class Step:
    """미션 한 단계. 문자열에서 만든다."""

    KINDS = ('tie', 'drive', 'lateral', 'wait')

    def __init__(self, text):
        parts = str(text).split()
        self.kind = parts[0].lower()
        if self.kind not in self.KINDS:
            raise ValueError(f"모르는 단계: {text!r} (쓸 수 있는 것: "
                             f"{', '.join(self.KINDS)})")
        if self.kind == 'tie':
            self.arg = None
        else:
            if len(parts) < 2:
                raise ValueError(f"{self.kind} 는 값이 필요하다: {text!r}")
            self.arg = float(parts[1])
        self.text = str(text)
        self.state = '대기'

    def as_dict(self):
        return {'step': self.text, 'state': self.state}


class Navigator(Node):
    def __init__(self):
        super().__init__('navigator')

        # 기본은 **한 자리에서 결속 한 바퀴**다. 주행이 들어간 미션은 명시적으로
        # 넘겨야 한다 — 기본값이 장비를 움직이면 안 된다.
        self.declare_parameter('mission', ['tie'])
        # ── 경로 파일에서 미션 만들기 ──────────────────────────────────────
        # `번호, x, y` (mm) 한 줄씩. x = 전진(+), y = **좌측(+)** 이다
        # (횡이동 부호 규약과 같다 — `/lateral/step` 의 +N 이 좌측이다).
        # 웨이포인트 사이를 전진·횡이동 단계로 바꾸고 각 지점에서 결속한다.
        # ⚠ 이 장비는 조향이 없다 — **대각선 이동은 못 한다.** x·y 가 동시에
        #   바뀌는 구간은 거부한다 (조용히 둘로 쪼개면 경로가 사람 의도와
        #   달라질 수 있다 — 어느 쪽을 먼저 갈지는 공간이 정한다).
        self.declare_parameter('path_file', '')
        # ⚠⚠ [2026-10-08] **경로를 이름으로 고른다** (`/mission/path`, 웹 UI 용).
        #   파라미터 서비스를 쓰지 않는 이유: 이 노드 묶음은 전부 토픽 기반이고,
        #   UI 에서 파라미터 서비스를 부르면 타임아웃·블로킹을 또 다뤄야 한다.
        #   이름 → 파일 맵을 런치가 주고, UI 는 이름만 보낸다.
        self.declare_parameter('path_named', ['line', 'rect'])
        self.declare_parameter('path_files', ['', ''])
        # 경로를 끝까지 돌면 **다시 처음부터** 돈다 (`/mission/repeat`, 웹 UI 용).
        # ⚠ 중단·안전정지는 반복을 끊는다 — 실패를 무한히 되풀이하면 사람이
        #   멈추기 전까지 같은 사고를 반복한다.
        self.declare_parameter('repeat', False)
        self.declare_parameter('tie_at_waypoints', True)
        # [정정 2026-10-20] 100.0 → `lateral_axes.MM_PER_TURN`(50.0).
        #   2026-10-06 에 '3차년도는 1회전 100mm' 로 적고 여기를 100 으로
        #   맞췄는데, 2026-10-17 재실측에서 **50mm** 로 정정됐다. 그 정정이
        #   lateral_axes 에만 반영되고 여기는 남아 있었다 — 자율 주행이
        #   횡이동을 쓰는 순간 거리가 절반이 된다. 값을 베끼지 말고
        #   단일 소스를 읽는다.
        self.declare_parameter('lateral_mm_per_turn', MM_PER_TURN)
        self.declare_parameter('lateral_max_turns', 4)
        self.declare_parameter('drive_timeout_sec', 180.0)
        self.declare_parameter('tie_timeout_sec', 900.0)
        self.declare_parameter('lateral_timeout_sec', 180.0)
        # ⚠ **복귀 중에 주행을 먼저 시작한다** (사용자 요청 2026-10-04). 결속을
        #   다 끝낸 뒤 검출 자세로 돌아가는 동안 — Z 는 이미 올라왔고 남은 것은
        #   XY 후퇴와 yaw 회전뿐이다 — 주행을 겹치면 웨이포인트당 4초쯤 줄고
        #   동작이 이어져 보인다.
        # ⚠ 조건이 둘이다: (1) 다음 단계가 주행·횡이동일 때만 (또 결속이면
        #   겹칠 수 없다), (2) Z 가 이 높이 위로 올라왔을 때만. Z 가 철근에
        #   들어가 있는 채로 주행하면 건이 끌린다.
        self.declare_parameter('drive_overlap', True)
        self.declare_parameter('drive_overlap_z_mm', -3.0)
        # ⚠ 겹칠 단계. 기본은 **주행만**이다 — 횡이동은 상부체를 들어올려
        #   옮기는 기구라 주행보다 큰 동작이고, 복귀 중 리프팅은 아직 검증하지
        #   않았다. 검증되면 'lateral' 을 더하면 된다.
        self.declare_parameter('drive_overlap_kinds', ['drive'])
        # ⚠ [2026-12-03] **태블릿 UI 용 — 단계 후 정지·이어서 시작.** 기본 꺼짐.
        #   `/mission/stop_after` (Bool)  지금 단계를 끝내고 `paused` 로 선다
        #   `/mission/resume`     (Empty) `paused` 면 다음 단계부터, 중단(`failed`)이면
        #                                 **끊긴 그 단계를 처음부터** 다시 한다
        #   navigator 에는 일시정지가 없다 — 단계 중간에 세우는 것은 `/mission/abort`
        #   뿐이다. 그래서 "멈춤" 은 **단계 경계에서만** 한다. 중단 뒤 이어서 할 때
        #   결속 단계는 다시 검출부터 돈다 → 이미 묶은 점을 또 계획할 수 있다.
        #   UI 가 그걸 알리고 사람이 고르게 한다 (자동으로 건너뛰지 않는다).
        self.declare_parameter('ui_ext', False)
        # ⚠ [2026-12-03] **주행 전에 Z 가 내려가 있으면 올리고 기다린다.** 기본 꺼짐.
        #   전에는 바로 중단했다("호밍하고 다시 시작"). 그런데 결속이 정상으로 끝나도 같은
        #   자세 복귀면 Z 가 -20(z_clear 범위)에 남는다 — 아무도 올리라고 안 해서 기다려도
        #   안 올라온다. 켜면 `/stage/goal` 로 Z 만(x,y NaN) lift_z_mm 까지 올리라고 하고
        #   `/stage/status` 로 확인한다. lift_timeout_sec 안에 못 올라오면(충돌·브레이크·거부)
        #   그때 중단한다. **복귀 실패(park_ok False)는 그대로 중단** — 자세가 틀렸을 수 있다.
        self.declare_parameter('lift_z_before_drive', False)
        self.declare_parameter('lift_z_mm', 0.0)
        self.declare_parameter('lift_timeout_sec', 15.0)

        self.t_drive = float(self.get_parameter('drive_timeout_sec').value)
        self.t_tie = float(self.get_parameter('tie_timeout_sec').value)
        self.t_lat = float(self.get_parameter('lateral_timeout_sec').value)
        self.overlap = bool(self.get_parameter('drive_overlap').value)
        self.overlap_z = float(self.get_parameter('drive_overlap_z_mm').value)
        self.overlap_kinds = tuple(
            self.get_parameter('drive_overlap_kinds').value or ())

        names = list(self.get_parameter('path_named').value or [])
        files = list(self.get_parameter('path_files').value or [])
        self.paths = {n: f for n, f in zip(names, files) if n and f}
        self.path_name = None       # 지금 고른 이름 (맵에 있으면)
        self.repeat = bool(self.get_parameter('repeat').value)
        self.laps = 0               # 완주 횟수 (반복 중 몇 바퀴째인지)
        self.steps = []
        bad = self._load_steps()

        self.drive_pub = self.create_publisher(Float32, '/drive/step', 10)
        self.plan_pub = self.create_publisher(Empty, '/plan/start', 10)
        self.lat_pub = self.create_publisher(Int32, '/lateral/step', 10)
        self.drive_abort = self.create_publisher(Empty, '/drive/abort', 10)
        self.plan_abort = self.create_publisher(Empty, '/plan/abort', 10)
        self.status_pub = self.create_publisher(String, '/mission/status', 10)

        self.drv = None
        self.plan = None
        self.lat = None             # 최근 /lateral/complete 와 받은 시각
        self.safety = None
        self.create_subscription(String, '/drive/status', self._on_drive, 10)
        self.create_subscription(String, '/plan/status', self._on_plan, 10)
        self.create_subscription(String, '/lateral/complete',
                                 lambda m: setattr(self, 'lat',
                                                   (m.data, time.time())), 10)
        self.create_subscription(SafetyState, '/safety/state', self._on_safety, 1)
        self.create_subscription(Empty, '/mission/start',
                                 lambda m: self._start(), 10)
        self.create_subscription(Empty, '/mission/abort',
                                 lambda m: self._abort('중단 명령'), 10)
        self.create_subscription(String, '/mission/path',
                                 self._on_path, 10)
        self.create_subscription(Bool, '/mission/repeat',
                                 self._on_repeat, 10)
        self.ui_ext = bool(self.get_parameter('ui_ext').value)
        self.zgoal_pub = self.create_publisher(Point, '/stage/goal', 10)
        self._stage_z = None
        self._lift_t = None          # Z 올리기를 보낸 시각
        self.create_subscription(String, '/stage/status', self._on_stage, 10)
        self.stop_after = False      # 지금 단계 끝나고 멈출 것인가
        self.resume_at = None        # 이어서 할 단계 번호 (0-based). None = 못 이어 함
        if self.ui_ext:
            self.create_subscription(Bool, '/mission/stop_after',
                                     self._on_stop_after, 10)
            self.create_subscription(Empty, '/mission/resume',
                                     lambda m: self._resume(), 10)

        self.phase = 'idle'         # idle / run / done / failed
        self.cur = -1
        self.detail = '대기'
        self.t_step = 0.0
        self._sent = 0.0
        self._seen = False          # 이 단계에서 하위가 움직이기 시작했는가

        self.create_timer(0.2, self.tick)
        self.create_timer(1.0, self._publish)
        if bad:
            self.get_logger().error(f"미션을 읽을 수 없다 — {bad}")
        else:
            self.get_logger().info(
                f"미션 실행기 시작 — {len(self.steps)}단계, /mission/start 로 실행: "
                + ' → '.join(s.text for s in self.steps))

    # ---- 경로 파일 ---------------------------------------------------------
    def _load_steps(self):
        """`path_file` 을 읽어 단계 목록을 만든다. 실패 사유 문자열 또는 None.

        ⚠⚠ [2026-10-08] **미션 시작마다 다시 읽는다.** 예전에는 `__init__` 에서
        한 번만 읽어서, `ros2 param set /navigator path_file` 로 경로를 바꿔도
        **조용히 안 먹었다** (옛 단계 목록이 그대로 남는다). 전진왕복
        (`test_path.txt`)과 사각형(`test_path_rect.txt`)을 오가려면 그때마다
        서비스를 재시작하고 재호밍해야 했다.
        같은 함정을 `tying_planner` 의 캘리브레이션 모델에서도 겪었다 — 거기도
        기동 때 읽은 값이 남아 고친 모델로 돌지 않았다.
        ⚠ 읽기에 실패하면 **쓰던 단계를 유지한다** — 비우면 미션이 "비어 있다"
          로 죽는다. 사유는 돌려주어 호출부가 로그에 남긴다.
        """
        path = str(self.get_parameter('path_file').value or '')
        try:
            texts = (self._from_path(path) if path
                     else (self.get_parameter('mission').value or []))
            self.steps = [Step(t) for t in texts]
            return None
        except (ValueError, OSError) as e:
            return str(e)

    def _from_path(self, path):
        """`번호, x, y[, 결속여부]` (mm) 목록을 미션 단계로 바꾼다.

        x = 전진(+), y = 좌측(+). 웨이포인트 사이를 전진·횡이동으로 잇는다.
        횡이동은 `lateral_mm_per_turn` 단위로만 가므로 나머지가 남으면
        거부한다 — 몰래 반올림하면 사람이 센 거리와 달라진다.

        ⚠ [2026-10-16 사용자 요청] **결속은 웨이포인트마다 켜고 끌 수 있다.**
          네 번째 값(`TIE_WORD`)이 그 자리에서 결속할지 정하고, 없으면
          `tie_at_waypoints` 를 따른다. 시연 시나리오가 "시점 결속 → 전진 후
          결속 → 나머지는 주행만" 이라 전역 켜고끄기로는 표현이 안 됐다.
        ⚠ 반복(`repeat`)하면 단계 목록을 처음부터 다시 돌므로 **1번
          웨이포인트의 결속도 다시 수행된다** — 그게 의도다.
        """
        mm_t = float(self.get_parameter('lateral_mm_per_turn').value)
        max_t = int(self.get_parameter('lateral_max_turns').value)
        tie = bool(self.get_parameter('tie_at_waypoints').value)
        pts = []
        for i, line in enumerate(open(path, encoding='utf-8'), 1):
            line = line.split('#')[0].strip()
            if not line:
                continue
            f = [v.strip() for v in line.split(',')]
            if len(f) < 3:
                raise ValueError(f"{path}:{i} — '번호, x, y' 세 값이 필요하다: {line!r}")
            w = f[3].lower() if len(f) > 3 and f[3] else ''
            if w and w not in TIE_WORD:
                raise ValueError(
                    f"{path}:{i} — 결속 여부는 {'/'.join(TIE_WORD)} 중 "
                    f"하나다: {f[3]!r}")
            pts.append((float(f[1]), float(f[2]),
                        TIE_WORD[w] if w else tie))
        if len(pts) < 2:
            raise ValueError(f"{path} — 웨이포인트가 {len(pts)}개뿐이다 (2개 이상)")
        out = ['tie'] if pts[0][2] else []
        for k in range(1, len(pts)):
            dx = pts[k][0] - pts[k - 1][0]
            dy = pts[k][1] - pts[k - 1][1]
            if abs(dx) > 1.0 and abs(dy) > 1.0:
                raise ValueError(
                    f"{path} — {k}→{k+1} 구간이 대각선이다 "
                    f"(dx={dx:+.0f}, dy={dy:+.0f}). 이 장비는 조향이 없어 "
                    f"전진과 횡이동을 따로 해야 한다 — 경로를 두 줄로 나누라")
            if abs(dx) > 1.0:
                out.append(f'drive {dx:.0f}')
            elif abs(dy) > 1.0:
                turns = dy / mm_t
                if abs(turns - round(turns)) > 1e-6:
                    raise ValueError(
                        f"{path} — {k}→{k+1} 의 횡이동 {dy:+.0f}mm 가 "
                        f"{mm_t:.0f}mm 의 배수가 아니다 (기구가 회전 단위로만 간다)")
                turns = int(round(turns))
                # 한 번에 갈 수 있는 회전 수가 제한돼 있다 — 나눠 보낸다
                while turns:
                    step = max(-max_t, min(max_t, turns))
                    out.append(f'lateral {step:+d}')
                    turns -= step
            else:
                continue                      # 제자리 — 단계를 만들지 않는다
            if pts[k][2]:
                out.append('tie')
        self.get_logger().info(
            f"경로 {path} — 웨이포인트 {len(pts)}개 "
            f"(결속 {sum(1 for q in pts if q[2])}곳: "
            f"{', '.join(str(k + 1) for k, q in enumerate(pts) if q[2]) or '없음'})"
            f" → {len(out)}단계")
        return out

    # ---- 입력 --------------------------------------------------------------
    def _on_drive(self, msg):
        try:
            self.drv = json.loads(msg.data)
        except ValueError:
            pass

    def _on_plan(self, msg):
        try:
            self.plan = json.loads(msg.data)
        except ValueError:
            pass

    def _on_safety(self, msg):
        self.safety = msg

    def _on_stage(self, msg):
        try:
            self._stage_z = ((json.loads(msg.data) or {}).get('current_mm') or {}).get('z')
        except (ValueError, AttributeError):
            pass

    # ---- 진행 --------------------------------------------------------------
    def _on_path(self, msg):
        """경로를 이름(또는 절대경로)으로 바꾼다.

        ⚠ **실행 중에는 바꾸지 않는다.** 단계 목록을 돌리는 중에 갈아치우면
          `self.cur` 가 엉뚱한 단계를 가리킨다.
        ⚠ 읽기에 실패하면 **원래 경로로 되돌린다** — 반쯤 바뀐 상태로 두면
          다음 미션이 어느 경로로 도는지 알 수 없다.
        """
        want = (msg.data or '').strip()
        if not want:
            return
        if self.phase in ('run', 'paused'):
            self.get_logger().warning(f'경로 변경 거부 — 미션 {self.phase} 중이다 ({want})')
            return
        path = self.paths.get(want, want)       # 이름이 아니면 경로로 본다
        if not os.path.isfile(path):
            self.get_logger().error(
                f'경로를 바꾸지 못했다 — 파일이 없다: {path} '
                f'(쓸 수 있는 이름 {sorted(self.paths)})')
            return
        before = str(self.get_parameter('path_file').value or '')
        self.set_parameters([Parameter('path_file', Parameter.Type.STRING, path)])
        bad = self._load_steps()
        if bad:
            self.set_parameters(
                [Parameter('path_file', Parameter.Type.STRING, before)])
            self._load_steps()
            self.get_logger().error(f'경로를 바꾸지 못했다 — {bad}. 원래대로 되돌렸다')
            return
        self.path_name = want if want in self.paths else None
        self.resume_at = None        # 단계 목록이 바뀌었다 — 옛 번호로 이어 하면 안 된다
        self.detail = f'경로 {want} — {len(self.steps)}단계'
        self.get_logger().info(
            f'경로 변경 — {want} ({path}) → {len(self.steps)}단계')
        self._publish()

    def _on_repeat(self, msg):
        """반복을 켜고 끈다. **실행 중에도 바꿀 수 있다** — 끄면 지금 바퀴를
        끝내고 멈춘다 (중간에 끊지 않는다). 켜면 다음 완주부터 이어 돈다."""
        want = bool(msg.data)
        if want == self.repeat:
            return
        self.repeat = want
        self.get_logger().info(
            f"반복 {'켜짐' if want else '꺼짐'}"
            + (' — 지금 바퀴를 끝내고 멈춘다' if not want and self.phase == 'run'
               else ''))
        self._publish()

    def _start(self, lap=False):
        """미션을 시작한다. `lap=True` 는 **반복으로 이어 도는 재시작**이다.

        ⚠ 반복 재시작은 `phase` 가 아직 'run' 이라 '이미 실행 중' 가드를 그냥
          두면 거부된다. 그래서 그 경로만 통과시키고, 바퀴수도 유지한다.
        """
        if self.phase == 'run' and not lap:
            return self.get_logger().warning('이미 실행 중이다')
        # 경로를 **여기서 다시 읽는다** (위 `_load_steps` 주석 참고)
        bad = self._load_steps()
        if bad:
            self.get_logger().warning(f'경로를 다시 읽지 못했다 — {bad}. '
                                      '쓰던 단계로 진행한다')
        if not self.steps:
            return self._fail('미션이 비어 있다')
        if not lap:
            self.laps = 0           # 새 미션 — 바퀴수를 처음부터 센다
            self.stop_after = False
        self.resume_at = None
        self.cur = -1
        self.phase = 'run'
        for s in self.steps:
            s.state = '대기'
        self.get_logger().info(f"[run] 미션 {len(self.steps)}단계 실행")
        self._next()

    def _fail(self, why):
        self.phase, self.detail = 'failed', f'실패: {why}'
        self.get_logger().error(self.detail)
        self._publish()

    def _abort(self, why):
        if self.phase == 'run':
            self.drive_abort.publish(Empty())
            self.plan_abort.publish(Empty())
            if 0 <= self.cur < len(self.steps):
                self.resume_at = self.cur          # 끊긴 단계를 처음부터
        elif self.phase == 'paused':
            self.resume_at = self.cur + 1          # 끝난 단계 다음부터
        self.stop_after = False
        self.phase, self.detail = 'failed', f'중단: {why}'
        self.get_logger().warning(self.detail)
        self._publish()

    def _on_stop_after(self, msg):
        want = bool(msg.data)
        if want and self.phase != 'run':
            return self.get_logger().warning('단계 후 정지 거부 — 미션 실행 중이 아니다')
        self.stop_after = want
        self.get_logger().info('단계 후 정지 ' + ('예약' if want else '취소'))
        self._publish()

    def _resume(self):
        """`paused` → 다음 단계부터. `failed` → 끊긴 단계부터."""
        if self.phase == 'paused':
            self.phase = 'run'
            self.get_logger().info(f'[resume] {self.cur + 2}단계부터 이어서')
            return self._next()
        if self.phase != 'failed' or self.resume_at is None:
            return self.get_logger().warning(
                f'이어서 할 것이 없다 (지금 {self.phase}) — /mission/start 로 처음부터')
        if not 0 <= self.resume_at < len(self.steps):
            return self.get_logger().warning('이어서 할 단계 번호가 범위 밖이다')
        k = self.resume_at
        for i, s in enumerate(self.steps):
            if i >= k:
                s.state = '대기'
        self.resume_at = None
        self.cur = k - 1
        self.phase = 'run'
        self.get_logger().warning(f'[resume] 중단된 {k + 1}단계({self.steps[k].text})부터 다시')
        self._next()

    def _next(self):
        if 0 <= self.cur < len(self.steps):
            self.steps[self.cur].state = '완료'
        # ⚠ 단계 경계에서만 선다. 마지막 단계 뒤에서는 멈출 것이 없다 (그냥 끝난다)
        if (self.stop_after and self.phase == 'run'
                and 0 <= self.cur < len(self.steps) - 1):
            self.stop_after = False
            self.phase = 'paused'
            self.detail = (f'{self.cur + 1}단계 끝 — 단계 후 정지. '
                           f'/mission/resume 로 {self.cur + 2}단계부터')
            self.get_logger().warning(f'[paused] {self.detail}')
            return self._publish()
        self.cur += 1
        if self.cur >= len(self.steps):
            self.laps += 1
            # ⚠⚠ 반복은 **완주했을 때만** 이어간다. `_abort` 는 phase 를
            #   'failed' 로 바꾸므로 여기에 오지 않는다 — 실패를 되풀이하지 않는다.
            if self.repeat:
                self.detail = (f'{len(self.steps)}단계 완료 — '
                               f'{self.laps}바퀴, 반복 켜짐 → 다시 시작')
                self.get_logger().info(f"[lap] {self.detail}")
                self._publish()
                return self._start(lap=True)
            self.phase = 'done'
            self.detail = f'{len(self.steps)}단계 완료 ({self.laps}바퀴)'
            self.get_logger().info(f"[done] {self.detail}")
            return self._publish()
        s = self.steps[self.cur]
        s.state = '진행'
        self._lift_t = None
        self.t_step = time.time()
        self._sent = 0.0
        self._seen = False
        self.detail = f'{self.cur + 1}/{len(self.steps)} — {s.text}'
        self.get_logger().info(f"[{s.kind}] {self.detail}")
        self._publish()

    def tick(self):
        if self.phase != 'run':
            return
        sf = self.safety
        if sf is not None and (sf.estop or sf.stop_switch or sf.inputs_stale):
            return self._abort('안전 정지')
        s = self.steps[self.cur]
        limit = {'drive': self.t_drive, 'tie': self.t_tie,
                 'lateral': self.t_lat, 'wait': s.arg + 5.0 if s.arg else 10.0}[s.kind]
        if time.time() - self.t_step > limit:
            s.state = f'타임아웃 {limit:.0f}s'
            return self._abort(f'{s.text} — {s.state}')
        getattr(self, '_do_' + s.kind)(s)

    def _do_wait(self, s):
        if time.time() - self.t_step >= s.arg:
            self._next()
        else:
            self.detail = (f'{self.cur + 1}/{len(self.steps)} — 대기 '
                           f'{s.arg - (time.time() - self.t_step):.0f}s 남음')

    def _do_drive(self, s):
        if self._sent == 0.0:
            if self.drv is None:
                self.detail = '/drive/status 를 기다린다 — drive_node 가 떠 있는가'
                return
            self._sent = time.time()
            self._rej0 = (self.drv or {}).get('rejects')
            self.drive_pub.publish(Float32(data=float(s.arg)))
            return
        if (self.drv or {}).get('rejects') != self._rej0:
            s.state = f"거부: {(self.drv or {}).get('detail', '')}"
            return self._abort(f'{s.text} — {s.state}')
        # ⚠ **움직이기 시작하는 것을 먼저 본다.** 바로 moving 을 보면 직전
        #   단계의 묵은 False 에 걸려 끝난 줄로 안다.
        if not self._seen:
            if (self.drv or {}).get('moving'):
                self._seen = True
            elif time.time() - self._sent > 5.0:
                s.state = '주행이 시작하지 않았다'
                return self._abort(f'{s.text} — {s.state}')
            return
        if not (self.drv or {}).get('moving'):
            return self._next()
        self.detail = (f"{self.cur + 1}/{len(self.steps)} — {s.text}, "
                       f"남은 {(self.drv or {}).get('left_mm')}mm")

    def _next_kind(self):
        i = self.cur + 1
        return self.steps[i].kind if i < len(self.steps) else None

    def _do_tie(self, s):
        if self._sent == 0.0:
            if self.plan is None:
                self.detail = '/plan/status 를 기다린다 — tying_planner 가 떠 있는가'
                return
            # 앞 단계의 복귀가 아직 끝나지 않았으면 기다린다 (겹침으로 미션이
            # 먼저 넘어온 경우다) — 복귀 중에 새 바퀴를 시작하면 엉킨다
            if (self.plan or {}).get('phase') in ('ready', 'detect', 'run', 'park'):
                self.detail = f"앞 복귀가 끝나기를 기다린다 ({self.plan.get('phase')})"
                return
            self._sent = time.time()
            self.plan_pub.publish(Empty())
            return
        ph = (self.plan or {}).get('phase')
        if not self._seen:
            if ph in ('ready', 'detect', 'run', 'park'):
                self._seen = True
            elif time.time() - self._sent > 8.0:
                s.state = '결속 한 바퀴가 시작하지 않았다'
                return self._abort(f'{s.text} — {s.state}')
            return
        if ph == 'done':
            # ⚠ 복귀 실패는 **결속을 무효로 만들지 않지만 끝 상태를 깨뜨린다.**
            #   그대로 "완료" 로 넘기면 다음 웨이포인트가 엉뚱한 자세에서
            #   시작한다 — 2026-10-04 에 3번 자세로 끝났는데 미션은 완료라고
            #   보고했다. 상태에 남기고 경고한다 (`ready` 가 다음 바퀴에서
            #   바로잡지만, 미션 마지막 단계면 바로잡을 기회가 없다).
            park_failed = (self.plan or {}).get('park_ok') is False
            if park_failed:
                s.state = '완료(복귀 실패)'
                self.get_logger().warning(
                    f"{s.text} — 결속은 됐지만 검출 자세 복귀가 실패했다. "
                    f"끝 자세가 다를 수 있다: {(self.plan or {}).get('detail', '')}")
            # ⚠⚠ **Z 가 내려가 있으면 다음 단계로 넘어가지 않는다.**
            #   2026-10-12 15:06: 충돌로 Z 가 -30mm 로 후퇴했는데 복귀가 거부되자
            #   경고만 남기고 **그대로 650mm 주행을 시작했다**(사람이 e-stop).
            #   2026-10-15: 검사가 `park_ok is False` 안에만 있었는데, **복귀가
            #   성공해도 Z 는 내려앉는다** — 브레이크를 풀면 출력축 12.7° 떨어진다.
            #   그래서 바깥으로 뺐다 (`tools/test/nav_drive_gate_sim.py` 조합 [1]).
            #   기준은 중첩 경로와 같은 `drive_overlap_z_mm`, **모를 때도 멈춘다.**
            #   단 **다음이 장비를 움직일 때만** 본다 (`tie` 면 스스로 올린다).
            moves_base = self._next_kind() in ('drive', 'lateral')
            if park_failed or moves_base:
                z = (self.plan or {}).get('z_mm')
                if self._stage_z is not None:
                    z = self._stage_z            # 플래너 상태(1Hz)보다 새 값
                lift = bool(self.get_parameter('lift_z_before_drive').value)
                if (lift and not park_failed and z is not None and z < self.overlap_z):
                    tz = float(self.get_parameter('lift_z_mm').value)
                    if self._lift_t is None or time.time() - self._sent_lift > 3.0:
                        if self._lift_t is None:
                            self._lift_t = time.time()
                            self.get_logger().warning(
                                f"{s.text} 끝 — Z {z:.1f}mm 가 기준 {self.overlap_z:.1f}mm 아래. "
                                f"주행 전 {tz:.0f}mm 로 올린다")
                        self._sent_lift = time.time()
                        self.zgoal_pub.publish(Point(x=float('nan'), y=float('nan'), z=tz))
                    if time.time() - self._lift_t < float(self.get_parameter('lift_timeout_sec').value):
                        self.detail = (f"{self.cur + 1}/{len(self.steps)} — 주행 전 Z 올리는 중 "
                                       f"({z:.1f} → {tz:.0f}mm)")
                        return
                    z_note = ' (올리기 시간 초과)'
                else:
                    z_note = ''
                if z is None or z < self.overlap_z:
                    why = '복귀 실패로' if park_failed else f'다음이 {self._next_kind()} 인데'
                    return self._abort(
                        f"{s.text} — {why} Z 가 "
                        + ('미확인' if z is None else f'{z:.1f}mm (기준 '
                                                     f'{self.overlap_z:.1f}mm)')
                        + f'{z_note} 이다. 내려간 채로 주행하지 않는다 — 호밍하고 다시 시작')
            return self._next()
        if ph == 'failed':
            s.state = f"실패: {(self.plan or {}).get('detail', '')}"
            return self._abort(f'{s.text} — {s.state}')
        if ph == 'planned':
            # plan_only(검출 확인) — 사람이 /plan/execute·/plan/skip 할 때까지 선다.
            # tie_timeout_sec 가 그대로 걸린다 (오래 비우면 중단된다)
            self.detail = (f"{self.cur + 1}/{len(self.steps)} — tie 검출 확인 대기: "
                           f"{(self.plan or {}).get('detail', '')}")
            return
        # ⚠ **복귀 중이면 다음 주행을 먼저 시작한다.** Z 가 올라온 뒤에만,
        #   그리고 다음 단계가 주행·횡이동일 때만이다.
        if (self.overlap and ph == 'park'
                and self._next_kind() in self.overlap_kinds):
            z = (self.plan or {}).get('z_mm')
            if z is not None and z >= self.overlap_z:
                s.state = '완료(복귀는 계속)'
                self.get_logger().info(
                    f"[{s.kind}] 복귀 중 — Z {z:.1f}mm 올라옴, "
                    f"다음 {self._next_kind()} 를 먼저 시작한다")
                return self._next()
        self.detail = (f"{self.cur + 1}/{len(self.steps)} — tie "
                       f"[{ph}] {(self.plan or {}).get('detail', '')}")

    def _do_lateral(self, s):
        if self._sent == 0.0:
            self._sent = time.time()
            self.lat = None
            self.lat_pub.publish(Int32(data=int(s.arg)))
            return
        if self.lat is None:
            self.detail = (f'{self.cur + 1}/{len(self.steps)} — 횡이동 '
                           f'{int(s.arg):+d}회전 ({abs(s.arg) * 100:.0f}mm)')
            return
        done, _t = self.lat
        if done.upper().startswith('COMPLETE'):
            return self._next()
        s.state = f'횡이동 실패: {done}'
        return self._abort(f'{s.text} — {s.state}')

    # ---- 발행 --------------------------------------------------------------
    def _publish(self):
        self.status_pub.publish(String(data=json.dumps({
            'phase': self.phase,
            'total': len(self.steps),
            'current': self.cur if 0 <= self.cur < len(self.steps) else None,
            'steps': [s.as_dict() for s in self.steps],
            'detail': self.detail,
            'path_name': self.path_name,
            'path_file': str(self.get_parameter('path_file').value or ''),
            'path_choices': sorted(self.paths),
            'repeat': self.repeat,
            'laps': self.laps,
            'stop_after': self.stop_after,
            'resume_at': self.resume_at,
            'ui_ext': self.ui_ext,
        }, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Navigator()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node._abort('노드 종료')
                time.sleep(0.1)
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
